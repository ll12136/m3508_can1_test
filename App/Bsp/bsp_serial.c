/**
 * @file    bsp_serial.c
 * @brief   板级驱动：双串口收发。
 *
 * ==================================================================
 * 两路串口的分工（**同时工作**）
 * ------------------------------------------------------------------
 *   USART1  PA9=TX / PB7=RX    <-> 电脑（调试输出 / 命令行）
 *   USART6  PG14=TX / PG9=RX   <-> 香橙派（6 字节指令帧）
 *
 * ⚠️ C 板外壳丝印是**错位的**，别按丝印接：
 *     丝印 "UART2"（4pin）才是实际 USART1；
 *     丝印 "UART1"（3pin）实际是 USART6。
 *
 * 两路都是 115200 8N1。
 *
 * ==================================================================
 * 设计说明
 * ------------------------------------------------------------------
 * 1) 两个端口用同一套 `Struct_SerialPort` 状态，靠 `huart->Instance`
 *    在 HAL 回调里分发。原来是 BSP_SERIAL_PORT 宏二选一，导致
 *    USART6 根本没被驱动 —— 接香橙派时必须两路同时可用。
 *
 * 2) 中断里**只塞环形缓冲**，不做任何解析。解析在任务上下文做。
 *
 * 3) `__io_putchar` **固定走 PORT_CONSOLE**（调试台），不会被协议口抢走。
 *    ★ 2026-10-16：临时角色对调后 PORT_CONSOLE = USART6，
 *      详见下方"端口角色映射"一节。
 *
 * 4) 发送是**阻塞**的（HAL_UART_Transmit 轮询）。
 *    一行 50 字节 @115200 约 4.3ms —— 别在 1kHz 控制任务里打长字符串。
 *
 * 5) newlib 的 retarget lock 未实现时是空操作，所以打印用**互斥锁**
 *    保护「格式化 + 发送」整段，避免多任务字符级交错。
 */

#include "bsp_serial.h"

#include "usart.h"        /* huart1 / huart6 */
#include "cmsis_os.h"
#include "FreeRTOS.h"

#include "bsp_swuart.h"   /* 软件串口（PF0/PF1, 9600）：顶上调试台角色 */

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

/* ==================================================================
 * 端口描述
 * ================================================================== */

/** 单条输出缓冲。够放常规调试信息。 */
#define BSP_SERIAL_TX_BUFSZ 192U

/** 发送超时（ms）。取 100 足够，正常几毫秒就发完了。 */
#define BSP_SERIAL_TX_TIMEOUT_MS 100U

/** 调试台（USART1）接收缓冲：人工输入，128 够。 */
#define SERIAL1_RX_BUFSZ 128U

/** 香橙派（USART6）接收缓冲：帧 6 字节，取 256 防突发。 */
#define SERIAL6_RX_BUFSZ 256U

/** APB2 = 84MHz，84000000/115200 = 729.166 = 0x2D9 */
#define BSP_SERIAL_BRR_EXPECT   0x2D9U

/** 端口后端类型：硬件 USART（HAL）或软件位操作串口（见 bsp_swuart.c） */
#define PORT_KIND_HW   0U
#define PORT_KIND_SW   1U

typedef struct
{
    uint8_t             kind;      /* PORT_KIND_* */
    UART_HandleTypeDef *huart;     /* 软件端口为 NULL */
    USART_TypeDef      *instance;  /* 软件端口为 NULL */
    const char         *name;

    /* 接收环形缓冲（中断写、任务读） */
    volatile uint8_t  *rx_buf;
    uint16_t           rx_size;
    volatile uint16_t  rx_head;
    volatile uint16_t  rx_tail;

    /* 单字节接收暂存：HAL_UART_Receive_IT 每次只收 1 字节 */
    uint8_t            rx_byte;

    volatile uint32_t  rx_total;
    volatile uint32_t  rx_drop;
} Struct_SerialPort;

static volatile uint8_t  s_rx1_buf[SERIAL1_RX_BUFSZ];
static volatile uint8_t  s_rx6_buf[SERIAL6_RX_BUFSZ];
static volatile uint8_t  s_rx_sw_buf[SERIAL1_RX_BUFSZ];

static Struct_SerialPort s_port1 =
{
    .huart = &huart1, .instance = USART1, .name = "USART1",
    .rx_buf = s_rx1_buf, .rx_size = SERIAL1_RX_BUFSZ,
    .rx_head = 0U, .rx_tail = 0U, .rx_byte = 0U,
    .rx_total = 0U, .rx_drop = 0U,
};

static Struct_SerialPort s_port6 =
{
    .huart = &huart6, .instance = USART6, .name = "USART6",
    .rx_buf = s_rx6_buf, .rx_size = SERIAL6_RX_BUFSZ,
    .rx_head = 0U, .rx_tail = 0U, .rx_byte = 0U,
    .rx_total = 0U, .rx_drop = 0U,
};

/* ★ 软件串口（PF0=TX / PF1=RX，9600 8N1）—— 顶上原本 USART1 的"调试台"角色。
 *   实现见 bsp_swuart.c：TX 用 DWT 位定时，RX 用 TIM6 四倍过采样中断。 */
static Struct_SerialPort s_port_sw =
{
    .kind = PORT_KIND_SW, .huart = NULL, .instance = NULL,
    .name = "SWUART(PF0/PF1,9600)",
    .rx_buf = s_rx_sw_buf, .rx_size = SERIAL1_RX_BUFSZ,
    .rx_head = 0U, .rx_tail = 0U, .rx_byte = 0U,
    .rx_total = 0U, .rx_drop = 0U,
};

/* ==================================================================
 * 打印互斥锁
 * ------------------------------------------------------------------
 * 为什么必须有：
 *   printf 最终走 _write() -> __io_putchar()，是**逐字符**发送的。
 *   而 newlib 的 retarget lock 在未实现 __retarget_lock_* 时是**空操作**，
 *   所以两个任务同时打印会**字符级交错**，输出变成乱码。
 *   这里用一把互斥锁把「格式化 + 发送」整段保护起来。
 *
 * 注意：osMutexAcquire 不能在中断里调用；本模块只供任务上下文使用。
 * ================================================================== */
static osMutexId_t s_tx_mutex = NULL;
static volatile uint8_t s_mutex_ready = 0U;

static char s_tx_buf[BSP_SERIAL_TX_BUFSZ];

/* ==================================================================
 * 端口通用操作
 * ================================================================== */

static void port_start_rx(Struct_SerialPort *p)
{
    p->rx_head  = 0U;
    p->rx_tail  = 0U;
    p->rx_total = 0U;
    p->rx_drop  = 0U;

    if (p->kind == PORT_KIND_SW)
    {
        Bsp_SwUart_StartRx();
        return;
    }

    /* 挂上第一次接收；之后每次收满都在回调里自动续挂，形成常驻监听。 */
    (void)HAL_UART_Receive_IT(p->huart, &p->rx_byte, 1U);
}

static int port_rx_pop(Struct_SerialPort *p, uint8_t *out)
{
    if (out == NULL)
    {
        return 0;
    }
    if (p->rx_tail == p->rx_head)
    {
        return 0;   /* 空 */
    }

    *out = p->rx_buf[p->rx_tail];
    p->rx_tail = (uint16_t)((p->rx_tail + 1U) % p->rx_size);
    return 1;
}

static HAL_StatusTypeDef port_write(Struct_SerialPort *p, const uint8_t *buf, uint16_t len)
{
    if ((p == NULL) || (buf == NULL) || (len == 0U))
    {
        return HAL_ERROR;
    }

    if (p->kind == PORT_KIND_SW)
    {
        Bsp_SwUart_WriteBytes(buf, len);   /* 位操作阻塞发送，无 HAL 状态可返 */
        return HAL_OK;
    }

    return HAL_UART_Transmit(p->huart, (uint8_t *)buf, len,
                             BSP_SERIAL_TX_TIMEOUT_MS);
}

/**
 * 波特率自检：BRR 不对说明时钟树配错了，串口会乱码。
 * 提前把原因打出来，省得对着乱码猜。
 */
static void port_check_brr(Struct_SerialPort *p)
{
    uint32_t brr;

    if (p->kind == PORT_KIND_SW)
    {
        return;   /* 软件串口没有 BRR，位定时由 DWT/HCLK 决定 */
    }

    brr = p->instance->BRR;
    if (brr == BSP_SERIAL_BRR_EXPECT)
    {
        return;
    }

    char msg[120];
    int n = snprintf(msg, sizeof(msg),
                     "\r\n[bsp_serial] !! %s BRR=0x%03lX (expect 0x%03lX), "
                     "波特率会不对\r\n",
                     p->name,
                     (unsigned long)brr,
                     (unsigned long)BSP_SERIAL_BRR_EXPECT);
    if (n > 0)
    {
        port_write(p, (const uint8_t *)msg, (uint16_t)n);
    }
}

/* ==================================================================
 * USART1：调试台
 * ================================================================== */

/* ==================================================================
 * ★★ 端口角色映射（**临时对调**，2026-10-16）
 * ------------------------------------------------------------------
 * 背景：USART6 的 RX（PG9）被外部持续拉低，一个字节都收不到；
 *       USART1 的 PA9/PB7 收发都正常。为了让**香橙派协议**先能用，
 *       这里把两个外设的**软件角色对调**：
 *
 *         PORT_CONSOLE = 调试台（`Bsp_Serial_*` + printf 重定向）
 *         PORT_LINK    = 香橙派协议（`Bsp_Serial6_*` / `Bsp_Comm_*`）
 *
 * ⚠️ 物理层没变、也不可能变：F4 的 AF 是**引脚固定**的 ——
 *    USART1 永远在 PA9/PB7，USART6 永远在 PG14/PG9。
 *    所以"对调"只发生在软件绑定上，**接线必须跟着改**：
 *      · 香橙派/对端 → PA9(USART1_TX) / PB7(USART1_RX) + GND
 *      · 调试终端   → 仍接 PG14(USART6_TX)
 *        ⚠️ PG9 是坏的 ⇒ 调试台**只能看日志、不能敲命令**。
 *
 * ★ 恢复原状（或将来再对调）**只需互换下面两行**，其余代码不必动。
 * ================================================================== */
#define PORT_CONSOLE   (&s_port_sw)  /* ★ 调试台 -> 软件串口 PF0(TX)/PF1(RX), 9600 */
#define PORT_LINK      (&s_port1)    /* ★ 香橙派协议 -> USART1 (PA9/PB7), 115200 */
/* 旁路备用（恢复原状时用）：
 *   #define PORT_CONSOLE (&s_port1)   // 调试台 -> USART1
 *   #define PORT_LINK    (&s_port6)   // 协议   -> USART6(PG14/PG9，本板 PG9 被按住，不可用)
 */

void Bsp_Serial_Init(void)
{
    /* 建锁。CubeMX 的 CMSIS_V2 默认已开 configUSE_MUTEXES。 */
    if (s_tx_mutex == NULL)
    {
        s_tx_mutex = osMutexNew(NULL);
    }
    s_mutex_ready = (s_tx_mutex != NULL) ? 1U : 0U;

    Bsp_SwUart_Init();            /* 软件串口（PF0/PF1）—— 调试台的后端 */
    port_check_brr(PORT_CONSOLE);
}

uint8_t Bsp_Serial_IsSoftware(void)
{
    return (PORT_CONSOLE->kind == PORT_KIND_SW) ? 1U : 0U;
}

/**
 * 软件串口收到一个字节时由 TIM6 中断调用（中断上下文）。
 * 只做入队，不做解析/打印。
 */
void Bsp_Serial_SwUartPushByte(uint8_t b)
{
    Struct_SerialPort *p = &s_port_sw;
    uint16_t next = (uint16_t)((p->rx_head + 1U) % p->rx_size);

    p->rx_total++;
    if (next == p->rx_tail)
    {
        p->rx_drop++;      /* 缓冲满：丢新字节 */
        return;
    }
    p->rx_buf[p->rx_head] = b;
    p->rx_head = next;
}

void Bsp_Serial_Write(const uint8_t *buf, uint16_t len)
{
    port_write(PORT_CONSOLE, buf, len);
}

void Bsp_Serial_WriteString(const char *s)
{
    if (s == NULL)
    {
        return;
    }
    Bsp_Serial_Write((const uint8_t *)s, (uint16_t)strlen(s));
}

int Bsp_Serial_Printf(const char *fmt, ...)
{
    va_list ap;
    int n;

    va_start(ap, fmt);
    n = vsnprintf(s_tx_buf, sizeof(s_tx_buf), fmt, ap);
    va_end(ap);

    if (n <= 0)
    {
        return n;
    }

    uint16_t len = (n < (int)sizeof(s_tx_buf)) ? (uint16_t)n
                                               : (uint16_t)(sizeof(s_tx_buf) - 1U);

    /* 整段加锁：避免与别的任务的输出逐字符交错 */
    if (s_mutex_ready)
    {
        (void)osMutexAcquire(s_tx_mutex, osWaitForever);
    }
    port_write(PORT_CONSOLE, (const uint8_t *)s_tx_buf, len);
    if (s_mutex_ready)
    {
        (void)osMutexRelease(s_tx_mutex);
    }

    return n;
}

const char *Bsp_Serial_PortName(void)
{
    return PORT_CONSOLE->name;
}

uint32_t Bsp_Serial_Brr(void)
{
    if (PORT_CONSOLE->kind == PORT_KIND_SW)
    {
        return 0U;   /* 软件串口无 BRR；banner 里用 Bsp_Serial_IsSoftware() 区分 */
    }
    return PORT_CONSOLE->instance->BRR;
}

uint32_t Bsp_Serial_BrrExpected(void)
{
    return BSP_SERIAL_BRR_EXPECT;
}

void Bsp_Serial_StartRx(void)
{
    port_start_rx(PORT_CONSOLE);
}

int Bsp_Serial_RxPop(uint8_t *out)
{
    return port_rx_pop(PORT_CONSOLE, out);
}

uint32_t Bsp_Serial_RxTotal(void)
{
    return PORT_CONSOLE->rx_total;
}

uint32_t Bsp_Serial_RxDropped(void)
{
    return PORT_CONSOLE->rx_drop;
}

/* ==================================================================
 * USART6：香橙派
 * ================================================================== */

/* ==================================================================
 * "USART6" 接口组 —— ★ 当前实际绑定到 PORT_LINK = USART1（见顶部对调说明）
 * ================================================================== */

void Bsp_Serial6_Init(void)
{
    port_check_brr(PORT_LINK);
}

void Bsp_Serial6_StartRx(void)
{
    port_start_rx(PORT_LINK);
}

int Bsp_Serial6_RxPop(uint8_t *out)
{
    return port_rx_pop(PORT_LINK, out);
}

void Bsp_Serial6_Write(const uint8_t *buf, uint16_t len)
{
    port_write(PORT_LINK, buf, len);
}

uint8_t Bsp_Serial6_WriteChecked(const uint8_t *buf, uint16_t len)
{
    /* ★ 诊断用（2026-10-16）：把 HAL 的返回值暴露出来。
     *   原来的 Bsp_Serial6_Write() 直接丢弃返回值 —— 发送失败是**无声的**，
     *   现场只看到"串口6没输出"，却分不清是
     *     ① 固件根本没发成功（HAL_BUSY / HAL_TIMEOUT / HAL_ERROR）
     *   还是
     *     ② 发成功了、但线路/对端/接错口的问题。
     *   返回 1 = HAL_OK（字节已推进移位寄存器），0 = 非 OK。 */
    return (port_write(PORT_LINK, buf, len) == HAL_OK) ? 1U : 0U;
}

uint32_t Bsp_Serial6_RxTotal(void)
{
    return PORT_LINK->rx_total;
}

uint32_t Bsp_Serial6_RxDropped(void)
{
    return PORT_LINK->rx_drop;
}

const char *Bsp_Serial6_PortName(void)
{
    return PORT_LINK->name;
}

/* ==================================================================
 * RX 完成回调（中断上下文）
 * ------------------------------------------------------------------
 * 按 `huart->Instance` **分发**到对应端口。
 * 只做两件事：把字节塞进环形缓冲、挂上下一次接收。
 * ⚠️ 不要在这里做解析或打印 —— 见文件顶部说明。
 * ================================================================== */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    Struct_SerialPort *p;

    if (huart->Instance == s_port1.instance)
    {
        p = &s_port1;
    }
    else if (huart->Instance == s_port6.instance)
    {
        p = &s_port6;
    }
    else
    {
        return;   /* 不是本模块管的串口 */
    }

    p->rx_total++;

    uint16_t next = (uint16_t)((p->rx_head + 1U) % p->rx_size);
    if (next == p->rx_tail)
    {
        p->rx_drop++;          /* 缓冲满，丢弃这个字节 */
    }
    else
    {
        p->rx_buf[p->rx_head] = p->rx_byte;
        p->rx_head = next;
    }

    /* 续挂接收，保持常驻监听 */
    (void)HAL_UART_Receive_IT(huart, &p->rx_byte, 1U);
}

/**
 * @brief  newlib 的底层单字符输出 —— printf 的重定向点。
 *
 * syscalls.c 里的 _write() 会循环调用本函数，所以实现这一个就够了。
 * 本函数是弱符号 __io_putchar 的强定义，链接时会覆盖默认实现。
 *
 * ⚠️ **固定走 PORT_CONSOLE（调试台）** —— 不能被协议口抢走，
 *    否则香橙派那边会收到一堆调试信息。
 *    ★ 2026-10-16 角色对调后 PORT_CONSOLE = USART6（PG14/PG9），见文件顶部说明。
 *
 * ⚠️ `__attribute__((used))` 不能去掉：
 *    Bsp_Serial_Printf() 直接调 vsnprintf，**不经过** printf -> _write -> __io_putchar
 *    这条链。如果整个工程没有出现标准 printf() 调用，链接器的 --gc-sections
 *    会把本函数当垃圾回收掉 —— 表现为「printf 编译通过但一个字都发不出来」。
 *    (实测：去掉 used 后 nm 查不到 __io_putchar，_write 也不在符号表里。)
 *
 * ⚠️ 本函数**不加锁** —— 它可能被 HardFault 处理程序之类的异常上下文调用，
 *    在那里调用 osMutexAcquire 会直接崩。需要线程安全请用 Bsp_Serial_Printf()。
 */
__attribute__((used))
int __io_putchar(int ch)
{
    uint8_t c = (uint8_t)ch;
    (void)port_write(PORT_CONSOLE, &c, 1U);
    return ch;
}
