/**
 * @file    bsp_serial.h
 * @brief   板级驱动：调试串口输出（printf 重定向）。
 *
 * 本工程串口分工（★ 2026-10-16 起改为"软件串口做调试台"）：
 *   **调试台**   = **软件串口 PF0(TX)/PF1(RX) @9600 8N1** —— `Bsp_Serial_*` / printf
 *                 （板上 8-pin 可配置 I/O 排针：pin8=PF0、pin6=PF1、pin2=GND）
 *   **香橙派协议** = **USART1 PA9=TX / PB7=RX @115200** —— `Bsp_Serial6_*` / `Bsp_Comm_*`
 *                 （外壳丝印 "UART2" 的 4pin 口：1=RXD、2=TXD、3=GND、4=5V）
 *   **USART6**（PG14/PG9，丝印 "UART1" 的 3pin 口）**已弃用**：PG9 被外部低阻按住、
 *                 一个字节都收不到（详见 App/Docs/指令表.md 与诊断记录）。
 *
 * 软件串口实现见 `bsp_swuart.c`（TX = DWT 位定时，RX = TIM6 四倍过采样中断）。
 * 函数名沿用历史命名：`Bsp_Serial_*` = 调试台、`Bsp_Serial6_*` = 协议口；
 * 具体指向哪个后端由 `bsp_serial.c` 顶部的 `PORT_CONSOLE` / `PORT_LINK` 宏决定。
 *
 * ⚠️ C 板外壳丝印是**错位的**，别按丝印接：
 *     丝印 "UART2"（4pin）才是实际 USART1；
 *     丝印 "UART1"（3pin）实际是 USART6。
 *
 * 具体用哪一路由 bsp_serial.c 顶部的 PORT_CONSOLE / PORT_LINK 宏决定。
 * 115200 / 8N1
 *
 * 用法：
 *   Bsp_Serial_Init();                 // main.c 里 MX_USART1_UART_Init() 之后调一次
 *   Bsp_Serial_Printf("x=%d\r\n", x);  // 任意任务里用，线程安全
 *   printf("y=%d\n", y);               // 等价，__io_putchar 已重定向
 *
 * ⚠️ 发送是**阻塞**的（HAL_UART_Transmit 轮询，逐字符）。
 *    一行 50 字节 @115200 约 4.3ms —— 别在 1kHz 控制任务里打长字符串。
 *    它不会破坏控制环时序（HAL 阻塞时让出 CPU，不是忙等），但会占满本任务。
 */

#ifndef BSP_SERIAL_H
#define BSP_SERIAL_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/** 初始化调试串口（建打印互斥锁 + 重定向 printf）。
 *  在对应 MX_USARTx_UART_Init() 之后、osKernelStart() 之前调用一次。 */
void Bsp_Serial_Init(void);

/** 发一段原始数据。**不加锁** —— 需要线程安全请用 Bsp_Serial_Printf()。 */
void Bsp_Serial_Write(const uint8_t *buf, uint16_t len);

/** 发一个以 '\0' 结尾的字符串。**不加锁**。 */
void Bsp_Serial_WriteString(const char *s);

/** 格式化输出，内部互斥锁保护，多任务调用不会字符交错。 */
int  Bsp_Serial_Printf(const char *fmt, ...);

/** 当前调试串口的名字（"USART1" / "USART6"），用于启动自检打印。 */
const char *Bsp_Serial_PortName(void);

/** 读回实际波特率寄存器的值，用于启动自检。 */
uint32_t Bsp_Serial_Brr(void);

/** 115200 8N1 下的期望 BRR 值（本板 = 0x2D9）。实际值不等于它说明时钟树配错了。 */
uint32_t Bsp_Serial_BrrExpected(void);

/* ==================================================================
 * 接收
 * ------------------------------------------------------------------
 * 数据流：USART RX 中断 -> 环形缓冲 -> 任务上下文用 Bsp_Serial_RxPop() 取。
 * 中断里只塞缓冲，不做任何解析（见 bsp_serial.c 顶部说明）。
 *
 * 前提：CubeMX 里 USART1 的 NVIC 中断已使能（本工程已配，优先级 5）。
 * ================================================================== */

/** 启动中断接收。在 Bsp_Serial_Init() 之后调用一次。 */
void Bsp_Serial_StartRx(void);

/**
 * @brief 从接收缓冲取一个字节。
 * @param out  输出，取到的字节
 * @return 1 = 取到，0 = 缓冲空
 */
int Bsp_Serial_RxPop(uint8_t *out);

/** 累计收到的字节数。按键盘它就该涨；不涨说明字节没到 MCU。 */
uint32_t Bsp_Serial_RxTotal(void);

/** 因缓冲满而丢弃的字节数。持续增长说明任务消费太慢或没在消费。 */
uint32_t Bsp_Serial_RxDropped(void);

/* ==================================================================
 * USART6：香橙派（第二路，和 USART1 **同时工作**）
 * ------------------------------------------------------------------
 * 用途：接收香橙派的 6 字节指令帧（见 bsp_comm.h）。
 *
 * 前提：CubeMX 里 USART6 已配好（PG14=TX / PG9=RX，115200 8N1，
 *       NVIC 中断优先级 5）。本模块只管收发字节，不管协议。
 * ================================================================== */

/** 初始化 USART6（做一次波特率自检）。在 MX_USART6_UART_Init() 之后调。 */
void Bsp_Serial6_Init(void);

/** 启动 USART6 中断接收。 */
void Bsp_Serial6_StartRx(void);

/**
 * @brief 从 USART6 接收缓冲取一个字节。
 * @return 1 = 取到，0 = 缓冲空
 */
int Bsp_Serial6_RxPop(uint8_t *out);

/** 往 USART6 发一段原始数据（阻塞发送）。 */
void Bsp_Serial6_Write(const uint8_t *buf, uint16_t len);

/** 同上，但**返回 HAL 结果**：1 = HAL_OK，0 = busy/timeout/error。
 *  诊断"串口6 没输出"时用它，可区分"固件没发出去"与"线路/对端问题"。 */
uint8_t Bsp_Serial6_WriteChecked(const uint8_t *buf, uint16_t len);

/** 累计收到的字节数。 */
uint32_t Bsp_Serial6_RxTotal(void);

/** 因缓冲满而丢弃的字节数。 */
uint32_t Bsp_Serial6_RxDropped(void);

/** 端口名（"USART6"）。 */
const char *Bsp_Serial6_PortName(void);

/** 调试台当前是否是**软件串口**后端：1 = 是（PF0/PF1 @9600，无 BRR）。 */
uint8_t Bsp_Serial_IsSoftware(void);

/** 软件串口收到一个字节时由 TIM6 中断调用（中断上下文，只入队）。 */
void Bsp_Serial_SwUartPushByte(uint8_t b);

#ifdef __cplusplus
}
#endif

#endif /* BSP_SERIAL_H */