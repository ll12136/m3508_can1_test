/**
 * @file    bsp_swuart.c
 * @brief   软件串口实现：PF0 = TX（DWT 位定时）、PF1 = RX（TIM6 唤醒 + DWT 时间戳采样）
 *          9600 8N1。详见 bsp_swuart.h。
 *
 * ★ 2026-10-16 接收侧重写（v2）：第一版的采样相位是"数中断次数"推进的，
 *   CAN/USART 中断（优先级 5）会抢占 TIM6（原优先级 6）⇒ 相位与真实时间脱钩，
 *   表现为"字节能到达引脚、但多数帧判成停止位错误、偶尔解出的字符还是错的"。
 *   v2 改为：
 *     1) 采样时刻用 **DWT->CYCCNT 时间戳**判定（不是数中断次数）⇒ 中断被延迟也不丢时间；
 *     2) TIM6 中断优先级提到 **4**（高于通信的 5）；
 *     3) 过采样从 4 倍提到 **8 倍**（13µs/拍）⇒ 起始沿检出误差只有 0.125 位；
 *     4) 采样点落在真正的位中心：bit_i = (i+1.5) 位、停止位 = 9.5 位，
 *        两端各留 ≈0.375 位余量。
 */
#include "bsp_swuart.h"
#include "bsp_serial.h"
#include "main.h"

#include <stddef.h>

/* ------------------------------------------------------------------ */
/* 参数                                                                */
/* ------------------------------------------------------------------ */
#define SWUART_BAUD            9600U
#define SWUART_OVERSAMPLE      8U                                  /* 每位 8 拍（13µs/拍） */
#define SWUART_TIM_HZ          (SWUART_BAUD * SWUART_OVERSAMPLE)   /* 76800 Hz */
#define SWUART_APB1_TIM_CLK_HZ 84000000U                           /* APB1 定时器时钟 */
#define SWUART_ARR             ((SWUART_APB1_TIM_CLK_HZ / SWUART_TIM_HZ) - 1U)
#define SWUART_NVIC_PRIO       4U   /* ★ 必须高于 CAN/USART(5)：采样中断不能被它们挤后 */

/* 引脚：PF0 = TX、PF1 = RX */
#define SW_TX_PORT             GPIOF
#define SW_TX_PIN              GPIO_PIN_0
#define SW_RX_PORT             GPIOF
#define SW_RX_PIN              GPIO_PIN_1

/* ------------------------------------------------------------------ */
/* 状态                                                                */
/* ------------------------------------------------------------------ */
static uint32_t s_bit_cycles = 0U;      /* 一位 = 多少个 HCLK 周期（TX/RX 共用） */
static volatile uint8_t s_started = 0U;

/* RX 状态机（全部在 TIM6 中断里跑，时间基准 = DWT->CYCCNT） */
#define RX_IDLE   0U
#define RX_START  1U
#define RX_BITS   2U
#define RX_STOP   3U
static volatile uint8_t  s_rx_state = RX_IDLE;
static volatile uint8_t  s_rx_bit   = 0U;
static volatile uint8_t  s_rx_shift = 0U;
static volatile uint8_t  s_rx_bad   = 0U;   /* 本帧是否漏采/异常 */
static volatile uint8_t  s_rx_checked = 0U; /* 起始位复验是否已做（★ 只做一次） */
static volatile uint32_t s_rx_t0    = 0U;   /* 起始沿时刻（DWT 周期计数） */
static volatile uint32_t s_rx_next  = 0U;   /* 下一个采样点（相对 t0 的周期数） */

static volatile uint32_t s_rx_total  = 0U;
static volatile uint32_t s_rx_errors = 0U;

/* ==================================================================
 * ★ 临时诊断（2026-10-16）：波形抓取 —— 用来测对端真实的位速率
 * ------------------------------------------------------------------
 * 用法（不需要改代码）：
 *   1) SWD 写 `g_swuart_diag_arm = 1`（等下一个起始沿）；
 *   2) 让对端发数据 ⇒ 第一个下降沿触发抓取，之后每隔一个 TIM6 周期
 *      （≈13.02µs，即 8 倍波特率）记录一次 PF1 电平，直到抓满 2000 点
 *      （≈26ms）后置 `g_swuart_diag_done = 1` 并自动解除（恢复正常接收）；
 *   3) SWD `dump_image` 读 `g_swuart_diag_buf`（2000 字节，每字节 0/1）
 *      ⇒ 按"连续相同值的长度"即可算出位宽：9600 时一位=8 个样本、
 *      4800=16、19200≈4、115200≈0.67（会混叠）。
 * ⚠️ 抓取期间正常接收被暂停（仅在 arm==2 时），抓完自动恢复。
 * ================================================================== */
#define SWUART_DIAG_MAX 2000U
volatile uint8_t  g_swuart_diag_arm  = 0U;   /* 写 1 = 待触发；2 = 抓取中；0 = 空闲 */
volatile uint8_t  g_swuart_diag_done = 0U;   /* 抓满置 1 */
volatile uint16_t g_swuart_diag_len  = 0U;   /* 已抓样本数 */
volatile uint32_t g_swuart_diag_t0   = 0U;   /* 触发沿的 DWT 时间戳 */
volatile uint8_t  g_swuart_diag_buf[SWUART_DIAG_MAX];

/* ------------------------------------------------------------------ */
/* 底层引脚操作                                                        */
/* ------------------------------------------------------------------ */
static inline void sw_delay_cycles(uint32_t cycles)
{
    uint32_t t0 = DWT->CYCCNT;
    while ((uint32_t)(DWT->CYCCNT - t0) < cycles)
    {
        /* busy wait */
    }
}

static inline void sw_tx_set(uint8_t level)
{
    if (level != 0U)
    {
        SW_TX_PORT->BSRR = SW_TX_PIN;                          /* 置高 */
    }
    else
    {
        SW_TX_PORT->BSRR = (uint32_t)SW_TX_PIN << 16U;         /* 置低 */
    }
}

static inline uint8_t sw_rx_level(void)
{
    return ((SW_RX_PORT->IDR & SW_RX_PIN) != 0U) ? 1U : 0U;
}

/* 采样点（相对起始沿的周期数）：bit_i = (i+1.5) 位、停止位 = 9.5 位 */
static inline uint32_t sw_rx_first_bit_offset(void) { return (s_bit_cycles * 3U) / 2U; }
static inline uint32_t sw_rx_stop_offset(void)      { return (s_bit_cycles * 19U) / 2U; }

/* ------------------------------------------------------------------ */
/* 初始化                                                              */
/* ------------------------------------------------------------------ */
void Bsp_SwUart_Init(void)
{
    GPIO_InitTypeDef gi;

    /* 位周期（HCLK/BAUD，四舍五入） */
    s_bit_cycles = (HAL_RCC_GetHCLKFreq() + (SWUART_BAUD / 2U)) / SWUART_BAUD;

    /* DWT 周期计数：TX 位定时 + RX 采样时间戳都用它 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

    __HAL_RCC_GPIOF_CLK_ENABLE();

    /* TX：推挽输出 */
    gi.Pin   = SW_TX_PIN;
    gi.Mode  = GPIO_MODE_OUTPUT_PP;
    gi.Pull  = GPIO_NOPULL;
    gi.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(SW_TX_PORT, &gi);

    /* RX：输入（板上有 2.2k 外部上拉，这里再开内部上拉更稳） */
    gi.Pin  = SW_RX_PIN;
    gi.Mode = GPIO_MODE_INPUT;
    gi.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(SW_RX_PORT, &gi);

    sw_tx_set(1U);   /* 空闲高 */
}

/* ------------------------------------------------------------------ */
/* 发送（阻塞位操作，时间基准 DWT）                                    */
/* ------------------------------------------------------------------ */
void Bsp_SwUart_WriteBytes(const uint8_t *buf, uint16_t len)
{
    if ((buf == NULL) || (len == 0U) || (s_bit_cycles == 0U))
    {
        return;
    }

    for (uint16_t i = 0U; i < len; i++)
    {
        uint8_t b = buf[i];

        sw_tx_set(0U);                       /* 起始位 */
        sw_delay_cycles(s_bit_cycles);

        for (uint8_t k = 0U; k < 8U; k++)    /* 8 位数据，LSB 先 */
        {
            sw_tx_set((uint8_t)(b & 0x01U));
            b = (uint8_t)(b >> 1);
            sw_delay_cycles(s_bit_cycles);
        }

        sw_tx_set(1U);                       /* 停止位 */
        sw_delay_cycles(s_bit_cycles);
    }
}

/* ------------------------------------------------------------------ */
/* 接收（TIM6 唤醒 + DWT 时间戳采样）                                  */
/* ------------------------------------------------------------------ */
void Bsp_SwUart_StartRx(void)
{
    __HAL_RCC_TIM6_CLK_ENABLE();

    TIM6->PSC  = 0U;
    TIM6->ARR  = SWUART_ARR;
    TIM6->EGR  = TIM_EGR_UG;      /* 立刻装载 */
    TIM6->SR   = 0U;
    TIM6->DIER = TIM_DIER_UIE;

    HAL_NVIC_SetPriority(TIM6_DAC_IRQn, SWUART_NVIC_PRIO, 0U);
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);

    s_rx_state = RX_IDLE;
    s_rx_bit   = 0U;
    s_rx_shift = 0U;
    s_rx_bad   = 0U;
    s_rx_t0    = 0U;
    s_rx_next  = 0U;

    TIM6->CR1 = TIM_CR1_CEN;
    s_started = 1U;
}

void Bsp_SwUart_StopRx(void)
{
    TIM6->CR1  = 0U;
    TIM6->DIER = 0U;
    HAL_NVIC_DisableIRQ(TIM6_DAC_IRQn);
    s_started = 0U;
}

uint8_t Bsp_SwUart_IsStarted(void)
{
    return s_started;
}

uint32_t Bsp_SwUart_RxTotal(void)
{
    return s_rx_total;
}

uint32_t Bsp_SwUart_RxErrors(void)
{
    return s_rx_errors;
}

/**
 * TIM6 更新中断（每 1/76800 s ≈ 13µs 一次）：只做"看表 + 到点采样"。
 * 关键点：相位用 `DWT->CYCCNT - t0` 算（真实时间），所以本中断被更高优先级
 * 中断延迟几十微秒也不会累积成采样漂移；一旦错过采样点则整帧作废（计帧错误）。
 */
void TIM6_DAC_IRQHandler(void)
{
    uint32_t elapsed;

    if ((TIM6->SR & TIM_SR_UIF) == 0U)
    {
        return;
    }
    TIM6->SR = ~TIM_SR_UIF;      /* 清 UIF（rc_w0） */

    /* --- 临时诊断：波形抓取（抓取期间暂停正常接收）--- */
    if (g_swuart_diag_arm == 1U)
    {
        if (sw_rx_level() == 0U)
        {
            g_swuart_diag_t0  = DWT->CYCCNT;
            g_swuart_diag_len = 0U;
            g_swuart_diag_arm = 2U;
        }
        return;
    }
    if (g_swuart_diag_arm == 2U)
    {
        if (g_swuart_diag_len < SWUART_DIAG_MAX)
        {
            g_swuart_diag_buf[g_swuart_diag_len] = sw_rx_level();
            g_swuart_diag_len++;
        }
        else
        {
            g_swuart_diag_arm  = 0U;
            g_swuart_diag_done = 1U;
        }
        return;
    }

    if (s_rx_state == RX_IDLE)
    {
        if (sw_rx_level() == 0U)                 /* 起始位下降沿 */
        {
            s_rx_t0    = DWT->CYCCNT;
            s_rx_next  = sw_rx_first_bit_offset();
            s_rx_bit   = 0U;
            s_rx_shift = 0U;
            s_rx_bad   = 0U;
            s_rx_checked = 0U;
            s_rx_state = RX_START;
        }
        return;
    }

    elapsed = (uint32_t)(DWT->CYCCNT - s_rx_t0);

    /* 假起始位复验：★ 只在 0.5 位那一刻检查一次。
     * （v3 修正：原来这个条件一直生效到 1.5 位，而第一个数据位为 1 时
     *   线在 1.0~1.5 位本来就是高的 ⇒ 每一帧都被误判成"假起始位"，整帧丢弃。
     *   这正是"0x55/help 这类首数据位为 1 的字节全都解不出来"的根因。） */
    if ((s_rx_state == RX_START) && (s_rx_checked == 0U) &&
        (elapsed >= (s_bit_cycles / 2U)))
    {
        s_rx_checked = 1U;
        if (sw_rx_level() != 0U)
        {
            s_rx_state = RX_IDLE;
            return;
        }
    }

    /* 超时保护：一帧最多 10 位，超过 10.5 位还没结束就复位 */
    if (elapsed > ((s_bit_cycles * 21U) / 2U))
    {
        s_rx_errors++;
        s_rx_state = RX_IDLE;
        return;
    }

    if (elapsed < s_rx_next)
    {
        return;                                   /* 还没到采样点 */
    }

    /* 漏采（时间已越过下一个采样点）⇒ 本帧作废 */
    if (elapsed >= (s_rx_next + s_bit_cycles))
    {
        s_rx_bad = 1U;
    }

    if (s_rx_state == RX_START)
    {
        s_rx_state = RX_BITS;
    }

    if (s_rx_bit < 8U)                            /* 采数据位（LSB 先） */
    {
        s_rx_shift = (uint8_t)((s_rx_shift >> 1) | (sw_rx_level() ? 0x80U : 0x00U));
        s_rx_bit++;
        s_rx_next = (uint32_t)(s_rx_next + s_bit_cycles);
        if (s_rx_bit == 8U)
        {
            s_rx_next  = sw_rx_stop_offset();
            s_rx_state = RX_STOP;
        }
        return;
    }

    if (s_rx_state == RX_STOP)                    /* 采停止位并定帧 */
    {
        if ((s_rx_bad == 0U) && (sw_rx_level() != 0U))
        {
            s_rx_total++;
            Bsp_Serial_SwUartPushByte(s_rx_shift);
        }
        else
        {
            s_rx_errors++;
        }
        s_rx_state = RX_IDLE;
    }
}
