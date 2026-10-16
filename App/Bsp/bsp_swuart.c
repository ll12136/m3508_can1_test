/**
 * @file    bsp_swuart.c
 * @brief   软件串口实现：PF0 = TX（DWT 位定时）、PF1 = RX（TIM6 四倍过采样）
 *          9600 8N1。详见 bsp_swuart.h。
 */
#include "bsp_swuart.h"
#include "bsp_serial.h"
#include "main.h"

#include <stddef.h>

/* ------------------------------------------------------------------ */
/* 参数                                                                */
/* ------------------------------------------------------------------ */
#define SWUART_BAUD            9600U
#define SWUART_OVERSAMPLE      4U                                  /* 每位 4 拍 */
#define SWUART_TIM_HZ          (SWUART_BAUD * SWUART_OVERSAMPLE)    /* 38400 Hz */
#define SWUART_APB1_TIM_CLK_HZ 84000000U                           /* APB1 定时器时钟 */
#define SWUART_ARR             ((SWUART_APB1_TIM_CLK_HZ / SWUART_TIM_HZ) - 1U)
#define SWUART_NVIC_PRIO       6U                                  /* 低于通信(5)、高于 tick */

/* 引脚：PF0 = TX、PF1 = RX */
#define SW_TX_PORT             GPIOF
#define SW_TX_PIN              GPIO_PIN_0
#define SW_RX_PORT             GPIOF
#define SW_RX_PIN              GPIO_PIN_1

/* ------------------------------------------------------------------ */
/* 状态                                                                */
/* ------------------------------------------------------------------ */
static uint32_t s_bit_cycles  = 0U;      /* 一位 = 多少个 HCLK 周期 */
static volatile uint8_t s_started = 0U;

/* RX 状态机（全部在 TIM6 中断里跑） */
#define RX_IDLE   0U
#define RX_START  1U   /* 起始位：第 2 拍复验、第 6 拍采 bit0 */
#define RX_BITS   2U
#define RX_STOP   3U   /* 停止位 */
static volatile uint8_t  s_rx_state = RX_IDLE;
static volatile uint8_t  s_rx_phase = 0U;
static volatile uint8_t  s_rx_bit   = 0U;
static volatile uint8_t  s_rx_shift = 0U;

static volatile uint32_t s_rx_total  = 0U;
static volatile uint32_t s_rx_errors = 0U;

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

/* ------------------------------------------------------------------ */
/* 初始化                                                              */
/* ------------------------------------------------------------------ */
void Bsp_SwUart_Init(void)
{
    GPIO_InitTypeDef gi;

    /* 位周期（HCLK/BAUD，四舍五入） */
    s_bit_cycles = (HAL_RCC_GetHCLKFreq() + (SWUART_BAUD / 2U)) / SWUART_BAUD;

    /* DWT 周期计数（TX 位定时用） */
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
/* 发送（阻塞位操作）                                                  */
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
/* 接收（TIM6 过采样中断）                                             */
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
    s_rx_phase = 0U;
    s_rx_bit   = 0U;
    s_rx_shift = 0U;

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
 * TIM6 更新中断：每位 4 拍，在**位中心**采样。
 * 时序（拍数，从起始位下降沿起）：2 拍复验起始位、6 拍采 bit0，
 * 之后每 4 拍采一位（10/14/.../34），38 拍采停止位。
 */
void TIM6_DAC_IRQHandler(void)
{
    if ((TIM6->SR & TIM_SR_UIF) == 0U)
    {
        return;
    }
    TIM6->SR = ~TIM_SR_UIF;      /* 清 UIF（rc_w0） */

    switch (s_rx_state)
    {
    case RX_IDLE:
        if (sw_rx_level() == 0U)          /* 起始位下降沿 */
        {
            s_rx_state = RX_START;
            s_rx_phase = 0U;
        }
        break;

    case RX_START:
        s_rx_phase++;
        if (s_rx_phase == 2U)
        {
            if (sw_rx_level() != 0U)      /* 不是真的起始位 */
            {
                s_rx_state = RX_IDLE;
            }
        }
        else if (s_rx_phase >= 6U)        /* bit0 中心 */
        {
            s_rx_state = RX_BITS;
            s_rx_phase = 0U;
            s_rx_bit   = 1U;
            s_rx_shift = (uint8_t)(sw_rx_level() ? 0x80U : 0x00U);
        }
        break;

    case RX_BITS:
        if (++s_rx_phase >= SWUART_OVERSAMPLE)
        {
            s_rx_phase = 0U;
            if (s_rx_bit < 8U)
            {
                s_rx_shift = (uint8_t)((s_rx_shift >> 1) |
                                       (sw_rx_level() ? 0x80U : 0x00U));
                s_rx_bit++;
            }
            else
            {
                s_rx_state = RX_STOP;
            }
        }
        break;

    case RX_STOP:
        if (++s_rx_phase >= SWUART_OVERSAMPLE)
        {
            s_rx_phase = 0U;
            if (sw_rx_level() != 0U)      /* 停止位必须为高 */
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
        break;

    default:
        s_rx_state = RX_IDLE;
        break;
    }
}
