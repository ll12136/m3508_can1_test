/**
 * @file    bsp_buzzer.c
 * @brief   板级驱动：无源蜂鸣器（PD14 = TIM4_CH3）。
 *
 * 原理：
 *   无源蜂鸣器内部没有振荡电路，靠外部给的方波频率发声。
 *   所以「响不响」取决于有没有在振，「音高」取决于频率。
 *   用定时器 PWM 输出 50% 占空比方波即可。
 *
 * ⚠️ 频率分辨率的限制
 * ------------------------------------------------------------------
 *   TIM4 配的是 Prescaler=83 → 1MHz 计数（1 tick = 1us），
 *   Counter Period=999 → 每 1ms 刷新一次 PWM。
 *
 *   好处：频率值直接就是周期（微秒），算起来直观。
 *   代价：周期只能是**整数微秒**，所以
 *         440Hz 需要 2272.7us，只能取 2273us → 实际 439.9Hz。
 *         相对误差约 0.04%（约 0.7 音分），人耳完全听不出。
 *
 *   如果以后要做精确音阶，把 Prescaler 改小（提高计数频率）即可。
 *
 * 需要 CubeMX 先把 TIM4_CH3 配好，否则 htim4 不存在、编译不过。
 */

#include "bsp_buzzer.h"

#include "tim.h"    /* CubeMX 生成的 htim4 */

/* PWM 通道。改硬件接线时只改这里。 */
#define BUZZER_TIM        (&htim4)
#define BUZZER_CHANNEL    TIM_CHANNEL_3

/* 计数频率：84MHz / (Prescaler+1) = 84MHz / 84 = 1MHz  → 1 tick = 1us */
#define BUZZER_TICK_HZ    1000000UL

static uint8_t  s_inited = 0U;
static uint32_t s_cur_freq = 0U;

void Bsp_Buzzer_Init(void)
{
    if (s_inited)
    {
        return;
    }

    /* 启动 PWM 通道。启动后比较值为 0，所以一开始是静音的。 */
    (void)HAL_TIM_PWM_Start(BUZZER_TIM, BUZZER_CHANNEL);
    __HAL_TIM_SET_COMPARE(BUZZER_TIM, BUZZER_CHANNEL, 0U);

    s_inited = 1U;
    s_cur_freq = 0U;
}

void Bsp_Buzzer_Tone(uint32_t freq_hz)
{
    if (!s_inited)
    {
        return;
    }

    /* 传 0，或超出可听范围 -> 静音 */
    if ((freq_hz == 0U) || (freq_hz < 100U) || (freq_hz > 20000U))
    {
        Bsp_Buzzer_Stop();
        return;
    }

    /* 频率 -> 周期（微秒）。1MHz 计数下，周期 = 1000000 / freq。 */
    uint32_t period = BUZZER_TICK_HZ / freq_hz;
    if (period < 2U)
    {
        period = 2U;   /* 至少 2 tick，否则 50% 占空比没意义 */
    }

    __HAL_TIM_SET_AUTORELOAD(BUZZER_TIM, period - 1U);
    __HAL_TIM_SET_COMPARE(BUZZER_TIM, BUZZER_CHANNEL, period / 2U);

    s_cur_freq = freq_hz;
}

void Bsp_Buzzer_Stop(void)
{
    if (!s_inited)
    {
        return;
    }

    __HAL_TIM_SET_COMPARE(BUZZER_TIM, BUZZER_CHANNEL, 0U);
    s_cur_freq = 0U;
}
