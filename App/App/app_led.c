/**
 * @file    app_led.c
 * @brief   应用层：指示灯语义（当前为点灯自检跑马灯）。
 */

#include "app_led.h"
#include "bsp_led.h"

/* 每一步的时长（ms） */
#define APP_LED_STEP_MS 250U

/* 跑马灯顺序：依次点亮，最后一步全灭方便数圈 */
static const Bsp_Led_Color_t s_sequence[] =
{
    BSP_LED_RED,
    BSP_LED_GREEN,
    BSP_LED_BLUE,
    BSP_LED_OFF
};
#define APP_LED_SEQ_LEN ((uint16_t)(sizeof(s_sequence) / sizeof(s_sequence[0])))

static uint16_t s_step    = 0U;
static uint16_t s_elapsed = 0U;

void App_Led_Init(void)
{
    s_step = 0U;
    s_elapsed = 0U;
    Bsp_Led_Set(s_sequence[0]);
}

void App_Led_TaskLoop(uint32_t tick_ms)
{
    s_elapsed = (uint16_t)(s_elapsed + tick_ms);

    if (s_elapsed < APP_LED_STEP_MS)
    {
        return;
    }

    /* 用减法而不是清零，避免 tick 大于步长时丢掉时间 */
    s_elapsed = (uint16_t)(s_elapsed - APP_LED_STEP_MS);

    s_step++;
    if (s_step >= APP_LED_SEQ_LEN)
    {
        s_step = 0U;
    }

    Bsp_Led_Set(s_sequence[s_step]);
}
