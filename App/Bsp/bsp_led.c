/**
 * @file    bsp_led.c
 * @brief   板级驱动：C 板上的共阳 RGB 指示灯。
 */

#include "bsp_led.h"

#include "main.h"   /* CubeMX 生成的 LED_R_Pin / LED_G_Pin / LED_B_Pin 宏 */

/* ------------------------------------------------------------------
 * ⚠️ 颜色映射 —— 唯一需要改的地方
 * ------------------------------------------------------------------
 * 官方硬件：PH10=蓝 / PH11=绿 / PH12=红。
 * 如果实物接线顺序不同（比如第一下该亮红却亮了蓝），
 * 只调整下面三行的引脚，不要改别的代码。
 * ------------------------------------------------------------------ */
#define LED_PIN_RED    LED_R_Pin
#define LED_PIN_GREEN  LED_G_Pin
#define LED_PIN_BLUE   LED_B_Pin

#define LED_GPIO_PORT  GPIOH
#define LED_PIN_ALL    (uint16_t)(LED_PIN_RED | LED_PIN_GREEN | LED_PIN_BLUE)

static Bsp_Led_Color_t s_current = BSP_LED_OFF;

void Bsp_Led_Init(void)
{
    HAL_GPIO_WritePin(LED_GPIO_PORT, LED_PIN_ALL, GPIO_PIN_RESET);
    s_current = BSP_LED_OFF;
}

void Bsp_Led_Set(Bsp_Led_Color_t color)
{
    /* 先全灭，再按位点亮 —— 这样调用方不用管"切换"逻辑 */
    HAL_GPIO_WritePin(LED_GPIO_PORT, LED_PIN_ALL, GPIO_PIN_RESET);

    if ((color & BSP_LED_RED) != 0U)
    {
        HAL_GPIO_WritePin(LED_GPIO_PORT, LED_PIN_RED, GPIO_PIN_SET);
    }
    if ((color & BSP_LED_GREEN) != 0U)
    {
        HAL_GPIO_WritePin(LED_GPIO_PORT, LED_PIN_GREEN, GPIO_PIN_SET);
    }
    if ((color & BSP_LED_BLUE) != 0U)
    {
        HAL_GPIO_WritePin(LED_GPIO_PORT, LED_PIN_BLUE, GPIO_PIN_SET);
    }

    s_current = (Bsp_Led_Color_t)(color & BSP_LED_ALL);
}

void Bsp_Led_Off(void)
{
    Bsp_Led_Set(BSP_LED_OFF);
}

Bsp_Led_Color_t Bsp_Led_Get(void)
{
    return s_current;
}
