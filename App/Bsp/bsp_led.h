/**
 * @file    bsp_led.h
 * @brief   板级驱动：C 板上的共阳 RGB 指示灯。
 *
 * 硬件（大疆 C 板原理图）：
 *   PH12 = LED_R_Pin      红
 *   PH11 = LED_G_Pin      绿
 *   PH10 = LED_B_Pin      蓝
 *   经三极管驱动，**高电平点亮**（非 IO 直驱）。
 *
 * ⚠️ 引脚到颜色的对应由 bsp_led.c 顶部三个宏决定。
 *    若实物颜色不符，只改那三个宏，不要改这里。
 *
 * 本模块**只管灯亮不亮**，不管什么时候亮 ——
 * 「什么时候亮什么颜色」属于应用层，见 App/App/app_led.c。
 */

#ifndef BSP_LED_H
#define BSP_LED_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/** 颜色。可以按位或组合，例如 BSP_LED_RED | BSP_LED_BLUE 得到品红。 */
typedef enum
{
    BSP_LED_OFF   = 0x00U,
    BSP_LED_RED   = 0x01U,
    BSP_LED_GREEN = 0x02U,
    BSP_LED_BLUE  = 0x04U,
    BSP_LED_ALL   = 0x07U
} Bsp_Led_Color_t;

/** 初始化：三灯全灭。可在 main() 里 osKernelStart() 之前调用。 */
void Bsp_Led_Init(void);

/** 点亮指定颜色，同时熄灭其它颜色。 */
void Bsp_Led_Set(Bsp_Led_Color_t color);

/** 三灯全灭。 */
void Bsp_Led_Off(void);

/** 直接读回当前点亮的颜色。 */
Bsp_Led_Color_t Bsp_Led_Get(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_LED_H */
