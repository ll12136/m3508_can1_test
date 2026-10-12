/**
 * @file    bsp_buzzer.h
 * @brief   板级驱动：无源蜂鸣器（PD14 = TIM4_CH3）。
 *
 * 硬件（大疆 C 板）：
 *   无源蜂鸣器，**需要方波驱动**，不是 GPIO 拉高就响。
 *   驱动电路：LS1 + Q5 三极管 + R40 510R + D5 1N4148 续流。
 *   额定频率 4000 Hz。
 *
 * CubeMX 侧要求（见 App/Docs/ARCHITECTURE.md 的配置清单）：
 *   TIM4 → Channel3 = PWM Generation CH3，引脚 PD14
 *   Prescaler = 83，Counter Period = 999
 *   → 84MHz/(83+1) = 1MHz 计数，1MHz/(999+1) = 1kHz 刷新
 *
 * ⚠️ 由此带来的限制（见 bsp_buzzer.c 顶部说明）：
 *   频率分辨率是 1kHz，所以周期必须**四舍五入到整数微秒**，
 *   440Hz 这类音会偏一点点（439.6Hz，约 1.6 音分，听不出来）。
 */

#ifndef BSP_BUZZER_H
#define BSP_BUZZER_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/** 常用音名频率（Hz）。按十二平均律，A4 = 440Hz。 */
#define BSP_BUZZER_C4   262U
#define BSP_BUZZER_D4   294U
#define BSP_BUZZER_E4   330U
#define BSP_BUZZER_F4   349U
#define BSP_BUZZER_G4   392U
#define BSP_BUZZER_A4   440U
#define BSP_BUZZER_B4   494U
#define BSP_BUZZER_C5   523U
#define BSP_BUZZER_D5   587U
#define BSP_BUZZER_E5   659U
#define BSP_BUZZER_F5   698U
#define BSP_BUZZER_G5   784U
#define BSP_BUZZER_A5   880U
#define BSP_BUZZER_B5   988U
#define BSP_BUZZER_C6  1047U

/** 初始化：启动 PWM 通道，先保持静音。在 osKernelStart() 之前调用一次。 */
void Bsp_Buzzer_Init(void);

/**
 * @brief 发声。
 * @param freq_hz  频率（Hz）。取 BSP_BUZZER_xxx 宏，或任意 1000~8000 之间的值。
 *                 传 0 = 静音。
 *
 * 占空比固定 50%（方波）—— 无源蜂鸣器最响且最不容易损坏的驱动方式。
 */
void Bsp_Buzzer_Tone(uint32_t freq_hz);

/** 静音。等价于 Bsp_Buzzer_Tone(0)。 */
void Bsp_Buzzer_Stop(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_BUZZER_H */
