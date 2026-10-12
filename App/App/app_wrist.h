/**
 * @file    app_wrist.h
 * @brief   应用层：腕关节联动（保持末端水平）。
 *
 * 原理：3 自由度平面臂，末端姿态 = 三个关节角之和。
 *       要让末端保持某个固定姿态，腕关节必须**反向补偿**另外两个关节：
 *
 *          腕关节舵机角(度) = (K1*大臂角 + K2*小臂角)*180/pi + bias(度)
 *
 *       系数 K1/K2 无量纲，bias 单位是**度**（和舵机标尺一致）。
 *       实机标定：折叠位（两关节都 0）时舵机应在 **139 度**。
 *
 * ⚠️ 现在**上电默认关闭**（gain = 0）。需要末端保持水平时手动敲 `wrist on`。
 *    联动只在两个关节电机**使能且在线**时才真正动作。
 */

#ifndef APP_WRIST_H
#define APP_WRIST_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 初始化（把舵机置到偏置对应的位置）。 */
void App_Wrist_Init(void);

/** 周期调用（建议 100Hz，和 housekeeping 任务一起）。 */
void App_Wrist_TaskLoop(void);

/**
 * @brief 设置联动系数。
 * @param k1       大臂角系数（无量纲）。大臂抬高对应舵机增大 -> 取正。
 * @param k2       小臂角系数（无量纲）。小臂抬高对应舵机增大 -> 取负。
 * @param bias_deg 偏置，单位**度**。= 两关节都在 0（折叠位）时舵机应处的角度。
 *                 实测为 139 度。
 */
void App_Wrist_SetCoef(float k1, float k2, float bias_deg);

/** 读回系数（bias 单位是度）。 */
void App_Wrist_GetCoef(float *k1, float *k2, float *bias_deg);

/**
 * @brief 设联动增益 0.0 ~ 1.0。
 *
 * 0 = 完全不联动（腕关节停在偏置位置）
 * 1 = 完整联动
 *
 * 标定时从 0 慢慢往上加，看方向对不对。
 */
void App_Wrist_SetGain(float gain);

/** 读回增益。 */
float App_Wrist_GetGain(void);

/** 开关联动。 */
void App_Wrist_Enable(uint8_t on);

/** 是否已使能。 */
uint8_t App_Wrist_IsEnabled(void);

/** 打印腕关节联动状态。 */
void App_Wrist_Dump(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_WRIST_H */
