/**
 * @file    app_track.h
 * @brief   视觉闭环跟随（俯视相机 → 香橙派算球心 (x,y)mm → 逐帧发增量）
 *
 * 场景（用户 2026-10-16 确认）：检测在**香橙派**上做，相机**俯视**工作平面，
 * 最终目的是**抓球**，球是**慢速**的（先不做预测）。
 *
 * 设计要点：
 *   - 上位机每帧发**相对当前目标的增量**（int8，±127mm），走现有 6 字节帧的
 *     `SUB` / `A3` 两个字节（`AA 20 ZONE dx dy 55`），**帧长不变**；
 *   - 本地只保留**最新目标**（不排队），1kHz 里按 `g_params.track_vmax_mm_s`
 *     限速逼近，再逆解 → `App_Motor_PosStart()` 下发关节设定点；
 *   - **不等待到位**（与序列模式互斥；启动时会 `App_Kin_Stop()` 停掉走位插补）；
 *   - 目标过期（> `g_params.track_stale_ms` 没有新帧）⇒ 停住并保持当前设定点；
 *   - 目标超出可达环带 ⇒ 截断到环带边界（不会让 IK 失败而丢控制）。
 *
 * ⚠️ 末端姿态（腕关节舵机）不在本模块里管：抓取前请先用 `wrist` / `grip`
 *    把腕摆到抓取姿态，再 `track on`。
 */
#ifndef APP_TRACK_H
#define APP_TRACK_H

#include <stdint.h>

/** 初始化（清零状态；在 App_System_Init 里调用）。 */
void App_Track_Init(void);

/** 进入跟随模式。返回 1 = 成功；0 = 失败（电机未使能）。 */
uint8_t App_Track_Start(void);

/** 退出跟随模式（保持当前关节设定点，不主动停电机）。 */
void App_Track_Stop(void);

/** 是否在跟随模式。 */
uint8_t App_Track_IsActive(void);

/** 上位机增量（mm）：相对**当前目标**加减。dx/dy 建议 ±1..±127。 */
void App_Track_SetDeltaMm(int16_t dx_mm, int16_t dy_mm);

/** 直接设绝对目标（mm）；调试台 `track <x> <y>` 用。 */
void App_Track_SetTargetMm(float x_mm, float y_mm);

/** 1kHz 调用：限速 → 逆解 → 下发关节设定点。 */
void App_Track_Tick(void);

/** 调试台打印状态。 */
void App_Track_Status(void);

#endif /* APP_TRACK_H */
