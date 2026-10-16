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

/**
 * ★ 方案 A（推荐，2026-10-16 用户选定）：上位机发**绝对坐标**，帧自包含、可自校正。
 * 用法：**两帧连发**，`SUB`=低字节、`A3`=高字节（小端 int16，单位 mm）：
 *     AA 22 ZONE xL xH 55      （X）
 *     AA 23 ZONE yL yH 55      （Y）
 * 只有 X/Y **两帧都在 APP_TRACK_PAIR_MS 内到齐**才更新目标（否则整对丢弃，
 * 等下一对）—— 这样丢帧/错序都不会让机械臂"斜着走一下"。
 */
void App_Track_SetAbsX(int16_t x_mm);
void App_Track_SetAbsY(int16_t y_mm);

/** 一对 X/Y 允许的最大间隔（ms）：超过就丢弃这一对。 */
#define APP_TRACK_PAIR_MS 20U

/** 直接设绝对目标（mm）；调试台 `track <x> <y>` 用。 */
void App_Track_SetTargetMm(float x_mm, float y_mm);

/** 1kHz 调用：限速 → 逆解 → 下发关节设定点。 */
void App_Track_Tick(void);

/** 调试台打印状态。 */
void App_Track_Status(void);

/* ==================================================================
 * ★ 观测/日志（2026-10-16 排查"机械臂不跟随"新增）—— **纯计数，不改控制逻辑**
 * ------------------------------------------------------------------
 * 为什么必须有：跟随链路有 4 条**【静默 return】**：
 *   ① 没进跟随就收到目标（`SetAbsX/Y` / `SetDeltaMm` 直接 return）
 *   ② X/Y 两帧超过 `APP_TRACK_PAIR_MS` ⇒ 整对丢弃
 *   ③ 目标超过 `track_stale_ms` ⇒ `App_Track_Tick()` 直接返回
 *   ④ 落在死区 / 逆解不可达 ⇒ `App_Track_Tick()` 直接返回
 * 而 `0x22/0x23` 是 `need_resp=0` 的**高频帧、不回帧** ⇒ 上述任一条发生时，
 * 从外部看与"程序坏了"完全一样。这里逐条计数，使断点可判。
 *
 * ★★ 打印预算（硬约束）：
 *   调试台 = 软件串口 **PF0/PF1 @9600 8N1（≈1.04 ms/字节）**；
 *   `App_Track_Tick()` 跑在 **1kHz** 任务里 ⇒ **绝对不许在 Tick 内打印**。
 *   正确用法（见 `Core/Src/freertos.c` 的协议任务）：
 *       App_Track_SetDebug(1);
 *       // 5ms 任务里再节流：每 500ms 调一次
 *       App_Track_DumpStats();     // 每次只打 1 行（3 行轮转），单次阻塞 ~50ms
 * ================================================================== */
void App_Track_SetDebug(uint8_t level);   /* 0=关(默认) / 1=汇总 / 2=另加逐帧丢弃行 */
uint8_t App_Track_GetDebug(void);
void App_Track_DumpStats(void);           /* 必须在低频任务里节流调用 */
void App_Track_ResetStats(void);

#endif /* APP_TRACK_H */
