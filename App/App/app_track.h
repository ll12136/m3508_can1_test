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

/* ==================================================================
 * ★★ 新方案（2026-10-16）：**垂直下落抓取**（协议指令 `0x0E`）
 * ------------------------------------------------------------------
 * 香橙派侧流程：
 *   `0x0D A1=1`(或 0x02) 使能  →  `0x21 A1=1` 进入跟随
 *   →  反复发 `0x20`（小步平移，int8 mm/轴）直到"差不多"
 *   →  `0x21 A1=0` **停**  →  发 `0x0E`（本模块：垂直下落 + 抓）
 *
 * 本模块只做**"垂直"和"抓"**两件事：
 *   1) 以**当前指令点** (x, y) 为基准，**只改 y**：目标 = (x, y − depth)
 *      ⇒ `x` 全程严格不变，**纯垂直下落、不做任何横移**；
 *   2) 期间把 IK"末端指向"设成与跟随期同一个值（`g_params.track_end_dir_rad`）——
 *      否则退出跟随时还回去的默认指向会让末端姿态在下降途中变化，
 *      看着就是"斜着往下走"；结束后还原；
 *   3) 到达并**核实到位**（`App_Motor_IsPosArrived()`）后闭合夹爪
 *      （`App_Grip_Do(APP_GRIP_CLOSE)`，与 `0x0A` 同口径：舵机开环，不额外等）。
 *
 * ⚠️ 下落**不受 `track_stale_ms`(200ms) 约束** —— 它是一次要跑完的动作，
 *    不是高频流；只受 `g_params.prog_settle_timeout_ms` 停稳超时保护。
 * ================================================================== */

/**
 * @brief 启动"垂直下落抓取"。
 * @param depth_mm 下落深度（mm，**正数 = 向下**）；传 0 则用 `g_params.track_descend_mm` 兜底。
 * @return 1 = 已启动；0 = 拒绝（深度未指定 / 已有一次下落未取走结果）
 *
 * ⚠️ 深度没有任何默认值来源时**直接拒绝**（回 ERR_EXEC），
 *    绝不猜一个深度让机械臂往下扎。
 */
uint8_t App_Track_StartDescend(int16_t depth_mm);

/** 1 = 下落抓取正在进行中（MOVE/SETTLE 阶段）。 */
uint8_t App_Track_DescendBusy(void);

/** 下落抓取的一次性结果：1 = 已到位并已下发夹取；0 = 超时/逆解失败。 */
uint8_t App_Track_DescendLastOk(void);

/** 取走结果、复位状态（调用方读完 LastOk 后必须调，否则下一次 0x0E 会被拒）。 */
void App_Track_DescendClear(void);

/** 打印下落抓取的结果一行（**只能在 5ms 低频上下文调**，不在 1kHz 任务里调）。 */
void App_Track_DescendReport(void);

/* ==================================================================
 * ★★ 新方案（2026-10-16）：**单步平移**（协议指令 `0x24`）
 * ------------------------------------------------------------------
 * 与 `0x20`（帧内直接给 dx/dy 毫米）的区别：
 *   **每步走多远是臂侧的变量 `g_params.track_step_mm`**，
 *   香橙派只说"方向 + 步数" ⇒ 它**不必知道 mm 刻度**（也就不用做像素→mm 标定）。
 *
 * 实际位移 = |steps| × `g_params.track_step_mm`，方向由 `dir_code` 选：
 *   0 = +x、1 = −x、2 = +y、3 = −y
 * （哪个方向算"前/后"由香橙派决定 —— 待补充：与香橙派约定的轴/符号对应。）
 *
 * 复用 `0x20` 同一条增量通道（`App_Track_SetDeltaMm`）：累加到 `s_tgt_x/y`
 * 后按 `track_vmax_mm_s` 限速逼近。⇒ 与 `0x20` 完全同一套动力学，
 *   也**同样只在"已开跟随"（0x21 A1=1）时生效**，未开时静默丢弃
 *   （该情形由 `track dbg 1` 的 `in` 计数可见）。
 * ================================================================== */

/**
 * @brief 单步平移。
 * @param steps    步数（有符号 int8；正/负只是相反方向，配合 dir_code 用）
 * @param dir_code 方向码：0=+x、1=−x、2=+y、3=−y；其它值 = 非法
 * @return 1 = 已受理（增量已累加）；0 = 拒绝（`track_step_mm` 未设置 / 方向码非法）
 */
uint8_t App_Track_Step(int8_t steps, uint8_t dir_code);

#endif /* APP_TRACK_H */
