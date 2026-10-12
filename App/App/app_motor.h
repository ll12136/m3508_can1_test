/**
 * @file    app_motor.h
 * @brief   应用层：机械臂关节电机。
 *
 * 职责：把两个 M3508 映射到「肩」「肘」，并对外提供：
 *   - 初始化与 1kHz 控制入口
 *   - 使能/失能（安全开关）
 *   - 状态查询（给命令行和状态上报用）
 *
 * 分层：本模块属于 App 层，依赖 Devices/dvc_m3508 与 Bsp/bsp_can。
 *
 * ⚠️ 安全设计：**默认失能**。
 *    上电后电机不输出任何电流，必须显式 `motor on` 才动。
 *    这是为了在自己家里调试时不会一上电就猛地动作。
 */

#ifndef APP_MOTOR_H
#define APP_MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/** 关节编号。 */
typedef enum
{
    APP_JOINT_SHOULDER = 0,   /* 肩：M3508 ID 1（反馈 0x201） */
    APP_JOINT_ELBOW    = 1,   /* 肘：M3508 ID 2（反馈 0x202） */
    APP_JOINT_COUNT    = 2
} Enum_App_Joint;

/** 初始化 CAN + 电机对象。在 osKernelStart() 之前调用一次。 */
void App_Motor_Init(void);

/** 1kHz 控制入口。在 armCtrlTask 里调用。 */
void App_Motor_Task1kHz(void);

/** 使能 / 失能全部电机。失能会立刻把电流清零。 */
void App_Motor_Enable(uint8_t on);
uint8_t App_Motor_IsEnabled(void);

/**
 * @brief 开环点动：给指定关节一个固定电流，**限时自动停**。
 *
 * 用途：第一次让关节动起来时的安全验证 —— 用很小的电流（建议 100~300，
 * 即满量程的 0.6%~1.8%）轻轻动一下，确认：
 *   - 转向符号（编码器增大对应哪个方向）
 *   - 有没有机械干涉、异响
 *   - 需要多大电流才能克服重力
 *
 * ⚠️ 安全设计：
 *   1. **限时自动停**（默认 3 秒），防止"给了电流忘了停"
 *   2. 每 1ms 控制周期都重新设定电流，不给残留值任何机会
 *   3. 失能（`motor off`）会立刻取消点动
 *   4. 只在开环模式下有效 —— 别和 PID 同时跑
 *
 * @param joint    要动的关节
 * @param current  电流值，C620 标度 ±16384（正值/负值对应两个转向）
 * @param ms       持续时间；传 0 用默认 3 秒
 */
void App_Motor_JogStart(Enum_App_Joint joint, float current, uint32_t ms);

/** 立刻停止点动并清零电流。 */
void App_Motor_JogStop(void);

/** 设置关节安装方向（sign > 0 正向，< 0 反向）。改完应重新 zero。 */
void App_Motor_SetDir(Enum_App_Joint joint, int8_t sign);

/**
 * @brief 打印「减速比标定」信息：相对零点的转子圈数 + 度。
 *
 * 用途：确定**总减速比**（内置 19.2:1 × 外加减速器）。
 *
 * 标定步骤：
 *   1) motor off ; zero
 *   2) 记下本命令显示的「转子圈数」
 *   3) 手动把关节顺时针转，直到**目视回到完全相同的物理位置**
 *      （输出轴正好转了一整圈）
 *   4) 再跑本命令，读新的「转子圈数」
 *   5) **总减速比 = 两次圈数之差**
 *
 * 用"转一圈回到原位"的好处：不需要知道任何精确角度，只靠目视对齐。
 */
void App_Motor_PrintRatio(void);

/** 读回关节安装方向。 */
int8_t App_Motor_GetDir(Enum_App_Joint joint);

/**
 * @brief 设置关节软限位（rad）。角度越界会立刻切断该关节输出。
 * @return 0 = 成功，1 = 参数非法（min>=max，或区间超过整圈）
 */
uint8_t App_Motor_SetLimit(Enum_App_Joint joint, float min_rad, float max_rad);

/** 读回软限位。 */
void App_Motor_GetLimit(Enum_App_Joint joint, float *min_rad, float *max_rad);

/* ---- 定点控制（走到目标角度并保持） ---- */

/** 让关节走到目标角度。会自动使能。 */
void App_Motor_PosStart(Enum_App_Joint joint, float target_rad);

/** 现场调死区（rad）。 */
void App_Motor_SetDeadband(Enum_App_Joint joint, float db_rad);

/** 设死区误差补偿偏置（rad）。有效目标 = 用户目标 - bias。 */
void App_Motor_SetPosBias(Enum_App_Joint joint, float bias_rad);

/** 设冻结保持电流（带符号）。0 = 不给（自锁关节）。 */
void App_Motor_SetHold(Enum_App_Joint joint, float current);

/** 读回偏置。 */
float App_Motor_GetPosBias(Enum_App_Joint joint);

/** 退出位置模式。 */
void App_Motor_PosStop(Enum_App_Joint joint);

/** 设置摩擦补偿电流（方向分离：up = ang 增大方向，down = ang 减小方向）。 */
void App_Motor_SetBreakaway(Enum_App_Joint joint, float up, float down);

/** 设刹车区（rad）。接近目标 |err|<zone 且 |omega|>omega_brake 时施加反向制动。 */
void App_Motor_SetBrake(Enum_App_Joint joint, float zone_rad, float omega_brake);

/** 设制动强度：底噪电流 / 比例增益。 */
void App_Motor_SetBrakeParam(Enum_App_Joint joint, float current, float gain);

/** 开关自适应补偿（默认开）。 */
void App_Motor_SetAdaptive(Enum_App_Joint joint, uint8_t on);

/** 调自适应参数：起点 / 上限 / 爬升步长。 */
void App_Motor_SetAdaptParam(Enum_App_Joint joint, float start, float max, float step);

/** 打印该关节学到的补偿表（按角度分格）。 */
void App_Motor_DumpAdaptTable(Enum_App_Joint joint);

/** 清空补偿表（全填爬升起点），从零重新学。 */
void App_Motor_ClearAdaptTable(Enum_App_Joint joint);

/** 恢复出厂表（大臂回到实机学到的初值）。 */
void App_Motor_ResetAdaptTable(Enum_App_Joint joint);

/** 重置单个格子（清爬飞的坏值）。 */
void App_Motor_ResetBucket(Enum_App_Joint joint, uint8_t bucket);

/** 设自适应停爬时间（ms）。 */
void App_Motor_SetAdaptStall(Enum_App_Joint joint, float stall_ms);

/** 设「力给多了」判据：滑行角速度门限 / 每次降值步长。 */
void App_Motor_SetSlackParam(Enum_App_Joint joint, float omega, float decay);

/**
 * @brief 现场调角度环（PID_Angle）参数，不用重烧。
 *
 * @param kp,ki,kd,kf   PID 四系数
 * @param i_out_max     积分项输出上限（0 = 不分离）
 * @param out_max       总输出上限（rad/s）
 * @param d_first       1 = 微分先行开，0 = 关
 */
void App_Motor_SetAnglePid(Enum_App_Joint joint,
                           float kp, float ki, float kd, float kf,
                           float i_out_max, float out_max,
                           uint8_t d_first);

/** 现场调速度环（PID_Omega）参数。参数同 App_Motor_SetAnglePid。 */
void App_Motor_SetOmegaPid(Enum_App_Joint joint,
                           float kp, float ki, float kd, float kf,
                           float i_out_max, float out_max,
                           uint8_t d_first);

/** 把当前补偿表按「可粘贴进 C 代码」的格式打出来，方便固化。 */
void App_Motor_ExportTable(Enum_App_Joint joint);

/** 打印定点控制状态（目标/误差/是否到位/摩擦补偿值）。 */
void App_Motor_PrintPos(void);

/** 点动剩余毫秒数；没在点动时返回 0。 */
uint32_t App_Motor_JogLeftMs(void);

/**
 * @brief 两个关节是否都已到位（位置环已冻结在死区内）。
 *
 * 用途：给任务层做"到位门控" —— `prog` 在抓取点必须等真正停稳
 *       才能动夹爪，否则会在移动中夹空或夹歪。
 */
uint8_t App_Motor_IsPosArrived(void);

/** 读回某关节当前误差（用户目标 − 当前角，rad）。 */
float App_Motor_GetPosError(Enum_App_Joint joint);

/**
 * @brief 把两个关节的**当前位置**都设为机械零点（Now_Angle 立刻变 0）。
 *
 * 用途：没有限位开关时的回零办法 —— 手动把臂摆到机械零位，再敲 `zero`。
 *
 * ⚠️ 只在本次上电有效。M3508 编码器是单圈增量，上电不知道关节在哪，
 *    所以"上电位置 = 零点"是当前的临时方案；等装了限位开关，
 *    应该改成开机自动顶限位回零。
 */
void App_Motor_SetZero(void);

/**
 * @brief 打印一行电机诊断（给命令行用）。
 *
 * 内容：每个关节的在线状态、角度、转速、温度、离线毫秒数，
 * 外加 CAN 总线的 ESR / 收发统计。
 */
void App_Motor_PrintStatus(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_MOTOR_H */
