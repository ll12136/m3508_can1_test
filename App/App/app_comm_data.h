/**
 * @file    app_comm_data.h
 * @brief   香橙派指令表 —— **命令 ID <-> 动作**的对应关系。
 *
 * ⚠️ 真正的表在 `app_comm_data.c` 里，改命令请改那个文件。
 *
 * ★ 舵机动作和机械臂走位**已经搬到 `app_do.c`** ——
 *   那个文件是唯一的"动作表"，这里只剩协议层需要的东西。
 */

#ifndef APP_COMM_DATA_H
#define APP_COMM_DATA_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 一条指令对应的动作。 */
typedef enum
{
    COMM_ACT_NONE = 0,      /* 占位：只回 OK，不做任何事 */
    COMM_ACT_ACTION,        /* 跑一条编排动作（app_do 的槽位）*/
    COMM_ACT_RUN_POINT,     /* 跑一个抓取点位（调 App_Prog_Run）*/
    COMM_ACT_GRIP,          /* 夹爪夹取（闭合，就地动作、不移动机械臂） */
    COMM_ACT_OPEN,          /* 夹爪松手（张开） */
    COMM_ACT_OPEN_LOOSE,    /* 夹爪松开位（比松手更开：放球/松脱） */
    COMM_ACT_MOTOR_EN,      /* ★ 电机使能：SUB = 1 开 / 0 关（视觉流程由上位机控制） */
    COMM_ACT_TRACK,         /* ★ 视觉跟随：SUB/A3 两字节 = dx/dy 增量（int8，mm）*/
    COMM_ACT_TRACK_EN,      /* ★ 视觉跟随开关：SUB = 0 关 / 1 开（1 失败回 ERR_EXEC）*/
    COMM_ACT_TRACK_X,       /* ★ 方案 A：绝对 X（SUB+A3 = 小端 int16，mm），成对生效 */
    COMM_ACT_TRACK_Y,       /* ★ 方案 A：绝对 Y（同上） */
    COMM_ACT_TRACK_DESCEND, /* ★★ 新方案：**垂直下落抓取**（在当前位置只往下走，到位后夹取）*/
    COMM_ACT_TRACK_STEP,    /* ★★ 新方案：**单步平移**（A1=步数 int8，A2=方向码；步长=g_params.track_step_mm）*/
    COMM_ACT_STOP           /* 中止当前任务 */
} Enum_Comm_Action;

/* ==================================================================
 * 上电初始角度
 * ------------------------------------------------------------------
 * ⚠️ 这三个宏和 `app_do.c` 的 `s_step_boot[]` **必须保持一致** ——
 *    改表时要一起改宏。
 *
 * 为什么要"两份"：
 *   TIM1 启动那一刻的 compare 值决定了舵机收到的**第一个脉冲**。
 *   如果先启到中位、再由动作表改到目标，舵机就会先往中位动一下
 *   （"刚上电来回摆一下"就是这个原因）。
 *   所以启动前就得知道目标值 —— 只能靠编译期常量。
 *
 * 三个通道统一 270 度量程（0.5ms=0度，2.5ms=270度）。
 */
/* ⚠️ 只有腕关节还用宏（它不属于夹爪）。
 *   两个夹爪**不再用宏** —— `App_Comm_BootDeg()` 直接读
 *   `app_grip.c` 的标定值，避免"预装载 vs boot 动作"两份数据打架。
 *
 *   ★ 腕关节必须 = 联动 bias（app_wrist.c 的 WRIST_BIAS_DEG_DEFAULT）。 */
#define SERVO_BOOT_DEG_WRIST   143.0f

/** 上电初始**角度**（按 Enum_Bsp_Servo 下标取）。 */
float App_Comm_BootDeg(uint8_t ch);

/** 把（命令, 子命令）合成动作 ID。 */
#define COMM_ACT_ID(cmd, sub)   ((uint16_t)(((uint16_t)(cmd) << 8) | (uint8_t)(sub)))

/* ==================================================================
 * 指令表
 * ================================================================== */

/** 指令表条目。 */
typedef struct
{
    uint8_t cmd_id;         /* 命令 ID（帧的第 2 字节）*/
    uint8_t action;         /* Enum_Comm_Action */
    uint8_t param;          /* RUN_POINT: 点位下标(0~5)；ACTION: 子命令 */
    uint8_t need_resp;      /* 1 = 任务跑完后主动回一帧 DONE / ERR_EXEC */
} Struct_Comm_Cmd;

/** 命令表条目数。 */
uint8_t App_Comm_CmdCount(void);

/** 查表。未找到返回 NULL。 */
const Struct_Comm_Cmd *App_Comm_Lookup(uint8_t cmd_id);

/** 打印整张命令表（给 `comm` 命令用）。 */
void App_Comm_DumpTable(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_COMM_DATA_H */
