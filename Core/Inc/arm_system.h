#ifndef ARM_SYSTEM_H
#define ARM_SYSTEM_H

#include <stdbool.h>
#include <stdint.h>

#include "app_config.h"      /* ArmPose / arm_poses / ARM_POSE_COUNT / arm_first_axis_mode */

/*
 * 机械臂多姿态控制（两个 M3508 都在 CAN1：大臂=电调ID1，小臂=电调ID2）
 *
 * 姿态表 ArmPose / arm_poses[]、先动轴开关等**可调参数都在 app_config.h/.c**，
 * 本文件只描述「时序状态机」：
 *   收到命令 → 先动一个轴 → 到位后再动另一个轴 → 完成
 */

typedef enum {
    ARM_SYSTEM_BOOT = 0,
    ARM_SYSTEM_WAIT_FEEDBACK,
    ARM_SYSTEM_MOVING,
    ARM_SYSTEM_HOLDING,
    ARM_SYSTEM_FAULT
} ArmSystemState;

/* 动作时序：两个轴不同时动，先动一个，到位后再动另一个 */
typedef enum {
    ARM_SEQ_IDLE = 0,       /* 空闲，等新命令 */
    ARM_SEQ_FIRST_MOVING,   /* 第一轴已下发，等它到位 */
    ARM_SEQ_SECOND_MOVING,  /* 第二轴已下发，等它到位 */
    ARM_SEQ_SETTLING        /* 该动的轴都到位了，最后等舵机也转到位再算完成 */
} ArmSequenceStep;

typedef struct {
    volatile ArmSystemState state;
    volatile ArmSequenceStep sequence_step;
    volatile uint8_t current_command;
    volatile uint8_t pending_command;
    volatile uint8_t target_pose;
    volatile uint8_t first_axis;        /* 本次动作先动的轴（就是 motor[] 下标）*/
    volatile uint32_t accepted_commands;
    volatile uint32_t ignored_bytes;
    volatile bool command_pending;
    volatile bool self_test_passed;
    volatile uint32_t fault_code;
    /* 上电时置 true：这一次动作是开机自动排队的 0x01，只把大臂小臂带回待机位置，
     * **不去动舵机** —— 舵机的上电姿态由 servo_boot_deg_* 决定，要保持住；
     * 只有真正从串口收到的命令才会顺带套用姿态里的舵机角度。
     * ⚠ 以后新增字段一律加在结构体最后，免得改乱前面字段的偏移。 */
    volatile bool skip_pose_servos;
    /* 本次动作「后动」的轴（ARM_AXIS_NONE = 这条只动一个轴，或只动舵机）。
     * 「先动」的轴就是上面的 first_axis。 */
    volatile uint8_t second_axis;
    /* 上电时置 true：开机自动排的那次动作完成后**不往串口回应答**
     * （主机根本没发过这条命令）。收到串口命令后这个标志就清掉。 */
    volatile bool skip_done_report;
    /* 本次任务的起始时刻(HAL_GetTick)，用来算超时；见 APP_TASK_TIMEOUT_MS */
    volatile uint32_t task_start_ms;
} ArmSystem;

extern volatile ArmSystem arm_system;

/* 先动轴覆盖开关 arm_first_axis_mode 和取值 ArmFirstAxisMode 都搬到了
 * app_config.h（调参统一放那儿），这里不再重复声明。 */

void ArmSystem_Init(void);
void ArmSystem_OnCommandByte(uint8_t command);
void ArmSystem_ControlTick1ms(void);
void ArmSystem_FaultStop(uint32_t fault_code);

#endif
