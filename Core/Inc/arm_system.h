#ifndef ARM_SYSTEM_H
#define ARM_SYSTEM_H

#include <stdbool.h>
#include <stdint.h>

#include "app_config.h"      /* APP_SERVO_COUNT */
#include "motor_control.h"   /* 轴索引 MOTOR_INDEX_ARM / MOTOR_INDEX_FOREARM 的唯一来源 */

/*
 * 机械臂多姿态控制（两个 M3508 都在 CAN1：大臂=电调ID1，小臂=电调ID2）
 *
 * 设计原则：**这张表只写「人话」**，也就是
 *   - 两个轴各自相对「上电位置」的角度（单位：度，正数 = 标定的正方向）
 *   - 本次动作先动哪个轴
 *   - 这条姿态下三个舵机各自的角度（单位：度）
 * 至于「度 → 转子计数」的换算、两个轴减速组不同（大臂 36行星14:1、
 * 小臂 36行星5.2:1）带来的差异，全部由 arm_system.c 里的
 * ARM_OFFSET_FROM_DEG() / ARM_FOREARM_OFFSET_FROM_DEG() 负责。
 * 所以这里**不出现任何计数、减速比、命令号分支** —— 改姿态只改这张表。
 */
typedef struct {
    int16_t arm_deg;        /* 大臂角度(度)，相对上电位置 */
    int16_t forearm_deg;    /* 小臂角度(度)，相对上电位置 */
    uint8_t first_axis;     /* 本次动作先动哪个轴：MOTOR_INDEX_ARM 或 MOTOR_INDEX_FOREARM */
    int16_t servo_deg[APP_SERVO_COUNT];   /* 这条姿态下三个舵机各自的角度(度) */
} ArmPose;

/*
 * 姿态数量，同时也就是支持的串口命令条数：
 *   命令 0x01 → arm_poses[0]，0x02 → arm_poses[1]，…，0x0N → arm_poses[N-1]
 * 想加姿态：加一行 + 把这个数改大即可，命令解析会自动跟着放宽，
 * 不需要再去改任何 0x03 / 边界判断之类的写死代码。
 */
#define ARM_POSE_COUNT 3U

/*
 * 姿态表放在 RAM 里并且是 volatile 的，所以在 Ozone 里可以直接改
 * arm_poses[i].arm_deg / forearm_deg / first_axis，下一条命令立刻生效，
 * 不用重新编译烧录。（角度单位就是「度」，不用自己算编码器计数。）
 */
extern volatile ArmPose arm_poses[ARM_POSE_COUNT];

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
    ARM_SEQ_SECOND_MOVING   /* 第二轴已下发，等它到位 */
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
} ArmSystem;

extern volatile ArmSystem arm_system;

/*
 * ===== 全局覆盖开关（一般用不上，保持 0 即可）=====
 * 正常情况「哪个轴先动」是**每个姿态各自配**的，见 arm_poses[].first_axis。
 * 这个变量只是临时试验用的「一刀切」开关，在 Ozone 里改，下一条命令生效：
 *
 *   0 = AUTO    ：按 arm_poses[].first_axis 走        ← 出厂默认，正常用这个
 *   1 = 大臂先动：忽略表里的设置，所有动作都先动大臂(ID1)
 *   2 = 小臂先动：忽略表里的设置，所有动作都先动小臂(ID2)
 *
 * 填其他任何值都按 AUTO 处理（安全兜底）。
 * 注意：只在「动作开始时」被读取；动作执行到一半再改，当前这次仍按原顺序走完。
 */
extern volatile uint8_t arm_first_axis_mode;

/* 覆盖开关取值，与 arm_first_axis_mode 配合使用 */
typedef enum {
    ARM_FIRST_AXIS_AUTO    = 0,
    ARM_FIRST_AXIS_ARM     = 1,
    ARM_FIRST_AXIS_FOREARM = 2
} ArmFirstAxisMode;

void ArmSystem_Init(void);
void ArmSystem_OnCommandByte(uint8_t command);
void ArmSystem_ControlTick1ms(void);
void ArmSystem_FaultStop(uint32_t fault_code);

#endif
