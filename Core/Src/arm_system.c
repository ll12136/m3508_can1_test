#include "arm_system.h"
#include "app_config.h"
#include "motor_control.h"
#include "servo_control.h"

/* 轴索引直接就是 motor[] 的下标 */
#define ARM_AXIS_ARM     MOTOR_INDEX_ARM
#define ARM_AXIS_FOREARM MOTOR_INDEX_FOREARM

/*
 * ===== 姿态表（唯一要改的地方）=====
 * 一条姿态 = 大臂角度 + 小臂角度 + 先动哪个轴 + 三个舵机各自的角度。
 * 角度单位都是「度」，正数 = 标定的正方向，基准是各自上电时的位置。
 *
 *   0x01 待机
 *   0x02 竖直
 *   0x03 夹取
 *
 * 度 → 编码器计数的换算（含两个轴不同的 14:1 / 5.2:1）在下面的 axis_offset()
 * 里统一做，这里不掺任何计数。
 * 舵机那三个角度会被原样交给 servo_control，由它做行程限幅和脉宽换算。
 */
volatile ArmPose arm_poses[ARM_POSE_COUNT] = {
    /* 大臂°  小臂°  先动轴                 三个舵机角度°          命令 */
    {   0,     0,   MOTOR_INDEX_ARM,     { 30,  10,  30 } },   /* 0x01 待机 */
    {  80,    90,   MOTOR_INDEX_FOREARM, { 60,  90,  90 } },   /* 0x02 竖直 */
    { 120,   120,   MOTOR_INDEX_ARM,     { 90,  90,  90 } },   /* 0x03 夹取 */
};

volatile ArmSystem arm_system;

/*
 * 全局覆盖开关，见 arm_system.h。默认 AUTO = 按上面每个姿态自己的设置走。
 */
volatile uint8_t arm_first_axis_mode = ARM_FIRST_AXIS_AUTO;

/* 自检：只验证命令解析逻辑（0x01~ARM_POSE_COUNT 接受，其余忽略） */
static bool run_command_self_test(void)
{
    ArmSystem_OnCommandByte(0x00U);
    if (arm_system.command_pending || arm_system.ignored_bytes != 1U) {
        return false;
    }
    for (uint8_t command = 0x01U; command <= (uint8_t)ARM_POSE_COUNT; command++) {
        ArmSystem_OnCommandByte(command);
        if (!arm_system.command_pending || arm_system.pending_command != command) {
            return false;
        }
        arm_system.command_pending = false;
    }
    const uint8_t previous = arm_system.pending_command;
    ArmSystem_OnCommandByte(0xFFU);
    return arm_system.accepted_commands == ARM_POSE_COUNT &&
        arm_system.ignored_bytes == 2U &&
        !arm_system.command_pending && arm_system.pending_command == previous;
}

/*
 * 把姿态表里的「度」换算成该轴的转子计数偏移。
 * 两个轴的外接减速组不同（大臂 36行星14:1 → 6118 计数/度；
 * 小臂 36行星5.2:1 → 2272 计数/度），所以必须按轴分别用各自的宏，不能混用。
 */
static int32_t axis_offset(uint8_t axis, const volatile ArmPose *pose)
{
    if (axis == ARM_AXIS_ARM) {
        return ARM_OFFSET_FROM_DEG(pose->arm_deg);
    }
    return ARM_FOREARM_OFFSET_FROM_DEG(pose->forearm_deg);
}

static uint8_t axis_second(uint8_t first)
{
    return (first == ARM_AXIS_ARM) ? ARM_AXIS_FOREARM : ARM_AXIS_ARM;
}

/*
 * 决定本次动作由哪个轴先动：
 *   1) 全局覆盖开关非 0 时，优先听它的（临时试验用）；
 *   2) 否则完全由姿态表里的 first_axis 决定 —— 代码里不再有「0x01 就小臂先」
 *      这类写死的规则，想改顺序只改表。
 */
static uint8_t resolve_first_axis(uint8_t command)
{
    if (arm_first_axis_mode == (uint8_t)ARM_FIRST_AXIS_ARM) {
        return ARM_AXIS_ARM;
    }
    if (arm_first_axis_mode == (uint8_t)ARM_FIRST_AXIS_FOREARM) {
        return ARM_AXIS_FOREARM;
    }

    const uint8_t configured = arm_poses[command - 1U].first_axis;
    if (configured == ARM_AXIS_ARM || configured == ARM_AXIS_FOREARM) {
        return configured;
    }
    /* 表里填了非法值时的安全兜底：大臂先动 */
    return ARM_AXIS_ARM;
}

/*
 * 把某条姿态里带的三个舵机角度套用下去。
 * 在「本次动作刚开始」时调用：这样即使大臂/小臂因为被挡住一直没到位，
 * 舵机也不会被卡住不动。舵机角度由 servo_control 做行程限幅和脉宽换算。
 */
static void apply_pose_servos(const volatile ArmPose *pose)
{
#if APP_SERVO_ENABLED
    for (uint8_t i = 0U; i < APP_SERVO_COUNT; i++) {
        Servo_SetTargetDeg(i, pose->servo_deg[i]);
    }
#else
    (void)pose;
#endif
}

void ArmSystem_Init(void)
{
    arm_system = (ArmSystem){0};
    const bool self_test_passed = run_command_self_test();
    arm_system = (ArmSystem){0};
    arm_system.self_test_passed = self_test_passed;
    arm_system.state = ARM_SYSTEM_WAIT_FEEDBACK;
    arm_system.sequence_step = ARM_SEQ_IDLE;
    /* 上电默认先回待机姿态（0x01） */
    arm_system.pending_command = 0x01U;
    arm_system.command_pending = true;
    /* 但这一次是开机自动排的：只让大臂小臂回待机位置，**别去动舵机**。
     * 舵机的上电姿态由 servo_boot_deg_1/2/3 决定，要一直保持到
     * 真正从串口收到命令为止。 */
    arm_system.skip_pose_servos = true;
}

void ArmSystem_OnCommandByte(uint8_t command)
{
    if (arm_system.state == ARM_SYSTEM_FAULT) {
        arm_system.ignored_bytes++;
        return;
    }

    /* ---- 姿态命令：0x01 ~ 0x0N（N = ARM_POSE_COUNT），交给时序状态机 ---- */
    if (command >= 0x01U && command <= (uint8_t)ARM_POSE_COUNT) {
        arm_system.pending_command = command;
        arm_system.command_pending = true;
        arm_system.accepted_commands++;
        return;
    }

#if APP_SERVO_ENABLED
    /* ---- 舵机动作命令：从 SERVO_ACTION_FIRST_COMMAND 起，一条对应动作表一行 ----
     * 舵机不参与大臂/小臂的先后顺序，所以这里直接把目标角度套上去就结束。 */
    if (command >= SERVO_ACTION_FIRST_COMMAND &&
        command < (uint8_t)(SERVO_ACTION_FIRST_COMMAND + SERVO_ACTION_COUNT)) {
        if (Servo_ApplyAction((uint8_t)(command - SERVO_ACTION_FIRST_COMMAND))) {
            arm_system.accepted_commands++;
        } else {
            arm_system.ignored_bytes++;
        }
        return;
    }
#endif

    /* ---- 其余字节一律忽略并计数，方便排查发错格式 ---- */
    arm_system.ignored_bytes++;
}

void ArmSystem_FaultStop(uint32_t fault_code)
{
    Motor_Stop();
    arm_system.command_pending = false;
    arm_system.sequence_step = ARM_SEQ_IDLE;
    arm_system.fault_code = fault_code;
    arm_system.state = ARM_SYSTEM_FAULT;
}

void ArmSystem_ControlTick1ms(void)
{
    if (arm_system.state == ARM_SYSTEM_FAULT) {
        return;
    }
    if (Motor_AnyFault()) {
        ArmSystem_FaultStop(1U);
        return;
    }

    switch (arm_system.sequence_step) {
    case ARM_SEQ_IDLE:

        if (arm_system.command_pending &&
            Motor_CanSetRelativeTarget(ARM_AXIS_ARM) &&
            Motor_CanSetRelativeTarget(ARM_AXIS_FOREARM)) {
            const uint8_t command = arm_system.pending_command;
            const volatile ArmPose *pose = &arm_poses[command - 1U];
            /* 先动哪个轴：全局覆盖开关优先，否则用姿态表里的 first_axis */
            const uint8_t first = resolve_first_axis(command);
            if (Motor_SetRelativeTarget(first, axis_offset(first, pose))) {
                /* 这条姿态自带的三个舵机角度，跟着动作一起下发。
                 * 例外：开机自动排的那次 0x01 不动舵机，让上电姿态保持住。 */
                if (!arm_system.skip_pose_servos) {
                    apply_pose_servos(pose);
                }
                arm_system.skip_pose_servos = false;
                arm_system.first_axis = first;
                arm_system.current_command = command;
                arm_system.target_pose = command;
                arm_system.command_pending = false;
                arm_system.sequence_step = ARM_SEQ_FIRST_MOVING;
            } else {
                ArmSystem_FaultStop(3U);
            }
        }
        break;

    case ARM_SEQ_FIRST_MOVING:
        /* 第一轴到位后，再下发第二轴 */
        if (motor[arm_system.first_axis].position_reached) {
            const uint8_t second = axis_second(arm_system.first_axis);
            const volatile ArmPose *pose = &arm_poses[arm_system.current_command - 1U];
            if (Motor_SetRelativeTarget(second, axis_offset(second, pose))) {
                arm_system.sequence_step = ARM_SEQ_SECOND_MOVING;
            } else {
                ArmSystem_FaultStop(3U);
            }
        }
        break;

    case ARM_SEQ_SECOND_MOVING:
        /* 第二轴也到位 → 本次动作完成 */
        if (motor[axis_second(arm_system.first_axis)].position_reached) {
            arm_system.sequence_step = ARM_SEQ_IDLE;
        }
        break;

    default:
        arm_system.sequence_step = ARM_SEQ_IDLE;
        break;
    }

    /* 状态汇总：两个电机都要有反馈才算就绪 */
    if (!motor[ARM_AXIS_ARM].feedback_seen ||
        !motor[ARM_AXIS_FOREARM].feedback_seen) {
        arm_system.state = ARM_SYSTEM_WAIT_FEEDBACK;
    } else if (arm_system.sequence_step != ARM_SEQ_IDLE) {
        arm_system.state = ARM_SYSTEM_MOVING;
    } else if (!arm_system.command_pending) {
        arm_system.state = ARM_SYSTEM_HOLDING;
    }
}
