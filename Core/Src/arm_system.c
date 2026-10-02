#include "arm_system.h"
#include "app_config.h"
#include "motor_control.h"
#include "servo_control.h"
#include "app_peripherals.h"   /* 任务完成应答要往串口回字节 */

/* 轴索引直接就是 motor[] 的下标 */
#define ARM_AXIS_ARM     MOTOR_INDEX_ARM
#define ARM_AXIS_FOREARM MOTOR_INDEX_FOREARM

/*
 * 姿态表 arm_poses[] 和先动轴覆盖开关 arm_first_axis_mode 都搬到
 * Core/Src/app_config.c 里了（调参统一放那儿），这里只做引用。
 * 本文件负责的是「时序」：谁先动、到位后动另一个。
 */

volatile ArmSystem arm_system;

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

/* 取某个轴在这条命令里的目标角度；ARM_ANGLE_KEEP 表示「这条不动这个轴」 */
static int16_t axis_deg(uint8_t axis, const volatile ArmPose *pose)
{
    return (axis == ARM_AXIS_ARM) ? pose->arm_deg : pose->forearm_deg;
}

static bool axis_moves(uint8_t axis, const volatile ArmPose *pose)
{
    return axis_deg(axis, pose) != ARM_ANGLE_KEEP;
}

/*
 * 决定本次动作的顺序，读的是表里**两列**：first_axis（先动）和 second_axis（后动）。
 *   - 两个轴都要动时，全局覆盖开关 arm_first_axis_mode 非 0 才优先听它的（临时试验用）
 *   - 表里填了「这条不动的轴」或者填了非法值 -> 当作 ARM_AXIS_NONE
 *   - 只写了后动轴、没写先动轴 -> 把它提到先动
 * 所以代码里没有任何「0x01 就小臂先」这类写死的规则，改顺序只改表。
 */
static void resolve_axis_order(const volatile ArmPose *pose,
                               uint8_t *first, uint8_t *second)
{
    uint8_t f = pose->first_axis;
    uint8_t s = pose->second_axis;

    const bool arm_moves = axis_moves(ARM_AXIS_ARM, pose);
    const bool forearm_moves = axis_moves(ARM_AXIS_FOREARM, pose);

    if (arm_moves && forearm_moves) {
        if (arm_first_axis_mode == (uint8_t)ARM_FIRST_AXIS_ARM) {
            f = ARM_AXIS_ARM;
            s = ARM_AXIS_FOREARM;
        } else if (arm_first_axis_mode == (uint8_t)ARM_FIRST_AXIS_FOREARM) {
            f = ARM_AXIS_FOREARM;
            s = ARM_AXIS_ARM;
        }
    }

    /* 填的轴必须「这条确实要动」，否则当没填 */
    if ((f != ARM_AXIS_ARM && f != ARM_AXIS_FOREARM) || !axis_moves(f, pose)) {
        f = ARM_AXIS_NONE;
    }
    if ((s != ARM_AXIS_ARM && s != ARM_AXIS_FOREARM) || !axis_moves(s, pose) || s == f) {
        s = ARM_AXIS_NONE;
    }
    /* 只写了后动轴：把它提到先动，避免这条命令什么都不做 */
    if (f == ARM_AXIS_NONE && s != ARM_AXIS_NONE) {
        f = s;
        s = ARM_AXIS_NONE;
    }

    *first = f;
    *second = s;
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

/*
 * 本次动作全部完成：回到空闲，并往串口回一个「任务完成」字节。
 * 例外：开机自动排的那次 0x01 不回（主机没发过这条命令）。
 */
static void finish_command(void)
{
    arm_system.sequence_step = ARM_SEQ_IDLE;
#if APP_DONE_REPORT_ENABLED
    if (!arm_system.skip_done_report) {
        AppPeripherals_SendCommandByte(APP_DONE_REPORT_BYTE);
    }
#endif
    arm_system.skip_done_report = false;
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
    /* 而且这一条不是主机发的，做完也不用回应答 */
    arm_system.skip_done_report = true;
}

void ArmSystem_OnCommandByte(uint8_t command)
{
    if (arm_system.state == ARM_SYSTEM_FAULT) {
        arm_system.ignored_bytes++;
        return;
    }

    /* ---- 命令 0x01 ~ 0x0N（N = ARM_POSE_COUNT），交给时序状态机 ----
     * 每条命令要动哪些轴、什么顺序、三个舵机去多少度，全在 arm_poses[] 表里。
     * 例如 0x04 那行把两个轴都填成 ARM_ANGLE_KEEP，就是"只动舵机"。 */
    if (command >= 0x01U && command <= (uint8_t)ARM_POSE_COUNT) {
        arm_system.pending_command = command;
        arm_system.command_pending = true;
        arm_system.accepted_commands++;
        /* 这是主机发来的命令，做完要回「任务完成」应答 */
        arm_system.skip_done_report = false;
        return;
    }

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
        /*
         * 有新命令、且两个轴都能接受新目标时才开始本次动作。
         * 动作进行中收到的新命令会一直排队，以最后收到的那条为准。
         */
        if (arm_system.command_pending &&
            Motor_CanSetRelativeTarget(ARM_AXIS_ARM) &&
            Motor_CanSetRelativeTarget(ARM_AXIS_FOREARM)) {
            const uint8_t command = arm_system.pending_command;
            const volatile ArmPose *pose = &arm_poses[command - 1U];
            uint8_t first = ARM_AXIS_NONE;
            uint8_t second = ARM_AXIS_NONE;
            /* 先动/后动完全按表里两列来（两个轴都动时才受全局覆盖开关影响） */
            resolve_axis_order(pose, &first, &second);

            arm_system.current_command = command;
            arm_system.target_pose = command;
            arm_system.command_pending = false;
            arm_system.first_axis = first;
            arm_system.second_axis = second;

            if (first == ARM_AXIS_NONE) {
                /* 这条不动大臂小臂（例如 0x04 只动舵机）：套完舵机等它转到位就算完成 */
                if (!arm_system.skip_pose_servos) {
                    apply_pose_servos(pose);
                }
                arm_system.skip_pose_servos = false;
                arm_system.sequence_step = ARM_SEQ_SETTLING;
                break;
            }

            if (!Motor_SetRelativeTarget(first, axis_offset(first, pose))) {
                ArmSystem_FaultStop(3U);
                break;
            }
            /* 这条命令自带的三个舵机角度，跟着动作一起下发。
             * 例外：开机自动排的那次 0x01 不动舵机，让上电姿态保持住。 */
            if (!arm_system.skip_pose_servos) {
                apply_pose_servos(pose);
            }
            arm_system.skip_pose_servos = false;
            arm_system.sequence_step = ARM_SEQ_FIRST_MOVING;
        }
        break;

    case ARM_SEQ_FIRST_MOVING:
        /* 第一轴到位后：有第二轴就下发，没有就去等舵机 */
        if (motor[arm_system.first_axis].position_reached) {
            if (arm_system.second_axis == ARM_AXIS_NONE) {
                arm_system.sequence_step = ARM_SEQ_SETTLING;
                break;
            }
            const volatile ArmPose *pose = &arm_poses[arm_system.current_command - 1U];
            if (Motor_SetRelativeTarget(arm_system.second_axis,
                                        axis_offset(arm_system.second_axis, pose))) {
                arm_system.sequence_step = ARM_SEQ_SECOND_MOVING;
            } else {
                ArmSystem_FaultStop(3U);
            }
        }
        break;

    case ARM_SEQ_SECOND_MOVING:
        /* 第二轴也到位 → 等舵机 */
        if (motor[arm_system.second_axis].position_reached) {
            arm_system.sequence_step = ARM_SEQ_SETTLING;
        }
        break;

    case ARM_SEQ_SETTLING:
        /* 舵机也转到位了 → 本次任务真正完成，回一个字节给主机。
         * （舵机功能关掉时没有"到位"可言，直接算完成） */
#if APP_SERVO_ENABLED
        if (Servo_AllSettled()) {
            finish_command();
        }
#else
        finish_command();
#endif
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
