#include "app_config.h"
#include "motor_control.h"   /* MOTOR_INDEX_ARM / MOTOR_INDEX_FOREARM */

//上电时舵机的角度
volatile int16_t servo_boot_deg_1 = 150;   /* 上电时第 1 个舵机（PE9）的角度 */
volatile int16_t servo_boot_deg_2 = 0;     /* 上电时第 2 个舵机（PE11）的角度 */
volatile int16_t servo_boot_deg_3 = 0;     /* 上电时第 3 个舵机（PE13）的角度 */

/* ==========================================================================
 *   大臂°/小臂° ：目标角度，「度」，正数 = 标定的正方向，基准是**各自的上电位置**
 *                 填 ARM_ANGLE_KEEP = 这条命令不动这个轴
 *   先动/后动   ：这两个轴的动作顺序（先动一个，到位后再动另一个）
 *                 填 ARM_AXIS_NONE = 没有这个轴（只动一个轴，或者只动舵机）
 *   舵机 1/2/3  ：三个舵机各自的目标角度，「度」
 * 【当前值】
 *   0x01 待机   ：大臂 0°、小臂 0°，大臂先动、小臂后动，舵机 30/10/30
 *   0x02 竖直   ：大臂 80°、小臂 90°，小臂先动、大臂后动，舵机 60/90/90
 *   0x03 夹取   ：大臂 120°、小臂 120°，大臂先动、小臂后动，舵机 90/90/90
 *   0x04        ：不动大臂小臂，只把三个舵机转到 90/90/90
 *   0x05        ：不动大臂小臂，只把三个舵机转到 90/90/90   ← ⚠ 角度待填
 * ========================================================================== */
volatile ArmPose arm_poses[ARM_POSE_COUNT] = {
    /* 大臂°          小臂°          先动轴               后动轴                 舵机 1/2/3°        命令 */
 { 0,            0,      MOTOR_INDEX_ARM,     MOTOR_INDEX_FOREARM, { 150,0,0 } },  /* 0x01 待机 */
 { 90,           120,      MOTOR_INDEX_FOREARM, MOTOR_INDEX_ARM,     {150,0, 0} },  /* 0x02 竖直 */
 { 120,          90,      MOTOR_INDEX_ARM,     MOTOR_INDEX_FOREARM, { 150, 0, 0 } },  /* 0x03 夹取 */
 { ARM_ANGLE_KEEP, ARM_ANGLE_KEEP, ARM_AXIS_NONE,  ARM_AXIS_NONE,       { 90,  90,  90 } },  /* 0x04 只动舵机 */
 { ARM_ANGLE_KEEP, ARM_ANGLE_KEEP, ARM_AXIS_NONE,  ARM_AXIS_NONE,       { 90,  90,  90 } },  /* 0x05 只动舵机（角度待填） */
};

/*
 * 先动轴全局覆盖开关：0=AUTO（按上面表里的先动/后动走，正常用这个）
 *                     1=强制所有动作都大臂先动
 *                     2=强制所有动作都小臂先动
 * 只在「这条命令两个轴都要动」时才起作用。
 */
volatile uint8_t arm_first_axis_mode = ARM_FIRST_AXIS_AUTO;

/* ==========================================================================
 * 【三】舵机接线与行程标定：每个舵机一项
 * --------------------------------------------------------------------------
 * 【已确认】本机三个舵机接在 C 板 PWM 排针最前面三路：
 *   TIM1_CH1 = PE9（第 1 个）  TIM1_CH2 = PE11（第 2 个）  TIM1_CH3 = PE13（第 3 个）
 * 剩下 TIM1_CH4(PE14) / TIM8_CH1(PC6) / TIM8_CH2(PI6) / TIM8_CH3(PI7) 没人用，
 * 但照样输出中位脉宽，不会乱动。
 *
 * 每项 = { 通道, 下限角度, 上限角度, 下限脉宽us, 上限脉宽us }
 * 换接线只改 channel 这一列（SERVO_CH_TIM1_CH1 … SERVO_CH_TIM8_CH3）。
 * 舵机是 270° 的话把 max_deg 改成 270；360° 连续旋转的不能控角度，只能控速。
 * ========================================================================== */
volatile ServoConfig servo_config[APP_SERVO_COUNT] = {
    { SERVO_CH_TIM1_CH1, 0, 180, 500, 2500 },   /* 舵机 1：PE9  */
    { SERVO_CH_TIM1_CH2, 0, 180, 500, 2500 },   /* 舵机 2：PE11 */
    { SERVO_CH_TIM1_CH3, 0, 180, 500, 2500 },   /* 舵机 3：PE13 */
};

/* ==========================================================================
 * 【四】舵机运行状态（只读观察用，代码里会自动更新，不用手改）
 *   servo_target_deg[] 当前指令角度；servo_output_deg[] 平滑后的实际输出角度
 * ========================================================================== */
volatile int16_t servo_target_deg[APP_SERVO_COUNT] = { 90, 90, 90 };
volatile int16_t servo_output_deg[APP_SERVO_COUNT] = { 90, 90, 90 };

/* ==========================================================================
 * 单电机调试模式的参数（只有在 app_config.h 里把 MOTOR_MODE 选成对应模式时才有）
 * ========================================================================== */
#if MOTOR_MODE == MOTOR_MODE_SPIN
/* 持续旋转的目标转子转速(rpm)：正数 = 正方向，负数 = 反方向，0 = 停。
 * M3508 减速比约 19.2:1，输出轴转速 ≈ 该值 / 19.2。 */
volatile int16_t motor_spin_rpm = MOTOR_DIRECTION_SIGN * 3000;
#elif MOTOR_MODE == MOTOR_MODE_STEP
/* 从当前位置朝「正方向」转过的输出轴角度（度）。正数 = 正方向。 */
volatile int32_t motor_step_degrees = 90;
#elif MOTOR_MODE == MOTOR_MODE_POS
/* 目标单圈编码器值（0~8191）与沿递增方向第几次到达该值（1~65535）。 */
volatile uint16_t motor_target_encoder = 8100U;
volatile uint16_t motor_turn_count = 10U;
#endif
