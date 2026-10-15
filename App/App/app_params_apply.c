/**
 * @file    app_params_apply.c
 * @brief   把 g_params 全量参数灌进各模块运行时状态。
 *
 * 幂等：可重复调用。只调各模块的 setter，不直接碰 Struct_Dvc_M3508 内部。
 */

#include "app_params_apply.h"

#include "app_params.h"
#include "app_motor.h"
#include "app_wrist.h"
#include "app_grip.h"
#include "app_kin.h"
#include "bsp_servo.h"

#define APPLY_RAD_TO_DEG (180.0f / 3.14159265f)

void App_Params_Apply(void)
{
    /* ===== 1. 关节电机（每关节循环 2 次）===== */
    for (uint8_t i = 0U; i < APP_JOINT_COUNT; i++)
    {
        App_Motor_SetDir((Enum_App_Joint)i, g_params.dir_sign[i]);
        App_Motor_SetLimit((Enum_App_Joint)i,
                           g_params.ang_min_rad[i], g_params.ang_max_rad[i]);
        App_Motor_SetDeadband((Enum_App_Joint)i, g_params.pos_deadband_rad[i]);
        App_Motor_SetPosBias((Enum_App_Joint)i, g_params.pos_bias_rad[i]);
        App_Motor_SetHold((Enum_App_Joint)i, g_params.hold_current[i]);
        App_Motor_SetBreakaway((Enum_App_Joint)i,
                               g_params.breakaway_up[i], g_params.breakaway_down[i]);
        App_Motor_SetBrake((Enum_App_Joint)i,
                           g_params.brake_zone_rad[i], g_params.brake_omega[i]);
        App_Motor_SetBrakeParam((Enum_App_Joint)i,
                                g_params.brake_current[i], g_params.brake_gain[i]);
        App_Motor_SetAdaptive((Enum_App_Joint)i, g_params.adapt_on[i]);
        App_Motor_SetAdaptParam((Enum_App_Joint)i,
                                g_params.adapt_start[i], g_params.adapt_max[i],
                                g_params.adapt_step[i]);
        App_Motor_SetAdaptStall((Enum_App_Joint)i, g_params.adapt_stall_ms[i]);
        App_Motor_SetSlackParam((Enum_App_Joint)i,
                                g_params.slack_omega[i], g_params.slack_decay[i]);

        /* ===== 2. PID 环参数 ===== */

        App_Motor_SetAnglePid((Enum_App_Joint)i,
                              g_params.pid_kp[i], g_params.pid_ki[i],
                              g_params.pid_kd[i], g_params.pid_kf[i],
                              g_params.pid_i_out_max[i], g_params.pid_out_max[i],
                              g_params.pid_d_first[i]);
        App_Motor_SetOmegaPid((Enum_App_Joint)i,
                              g_params.pid_omega_kp[i], g_params.pid_omega_ki[i],
                              g_params.pid_omega_kd[i], g_params.pid_omega_kf[i],
                              g_params.pid_omega_i_out_max[i],
                              g_params.pid_omega_out_max[i],
                              g_params.pid_omega_d_first[i]);
    }

    /* TODO: g_params.can_id / ext_ratio 无对应 setter，暂不应用 */

    /* ===== 3. 腕关节联动 ===== */
    App_Wrist_SetCoef(g_params.wrist_k1, g_params.wrist_k2, g_params.wrist_bias_deg);
    App_Wrist_SetGain(g_params.wrist_gain);
    App_Wrist_Enable(g_params.wrist_auto_enable);


    /* ===== 4. 夹爪 ===== */
    (void)App_Grip_SetPos(0U, g_params.grip_front_rest_deg, g_params.grip_front_close_deg);
    (void)App_Grip_SetPos(1U, g_params.grip_rear_rest_deg,  g_params.grip_rear_close_deg);
    (void)App_Grip_SetLoose(0U, g_params.grip_front_loose_deg);
    (void)App_Grip_SetLoose(1U, g_params.grip_rear_loose_deg);

    /* ===== 5. 运动学 ===== */
    (void)App_Kin_Set(g_params.kin_l1, g_params.kin_l2, g_params.kin_l3,
                      g_params.kin_t1_offset * APPLY_RAD_TO_DEG,
                      g_params.kin_phi_offset * APPLY_RAD_TO_DEG);
    App_Kin_SetSigns(g_params.kin_t1_sign, g_params.kin_t2_sign);

    /* ===== 6. 舵机 ===== */
    /* ⚠️ 上电预装载不在这里 —— 它在 Bsp_Servo_Init() **之前**由
     *    App_Params_ApplyServoPreload() 完成（见 app_system.c）。
     *    这里只灌量程/中位等运行时参数。 */
    for (uint8_t ch = 0U; ch < BSP_SERVO_COUNT; ch++)
    {
        (void)Bsp_Servo_SetRange((Enum_Bsp_Servo)ch,
                                 g_params.servo_min_us, g_params.servo_max_us,
                                 g_params.servo_range_deg);
        (void)Bsp_Servo_SetCenter((Enum_Bsp_Servo)ch, g_params.servo_center_us[ch]);
    }
}

void App_Params_ApplyServoPreload(void)
{
    /* 只把上电目标角装进软件记录值；真正写 compare 寄存器在
     * Bsp_Servo_Init() 里做（那之后 PWM 才启动）。 */
    Bsp_Servo_InitPreloadDeg(g_params.servo_boot_deg);
}
