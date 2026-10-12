/**
 * @file    app_params_apply.h
 * @brief   把 g_params 里保存的参数一次性灌进各模块运行时状态。
 *
 * 幂等：可重复调用。只调各模块的 setter，不直接碰 Struct_Dvc_M3508 内部。
 */

#ifndef APPLY_PARAMS_H
#define APPLY_PARAMS_H

#ifdef __cplusplus
extern "C" {
#endif

/** 应用 g_params 全量参数到各模块。在各模块 Init 之后、任务启动之前调用。 */
void App_Params_Apply(void);

/** 只做舵机预装载（g_params.servo_boot_deg）。
 *  ⚠️ 必须在 Bsp_Servo_Init() **之前**调用 —— 否则 PWM 会先启到中位，
 *  舵机先摆一下再被拉到目标位。 */
void App_Params_ApplyServoPreload(void);

#ifdef __cplusplus
}
#endif

#endif /* APPLY_PARAMS_H */
