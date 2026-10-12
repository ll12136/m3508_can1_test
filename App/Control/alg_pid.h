/**
 * @file    alg_pid.h
 * @brief   PID 算法（移植自 D:\RM\RC 工程）。
 *
 * 这是**纯算法**模块：不含任何硬件依赖，也不 include 任何 HAL 头文件。
 * 分层定位见 App/Docs/ARCHITECTURE.md —— Control 层只做计算，
 * 这样可以在 PC 上用 Python 对拍验证，不必每次烧板子试。
 *
 * 特性：
 *   - 微分先行（D_First）：避免目标值突变时的微分冲击
 *   - 积分分离（I_Separate_Threshold）：误差大时不要积分
 *   - 变速积分（I_Variable_Speed_A/B）：误差越大积分越慢
 *   - 抗积分饱和（I_Out_Max / Out_Max）
 */

#ifndef ALG_PID_H
#define ALG_PID_H

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    PID_D_First_DISABLE = 0,
    PID_D_First_ENABLE,
} Enum_PID_D_First;

typedef struct
{
    float D_T;
    float Dead_Zone;
    Enum_PID_D_First D_First;

    float Pre_Now;
    float Pre_Target;
    float Pre_Out;
    float Pre_Error;

    float Out;

    float K_P;
    float K_I;
    float K_D;
    float K_F;

    float I_Out_Max;
    float Out_Max;

    float I_Variable_Speed_A;
    float I_Variable_Speed_B;
    float I_Separate_Threshold;

    float Target;
    float Now;

    float Integral_Error;
    float I_Aw_Out;   /* 抗积分饱和后**实际生效**的积分项输出（诊断/遥测用） */
} Class_PID;

void PID_Init(Class_PID *pid,
              float K_P, float K_I, float K_D,
              float K_F,
              float I_Out_Max, float Out_Max,
              float D_T, float Dead_Zone,
              float I_Variable_Speed_A, float I_Variable_Speed_B,
              float I_Separate_Threshold,
              Enum_PID_D_First D_First);

float PID_Get_Integral_Error(const Class_PID *pid);
float PID_Get_Out(const Class_PID *pid);

void PID_Set_K_P(Class_PID *pid, float K_P);
void PID_Set_K_I(Class_PID *pid, float K_I);
void PID_Set_K_D(Class_PID *pid, float K_D);
void PID_Set_K_F(Class_PID *pid, float K_F);
void PID_Set_I_Out_Max(Class_PID *pid, float I_Out_Max);
void PID_Set_Out_Max(Class_PID *pid, float Out_Max);
void PID_Set_I_Variable_Speed_A(Class_PID *pid, float I_Variable_Speed_A);
void PID_Set_I_Variable_Speed_B(Class_PID *pid, float I_Variable_Speed_B);
void PID_Set_I_Separate_Threshold(Class_PID *pid, float I_Separate_Threshold);
void PID_Set_Target(Class_PID *pid, float Target);
void PID_Set_Now(Class_PID *pid, float Now);
void PID_Set_Integral_Error(Class_PID *pid, float Integral_Error);

void PID_TIM_Adjust_PeriodElapsedCallback(Class_PID *pid);

#ifdef __cplusplus
}
#endif

#endif
