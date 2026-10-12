#include <math.h>

#include "alg_pid.h"

static float pid_absf(float x)
{
    return (x < 0.0f) ? -x : x;
}

static void pid_constrain(float *value, float min_value, float max_value)
{
    if (*value > max_value)
    {
        *value = max_value;
    }
    else if (*value < min_value)
    {
        *value = min_value;
    }
}

void PID_Init(Class_PID *pid,
              float K_P, float K_I, float K_D,
              float K_F,
              float I_Out_Max, float Out_Max,
              float D_T, float Dead_Zone,
              float I_Variable_Speed_A, float I_Variable_Speed_B,
              float I_Separate_Threshold,
              Enum_PID_D_First D_First)
{
    if (pid == 0)
    {
        return;
    }

    pid->K_P = K_P;
    pid->K_I = K_I;
    pid->K_D = K_D;
    pid->K_F = K_F;
    pid->I_Out_Max = I_Out_Max;
    pid->Out_Max = Out_Max;
    pid->D_T = D_T;
    pid->Dead_Zone = Dead_Zone;
    pid->I_Variable_Speed_A = I_Variable_Speed_A;
    pid->I_Variable_Speed_B = I_Variable_Speed_B;
    pid->I_Separate_Threshold = I_Separate_Threshold;
    pid->D_First = D_First;

    pid->Pre_Now = 0.0f;
    pid->Pre_Target = 0.0f;
    pid->Pre_Out = 0.0f;
    pid->Pre_Error = 0.0f;
    pid->Out = 0.0f;
    pid->Target = 0.0f;
    pid->Now = 0.0f;
    pid->Integral_Error = 0.0f;
    pid->I_Aw_Out = 0.0f;
}

float PID_Get_Integral_Error(const Class_PID *pid)
{
    return (pid != 0) ? pid->Integral_Error : 0.0f;
}

float PID_Get_Out(const Class_PID *pid)
{
    return (pid != 0) ? pid->Out : 0.0f;
}

void PID_Set_K_P(Class_PID *pid, float K_P)
{
    if (pid != 0)
    {
        pid->K_P = K_P;
    }
}

void PID_Set_K_I(Class_PID *pid, float K_I)
{
    if (pid != 0)
    {
        pid->K_I = K_I;
    }
}

void PID_Set_K_D(Class_PID *pid, float K_D)
{
    if (pid != 0)
    {
        pid->K_D = K_D;
    }
}

void PID_Set_K_F(Class_PID *pid, float K_F)
{
    if (pid != 0)
    {
        pid->K_F = K_F;
    }
}

void PID_Set_I_Out_Max(Class_PID *pid, float I_Out_Max)
{
    if (pid != 0)
    {
        pid->I_Out_Max = I_Out_Max;
    }
}

void PID_Set_Out_Max(Class_PID *pid, float Out_Max)
{
    if (pid != 0)
    {
        pid->Out_Max = Out_Max;
    }
}

void PID_Set_I_Variable_Speed_A(Class_PID *pid, float I_Variable_Speed_A)
{
    if (pid != 0)
    {
        pid->I_Variable_Speed_A = I_Variable_Speed_A;
    }
}

void PID_Set_I_Variable_Speed_B(Class_PID *pid, float I_Variable_Speed_B)
{
    if (pid != 0)
    {
        pid->I_Variable_Speed_B = I_Variable_Speed_B;
    }
}

void PID_Set_I_Separate_Threshold(Class_PID *pid, float I_Separate_Threshold)
{
    if (pid != 0)
    {
        pid->I_Separate_Threshold = I_Separate_Threshold;
    }
}

void PID_Set_Target(Class_PID *pid, float Target)
{
    if (pid != 0)
    {
        pid->Target = Target;
    }
}

void PID_Set_Now(Class_PID *pid, float Now)
{
    if (pid != 0)
    {
        pid->Now = Now;
    }
}

void PID_Set_Integral_Error(Class_PID *pid, float Integral_Error)
{
    if (pid != 0)
    {
        pid->Integral_Error = Integral_Error;
    }
}

/* 积分项相对目标值的上限倍数（抗积分饱和，见 PID_TIM_Adjust_PeriodElapsedCallback
 * 内的说明）。取 1.5：积分项（以"持续 1 秒的等效速度误差"计）最多比目标值大 1.5 倍，
 * 加上 P 项后总输出的超调上限约 2.5 倍目标值；没有这道约束时，速度环积分能攒到
 * I_Out_Max/K_I = 22（等效电流 6000，而目标可能只有 1 rad/s），表现为"卡住的轮子
 * 在目标归零后仍旧被推着爬"。 */
#define PID_I_CEIL_RATIO   1.5f

/* 积分项输出的下限（电流量纲）。比例上限在目标很小时会很低（爬行段 0.4~1.5 rad/s
 * 对应 162~607 电流），若维持转速实际需要的电流高于它，积分贴顶 -> 稳态误差不归零。
 * 这里保证任何"确有运动指令"的目标下，积分至少能攒到 600 电流（≈3.7% 额度）。
 * ⚠ 600 是占位起点：上机后用 tr on 在恒速/爬行段读稳态 current，取其 1.5~2 倍
 * 回填，并在此注明实测日期与数值。 */
#define PID_I_CEIL_MIN     600.0f

void PID_TIM_Adjust_PeriodElapsedCallback(Class_PID *pid)
{
    float p_out;
    float i_out;
    float d_out;
    float f_out;
    float error;
    float abs_error;
    float speed_ratio;
    float raw_target;   /* 原始目标：死区内不改写 pid->Target，判零与积分钳位都用它 */

    if ((pid == 0) || (pid->D_T <= 0.0f))
    {
        return;
    }

    raw_target = pid->Target;
    error = raw_target - pid->Now;
    abs_error = pid_absf(error);

    if (abs_error < pid->Dead_Zone)
    {
        /* 死区内 P/D 视为无误差。⚠ 不能把 pid->Target 改写成 pid->Now：
         * 那会销毁原始目标，下方"目标判零"和积分钳位就拿不到真实目标；且积分
         * 恢复真实作用后，"误差进死区就清积分"会在死区边界形成
         * 清零 -> 下沉 -> 重建 的低频极限环（转速忽快忽慢，周期秒级）。 */
        error = 0.0f;
        abs_error = 0.0f;
    }

    /* ⚠ 只有"目标本身≈0"（停车/没有要求）才把积分**彻底清掉**。
     * 否则速度环积分会留着上一次卡死攒下的量（速度环 I_Out_Max 允许到 6000/16384
     * ≈ 37% 电流），在"该停车"的时候继续输出电流 -> 轮子被推着爬、yaw 持续漂。
     * 这是实测到的现象：故障后 tgt=0 而 cur 仍为 -6000。
     * 判据必须是目标而不是误差：跟踪中误差收敛进死区是正常到达，那时清积分
     * 反而制造振荡；停车场景另有钳位双保险（目标 0 时积分 cap=0）。 */
    if ((abs_error < 1e-6f) && (pid_absf(raw_target) < pid->Dead_Zone))
    {
        pid->Integral_Error = 0.0f;
    }

    p_out = pid->K_P * error;

    if ((pid->I_Variable_Speed_A == 0.0f) && (pid->I_Variable_Speed_B == 0.0f))
    {
        speed_ratio = 1.0f;
    }
    else
    {
        if (abs_error <= pid->I_Variable_Speed_A)
        {
            speed_ratio = 1.0f;
        }
        else if (abs_error < (pid->I_Variable_Speed_A + pid->I_Variable_Speed_B))
        {
            speed_ratio = 1.0f - (abs_error - pid->I_Variable_Speed_A) / pid->I_Variable_Speed_B;
        }
        else
        {
            speed_ratio = 0.0f;
        }
    }

    /* 积分钳位统一放在累加之后（见下方 integ_cap）：累加前钳位会漏掉本拍新攒的
     * 量，旧的"累加前 I_Out_Max/K_I 钳位"已并入那里（新旧钳位之间无任何其它
     * 读取点，删除是等价变换）。 */
    if (pid->I_Separate_Threshold == 0.0f)
    {
        pid->Integral_Error += speed_ratio * pid->D_T * error;
    }
    else
    {
        if (abs_error < pid->I_Separate_Threshold)
        {
            pid->Integral_Error += speed_ratio * pid->D_T * error;
        }
        else
        {
            pid->Integral_Error = 0.0f;
        }
    }

    /* 抗积分饱和：直接钳**状态量** Integral_Error（量纲 = "持续 1 秒的等效速度
     * 误差"，所以比例上限用速度量纲、负载下限从电流 ÷K_I 换算）。
     *
     * 为什么钳状态量而不是只钳输出：只钳输出时状态仍会涨到 I_Out_Max/K_I，
     * "余力"还在 —— 轮子脱困瞬间输出 = 小 P + 大 I，照样猛冲。
     *
     * cap 的三段含义（都是状态量纲）：
     *   1) 比例上限 1.5×|Target|：目标越小积分余力越小，防止小目标过冲后
     *      还要很久才能把积分放掉；
     *   2) 负载下限 PID_I_CEIL_MIN/K_I（电流 600 -> 状态 2.22）：爬行段等小
     *      目标的比例上限（162~607 电流）可能低于维持转速所需的真实电流，
     *      贴顶后稳态误差不归零，这里托底。只在确有运动指令
     *      （|raw_target| > Dead_Zone）时生效 —— 目标≈0（停车）不抬下限，
     *      钳位才能把积分压向 0（与上面的目标判零互为双保险）；
     *   3) 绝对上限 I_Out_Max/K_I：大目标时的硬顶（满速 20 rad/s 的比例上限
     *      30 状态 = 8100 电流，超过 I_Out_Max=6000，由它兜住）。
     *   ⚠ I_Out_Max=0 的老语义是"不限制积分"，这个门控必须保留，否则会被
     *   反转成"积分恒为 0"。 */
    if (pid->K_I > 0.0f)
    {
        float integ_cap = pid_absf(raw_target) * PID_I_CEIL_RATIO;

        if (pid_absf(raw_target) > pid->Dead_Zone)
        {
            float integ_floor = PID_I_CEIL_MIN / pid->K_I;

            if (integ_cap < integ_floor)
            {
                integ_cap = integ_floor;
            }
        }

        if ((pid->I_Out_Max != 0.0f) && (integ_cap > pid->I_Out_Max / pid->K_I))
        {
            integ_cap = pid->I_Out_Max / pid->K_I;
        }

        pid_constrain(&pid->Integral_Error, -integ_cap, integ_cap);
        i_out = pid->K_I * pid->Integral_Error;
    }
    else
    {
        i_out = 0.0f;
    }

    if (pid->D_First == PID_D_First_DISABLE)
    {
        d_out = pid->K_D * (error - pid->Pre_Error) / pid->D_T;
    }
    else
    {
        d_out = -pid->K_D * (pid->Now - pid->Pre_Now) / pid->D_T;
    }

    f_out = (pid->Target - pid->Pre_Target) * pid->K_F;

    pid->Out = p_out + i_out + d_out + f_out;

    /* 抗积分饱和（back-calculation）：把积分项夹到「还剩多少输出额度」之内。
     *
     * 为什么必须有：本函数原来的注释说「限幅 I_Out_Max 就是抗饱和」，那只限制了
     * 积分项自身的幅值，**不感知总输出是否已经被 Out_Max 限住**。在速度环里后果是：
     *   轮子被卡住 -> 误差一直存在 -> 积分一路涨到 I_Out_Max（这里 6000/16384 ≈ 37%
     *   的电流额度）-> 轮子一旦脱困，输出 = 小 P + 满额 I，远大于所需 ->
     *   猛冲过头，误差反向后还要 1 秒左右才能把积分放掉 -> 「一冲一冲」。
     * 现在：饱和时把 i_out 削到 Out_Max - p_out（保留 P 项额度），积分项再也攒不出
     * 超出当前需要的"余力"。注意这里只改 i_out，仍然遵守 I_Out_Max 的上限。 */
    if (pid->Out_Max > 0.0f)
    {
        float i_low  = -pid->I_Out_Max;
        float i_high =  pid->I_Out_Max;

        if (p_out > (pid->Out_Max - i_out)) { i_high = pid->Out_Max - p_out; }
        if (p_out < (-pid->Out_Max - i_out)) { i_low  = -pid->Out_Max - p_out; }
        if (i_low > i_high) { i_low = i_high; }

        if (i_out > i_high)
        {
            i_out = i_high;
            pid->Out = p_out + i_out + d_out + f_out;
        }
        else if (i_out < i_low)
        {
            i_out = i_low;
            pid->Out = p_out + i_out + d_out + f_out;
        }
        else
        {
            /* 未超额度：保持原样 */
        }

        pid->I_Aw_Out = i_out;   /* 供遥测/复现该问题用 */
    }

    if (pid->Out_Max != 0.0f)
    {
        pid_constrain(&pid->Out, -pid->Out_Max, pid->Out_Max);
    }

    pid->Pre_Now = pid->Now;
    pid->Pre_Target = pid->Target;
    pid->Pre_Out = pid->Out;
    pid->Pre_Error = error;
}
