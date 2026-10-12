/**
 * @file    app_motor.c
 * @brief   应用层：机械臂关节电机。
 */

#include "app_motor.h"

#include "bsp_can.h"
#include "bsp_serial.h"
#include "app_console.h"   /* App_Console_FmtF：不用 %f 的定点打印 */
#include "dvc_m3508.h"
#include <math.h>   /* fabsf */

/* 两个关节对应的电机对象索引（0 -> ID 1 -> 肩，1 -> ID 2 -> 肘） */
static Struct_Dvc_M3508 *s_joint[APP_JOINT_COUNT];

/* 使能开关。默认关闭 —— 上电不输出电流。 */
static uint8_t s_enabled = 0U;

/* ==================================================================
 * 开环点动（motor test）
 * ------------------------------------------------------------------
 * 为什么在应用层管这个超时，而不是让电机保持电流：
 *   开环给固定电流是**危险操作** —— 电机堵转时没有反馈会让它一直发热，
 *   操作者也可能"给了电流就忘了停"。
 *   所以这里做**自动超时**：到点自动清零，且只对点动那一拍生效，
 *   每拍都重新设定 Out，不给"残留电流"任何机会。
 * ================================================================== */
static uint8_t  s_jog_joint   = 0xFFU;   /* 正在点动的关节；0xFF = 没有 */
static float    s_jog_current = 0.0f;    /* 点动电流值（C620 标度 ±16384） */
static uint32_t s_jog_left_ms = 0U;      /* 还剩多少毫秒自动停 */

/* 默认点动时长。
 * 取 5 秒而不是 3 秒 —— 大臂有自重，小电流下可能还没转到位就超时了。 */
#define APP_JOG_DEFAULT_MS 5000U

void App_Motor_Init(void)
{
    /* 先建电机对象（内含 PID 的初始化） */
    Dvc_M3508_Init();

    for (uint8_t i = 0U; i < APP_JOINT_COUNT; i++)
    {
        s_joint[i] = Dvc_M3508_Get(i);
    }

    /* 再启动 CAN 并把接收分发注册进去。
     * ⚠️ 顺序不能反：Bsp_Can_Init 会立刻使能 RX 中断，
     *    若此时电机对象还没建好，中断里的分发会拿到空表。 */
    Bsp_Can_Init(Dvc_M3508_CanRxDispatch);

    s_enabled = 0U;
    s_jog_joint = 0xFFU;
    s_jog_left_ms = 0U;
}

void App_Motor_Task1kHz(void)
{
    if (!s_enabled)
    {
        /* 失能状态下也要保持发帧（全 0 电流）：
         * C620 约 100ms 收不到指令就停机保护，停发会让它自己进保护态。
         * 保持发帧 = 电机随时处于"待命但不出力"的状态。 */
        Dvc_M3508_ForceStopAll();
        s_jog_joint = 0xFFU;
    }
    else
    {
        /* 开环点动：**每拍重新设定**，到点自动清零。
         *
         * 为什么每拍都设：Dvc_M3508_ControlLoop() 在开环模式下不覆盖 Out，
         * Out 会一直保持上次的值 —— 那样超时清不掉，也不会自动归零。
         * 所以这里每拍显式写一次。 */
        if (s_jog_joint != 0xFFU)
        {
            if (s_jog_left_ms > 0U)
            {
                s_jog_left_ms--;
            }
            else
            {
                /* 超时：停 */
                s_jog_joint = 0xFFU;
                s_jog_current = 0.0f;
            }
        }

        for (uint8_t i = 0U; i < APP_JOINT_COUNT; i++)
        {
            if ((s_jog_joint == i) && (s_joint[i] != NULL))
            {
                Dvc_M3508_SetOut(s_joint[i], s_jog_current);
            }
            else if (s_joint[i] != NULL)
            {
                Dvc_M3508_SetOut(s_joint[i], 0.0f);
            }
        }
    }

    /* 控制环内部会做：反馈解算 -> 在线判定 -> PID -> 写帧 -> 发帧 */
    Dvc_M3508_ControlLoop();
}

void App_Motor_Enable(uint8_t on)
{
    s_enabled = (on != 0U) ? 1U : 0U;

    if (!s_enabled)
    {
        s_jog_joint = 0xFFU;
        s_jog_left_ms = 0U;
        Dvc_M3508_ForceStopAll();
    }
}

void App_Motor_JogStart(Enum_App_Joint joint, float current, uint32_t ms)
{
    if ((uint32_t)joint >= (uint32_t)APP_JOINT_COUNT)
    {
        return;
    }

    s_jog_joint   = (uint8_t)joint;
    s_jog_current = current;
    s_jog_left_ms = (ms == 0U) ? APP_JOG_DEFAULT_MS : ms;
}

void App_Motor_SetDir(Enum_App_Joint joint, int8_t sign)
{
    if (((uint32_t)joint < (uint32_t)APP_JOINT_COUNT) && (s_joint[joint] != NULL))
    {
        Dvc_M3508_SetDirSign(s_joint[joint], sign);
    }
}

int8_t App_Motor_GetDir(Enum_App_Joint joint)
{
    if (((uint32_t)joint < (uint32_t)APP_JOINT_COUNT) && (s_joint[joint] != NULL))
    {
        return s_joint[joint]->Dir_Sign;
    }
    return 1;
}

uint8_t App_Motor_SetLimit(Enum_App_Joint joint, float min_rad, float max_rad)
{
    if (((uint32_t)joint >= (uint32_t)APP_JOINT_COUNT) || (s_joint[joint] == NULL))
    {
        return 1U;
    }
    return Dvc_M3508_SetLimit(s_joint[joint], min_rad, max_rad);
}

void App_Motor_GetLimit(Enum_App_Joint joint, float *min_rad, float *max_rad)
{
    if (((uint32_t)joint >= (uint32_t)APP_JOINT_COUNT) || (s_joint[joint] == NULL))
    {
        return;
    }
    if (min_rad != NULL) { *min_rad = s_joint[joint]->Limit_Min; }
    if (max_rad != NULL) { *max_rad = s_joint[joint]->Limit_Max; }
}

void App_Motor_PosStart(Enum_App_Joint joint, float target_rad)
{
    if (((uint32_t)joint >= (uint32_t)APP_JOINT_COUNT) || (s_joint[joint] == NULL))
    {
        return;
    }

    /* 目标必须在软限位内，否则一启动就被限位切断（看起来像"没反应"） */
    if ((target_rad < s_joint[joint]->Limit_Min) ||
        (target_rad > s_joint[joint]->Limit_Max))
    {
        return;
    }

    /* 位置模式必须使能，否则控制环走失能分支 */
    if (!s_enabled)
    {
        App_Motor_Enable(1U);
    }

    /* 取消正在进行的点动，避免两者抢 Out */
    App_Motor_JogStop();

    Dvc_M3508_PosStart(s_joint[joint], target_rad, s_joint[joint]->Pos_Deadband);
}

void App_Motor_SetDeadband(Enum_App_Joint joint, float db_rad)
{
    if (((uint32_t)joint < (uint32_t)APP_JOINT_COUNT) && (s_joint[joint] != NULL))
    {
        Dvc_M3508_SetDeadband(s_joint[joint], db_rad);
    }
}

void App_Motor_SetHold(Enum_App_Joint joint, float current)
{
    if (((uint32_t)joint < (uint32_t)APP_JOINT_COUNT) && (s_joint[joint] != NULL))
    {
        Dvc_M3508_SetHold(s_joint[joint], current);
    }
}

void App_Motor_SetPosBias(Enum_App_Joint joint, float bias_rad)
{
    if (((uint32_t)joint < (uint32_t)APP_JOINT_COUNT) && (s_joint[joint] != NULL))
    {
        Dvc_M3508_SetPosBias(s_joint[joint], bias_rad);
    }
}

float App_Motor_GetPosBias(Enum_App_Joint joint)
{
    if (((uint32_t)joint < (uint32_t)APP_JOINT_COUNT) && (s_joint[joint] != NULL))
    {
        return s_joint[joint]->Pos_Bias;
    }
    return 0.0f;
}

void App_Motor_PosStop(Enum_App_Joint joint)
{
    if (((uint32_t)joint < (uint32_t)APP_JOINT_COUNT) && (s_joint[joint] != NULL))
    {
        Dvc_M3508_PosStop(s_joint[joint]);
    }
}

void App_Motor_SetBreakaway(Enum_App_Joint joint, float up, float down)
{
    if (((uint32_t)joint < (uint32_t)APP_JOINT_COUNT) && (s_joint[joint] != NULL))
    {
        Dvc_M3508_SetBreakaway(s_joint[joint], up, down);
    }
}

void App_Motor_SetBrake(Enum_App_Joint joint, float zone_rad, float omega_brake)
{
    if (((uint32_t)joint < (uint32_t)APP_JOINT_COUNT) && (s_joint[joint] != NULL))
    {
        Dvc_M3508_SetBrake(s_joint[joint], zone_rad, omega_brake);
    }
}

void App_Motor_SetBrakeParam(Enum_App_Joint joint, float current, float gain)
{
    if (((uint32_t)joint < (uint32_t)APP_JOINT_COUNT) && (s_joint[joint] != NULL))
    {
        Dvc_M3508_SetBrakeParam(s_joint[joint], current, gain);
    }
}

void App_Motor_SetAdaptive(Enum_App_Joint joint, uint8_t on)
{
    if (((uint32_t)joint < (uint32_t)APP_JOINT_COUNT) && (s_joint[joint] != NULL))
    {
        Dvc_M3508_SetAdaptive(s_joint[joint], on);
    }
}

void App_Motor_SetAdaptParam(Enum_App_Joint joint, float start, float max, float step)
{
    if (((uint32_t)joint < (uint32_t)APP_JOINT_COUNT) && (s_joint[joint] != NULL))
    {
        Dvc_M3508_SetAdaptParam(s_joint[joint], start, max, step);
    }
}

void App_Motor_ResetAdaptTable(Enum_App_Joint joint)
{
    if (((uint32_t)joint < (uint32_t)APP_JOINT_COUNT) && (s_joint[joint] != NULL))
    {
        Dvc_M3508_ResetAdaptTable(s_joint[joint]);
    }
}

void App_Motor_ResetBucket(Enum_App_Joint joint, uint8_t bucket)
{
    if (((uint32_t)joint < (uint32_t)APP_JOINT_COUNT) && (s_joint[joint] != NULL))
    {
        Dvc_M3508_ResetBucket(s_joint[joint], bucket);
    }
}

void App_Motor_SetAdaptStall(Enum_App_Joint joint, float stall_ms)
{
    if (((uint32_t)joint < (uint32_t)APP_JOINT_COUNT) && (s_joint[joint] != NULL))
    {
        Dvc_M3508_SetAdaptStall(s_joint[joint], stall_ms);
    }
}

void App_Motor_SetSlackParam(Enum_App_Joint joint, float omega, float decay)
{
    if (((uint32_t)joint < (uint32_t)APP_JOINT_COUNT) && (s_joint[joint] != NULL))
    {
        Dvc_M3508_SetSlackParam(s_joint[joint], omega, decay);
    }
}

void App_Motor_SetAnglePid(Enum_App_Joint joint,
                           float kp, float ki, float kd, float kf,
                           float i_out_max, float out_max,
                           uint8_t d_first)
{
    if (((uint32_t)joint < (uint32_t)APP_JOINT_COUNT) && (s_joint[joint] != NULL))
    {
        Dvc_M3508_SetAnglePid(s_joint[joint], kp, ki, kd, kf,
                              i_out_max, out_max, d_first);
    }
}

void App_Motor_SetOmegaPid(Enum_App_Joint joint,
                           float kp, float ki, float kd, float kf,
                           float i_out_max, float out_max,
                           uint8_t d_first)
{
    if (((uint32_t)joint < (uint32_t)APP_JOINT_COUNT) && (s_joint[joint] != NULL))
    {
        Dvc_M3508_SetOmegaPid(s_joint[joint], kp, ki, kd, kf,
                              i_out_max, out_max, d_first);
    }
}

void App_Motor_ExportTable(Enum_App_Joint joint)
{
    if (((uint32_t)joint >= (uint32_t)APP_JOINT_COUNT) || (s_joint[joint] == NULL))
    {
        return;
    }

    Struct_Dvc_M3508 *m = s_joint[joint];
    const char *name = (joint == APP_JOINT_SHOULDER) ? "SHOULDER" : "ELBOW";

    Bsp_Serial_Printf("\r\n/* ===== %s 补偿表 ===== */\r\n", name);

    for (uint8_t d = 0U; d < 2U; d++)
    {
        Bsp_Serial_Printf("#define DVC_M3508_TBL_%s_%s {", name, (d == 0U) ? "UP  " : "DOWN");
        for (uint8_t b = 0U; b < DVC_M3508_ADAPT_BUCKETS; b++)
        {
            float v = (d == 0U) ? m->Break_Tbl_Up[b] : m->Break_Tbl_Down[b];
            if ((b % 5U) == 0U)
            {
                Bsp_Serial_Printf("\r\n    ");
            }
            Bsp_Serial_Printf("%5d%s", (int)v,
                              (b == (DVC_M3508_ADAPT_BUCKETS - 1U)) ? "" : ",");
        }
        Bsp_Serial_Printf(" }\r\n");
    }
}

void App_Motor_DumpAdaptTable(Enum_App_Joint joint)
{
    if (((uint32_t)joint >= (uint32_t)APP_JOINT_COUNT) || (s_joint[joint] == NULL))
    {
        return;
    }
    Bsp_Serial_Printf("--- %s 补偿表 (按角度分格) ---\r\n",
                      (joint == APP_JOINT_SHOULDER) ? "shoulder" : "elbow");
    Dvc_M3508_DumpAdaptTable(s_joint[joint]);
}

void App_Motor_ClearAdaptTable(Enum_App_Joint joint)
{
    if (((uint32_t)joint < (uint32_t)APP_JOINT_COUNT) && (s_joint[joint] != NULL))
    {
        Dvc_M3508_ClearAdaptTable(s_joint[joint]);
    }
}

void App_Motor_PrintPos(void)
{
    char tgt_s[16], err_s[16], ff_s[16];

    Bsp_Serial_Printf("--- 定点控制 ---\r\n");

    for (uint8_t i = 0U; i < APP_JOINT_COUNT; i++)
    {
        Struct_Dvc_M3508 *m = s_joint[i];
        if (m == NULL) { continue; }

        char ff2_s[16];
        char tgt_user_s[16];
        char bias_s[16];

        /* 用户目标 = 有效目标 + 偏置。分开显示，方便验证补偿效果。 */
        float tgt_user = m->Target_Pos + m->Pos_Bias;

        /* 误差按【用户目标】算 —— 这才是操作者关心的量。
         * ⚠️ 曾经按"有效目标"算，导致偏置补偿明明生效了、
         *    却显示一个 -0.043 的假误差，非常误导。 */
        float err = tgt_user - m->Now_Angle;

        App_Console_FmtF(tgt_user_s, (int)sizeof(tgt_user_s), tgt_user, 3U);
        App_Console_FmtF(bias_s,     (int)sizeof(bias_s),     m->Pos_Bias, 4U);
        App_Console_FmtF(tgt_s,  (int)sizeof(tgt_s),  m->Target_Pos, 3U);
        App_Console_FmtF(err_s,  (int)sizeof(err_s),  err, 3U);
        App_Console_FmtF(ff_s,   (int)sizeof(ff_s),   m->Break_Up,   0U);
        App_Console_FmtF(ff2_s,  (int)sizeof(ff2_s),  m->Break_Down, 0U);

        char ad_s[16];
        char bkc_s[16];
        char bkg_s[16];
        char omg2_s[16];
        char now_s[16];
        App_Console_FmtF(ad_s,   (int)sizeof(ad_s),   m->Break_Adapt,   0U);
        App_Console_FmtF(bkc_s,  (int)sizeof(bkc_s),  m->Brake_Current, 0U);
        App_Console_FmtF(bkg_s,  (int)sizeof(bkg_s),  m->Brake_Gain,    0U);
        App_Console_FmtF(omg2_s, (int)sizeof(omg2_s), m->Now_Omega,     3U);
        App_Console_FmtF(now_s,  (int)sizeof(now_s),  m->Now_Angle,     3U);

        Bsp_Serial_Printf("%-8s %s  目标=%8s (有效%8s bias=%s)  omega=%s\r\n",
                          (i == APP_JOINT_SHOULDER) ? "shoulder" : "elbow",
                          (m->Pos_Enabled == 0U) ? "OFF" :
                          (m->Pos_Frozen ? "到位[冻结]" :
                           (m->Pos_Arrived ? "到位" : "运动")),
                          tgt_user_s, tgt_s, bias_s, omg2_s);
        Bsp_Serial_Printf("         当前=%8s  误差=%8s\r\n", now_s, err_s);

        Bsp_Serial_Printf("         ff=%s/%s  adapt=%s%s  brake=%s+%s*|w|\r\n",
                          ff_s, ff2_s,
                          ad_s,
                          (m->Adaptive_Enabled != 0U) ? " (自适应)" : "",
                          bkc_s, bkg_s);
    }
}

void App_Motor_JogStop(void)
{
    s_jog_joint   = 0xFFU;
    s_jog_current = 0.0f;
    s_jog_left_ms = 0U;
    Dvc_M3508_ForceStopAll();
}

uint32_t App_Motor_JogLeftMs(void)
{
    return (s_jog_joint == 0xFFU) ? 0U : s_jog_left_ms;
}

uint8_t App_Motor_IsPosArrived(void)
{
    for (uint8_t i = 0U; i < APP_JOINT_COUNT; i++)
    {
        Struct_Dvc_M3508 *m = s_joint[i];
        if (m == NULL)
        {
            return 0U;
        }

        /* ⚠️ 判据**不能**依赖 Pos_Frozen / Pos_Arrived。
         *
         * 踩过的坑：原来写成 `Pos_Arrived && Pos_Frozen`，结果轨迹运动时
         * 每一步都会调 App_Motor_PosStart()，而 PosStart 里会清
         * Pos_Frozen —— 于是"到位"永远判定不了，等满 5 秒超时误报。
         * （实测现象：误差只有 0.018 rad 却报"未能到位"）
         *
         * 改成直接看**物理量**：
         *   1) 误差小于门限（默认死区 x 4）
         *   2) 角速度足够小（基本静止）
         * 这两个量不受内部控制状态翻转的影响。 */
        float e = fabsf((m->Target_Pos + m->Pos_Bias) - m->Now_Angle);
        float band = m->Pos_Deadband * 4.0f;
        if (band < 0.02f) { band = 0.02f; }   /* 下限，防死区设得过小 */

        if (e > band)
        {
            return 0U;
        }

        float w = fabsf(m->Now_Omega);
        if (w > 0.15f)   /* rad/s：还在明显运动就不算到位 */
        {
            return 0U;
        }
    }
    return 1U;
}

float App_Motor_GetPosError(Enum_App_Joint joint)
{
    if (((uint32_t)joint >= (uint32_t)APP_JOINT_COUNT) || (s_joint[joint] == NULL))
    {
        return 0.0f;
    }
    /* 按**用户目标**算误差（有效目标 + bias），和 `pos` 显示一致 */
    Struct_Dvc_M3508 *m = s_joint[joint];
    return (m->Target_Pos + m->Pos_Bias) - m->Now_Angle;
}

uint8_t App_Motor_IsEnabled(void)
{
    return s_enabled;
}

void App_Motor_SetZero(void)
{
    Dvc_M3508_SetZeroAll();
}

void App_Motor_PrintRatio(void)
{
    Bsp_Serial_Printf("--- 减速比标定 ---\r\n");
    Bsp_Serial_Printf("步骤: motor off -> zero -> 转一圈回到原位 -> 再跑本命令\r\n");
    Bsp_Serial_Printf("     总减速比 = 两次「转子圈数」之差\r\n\r\n");

    for (uint8_t i = 0U; i < APP_JOINT_COUNT; i++)
    {
        Struct_Dvc_M3508 *m = s_joint[i];
        if (m == NULL)
        {
            continue;
        }

        const char *name = (i == APP_JOINT_SHOULDER) ? "shoulder" : "elbow";

        /* 转子圈数 = rel / 8192，用定点打印避免 %f */
        float rotor_turns = (float)m->Relative_Encoder
                          / (float)DVC_M3508_ENCODER_PER_ROUND;
        float ang_deg = m->Now_Angle * 180.0f / 3.14159265f;

        char turns_s[16];
        char deg_s[16];
        App_Console_FmtF(turns_s, (int)sizeof(turns_s), rotor_turns, 5U);
        App_Console_FmtF(deg_s,   (int)sizeof(deg_s),   ang_deg,     2U);

        Bsp_Serial_Printf("%-8s 转子圈数=%12s  (rel=%ld)\r\n",
                          name, turns_s, (long)m->Relative_Encoder);

        /* 反推总减速比：总减速比 = 转子圈数 / 关节圈数。
         * 关节圈数 = ang / 2π（ang 已用当前 Gear_Ratio 算出）。 */
        Bsp_Serial_Printf("         ang=%8s deg   当前设的总减速比=%s\r\n",
                          deg_s, (i == 0U) ? "268.84 (19.2032x14)"
                                           : " 99.86 (19.2032x5.2)");
    }

    Bsp_Serial_Printf("\r\n标定法: 记下圈数 -> 关节转一整圈(目视回原位) -> 再记圈数\r\n");
    Bsp_Serial_Printf("        两次之差 = 实测总减速比，应接近 268.84 / 99.86\r\n");
    Bsp_Serial_Printf("        （转不了整圈就用机械双极限，差值 x 360/行程角度）\r\n");
}

void App_Motor_PrintStatus(void)
{
    uint32_t esr = Bsp_Can_GetErrorState();
    uint32_t tsr = Bsp_Can_GetTxStatus();

    /* ⚠️ 浮点用 App_Console_FmtF 转成字符串再打：
     *    本工程用 nano.specs，newlib-nano 默认砍掉了 %f，
     *    直接 printf("%f") 会输出空白（实测踩过）。 */
    char ang_s[16];
    char omg_s[16];

    Bsp_Serial_Printf("--- motor / CAN status ---\r\n");

    Bsp_Serial_Printf("CAN1 ESR=0x%08lX  BOFF=%lu  TEC=%lu  REC=%lu\r\n",
                      (unsigned long)esr,
                      (unsigned long)((esr >> 2) & 1U),
                      (unsigned long)((esr >> 16) & 0xFFU),
                      (unsigned long)((esr >> 24) & 0xFFU));

    Bsp_Serial_Printf("CAN1 TSR=0x%08lX  TME=%lu  pending=0x%lX\r\n",
                      (unsigned long)tsr,
                      (unsigned long)((tsr >> 26) & 0x7U),
                      (unsigned long)Bsp_Can_GetTxPendingMask());

    Bsp_Serial_Printf("CAN1 tx: sub=%lu ok=%lu lost=%lu fail=%lu run=%lu/%lu\r\n",
                      (unsigned long)Bsp_Can_GetTxSubmitted(),
                      (unsigned long)Bsp_Can_GetTxCompleted(),
                      (unsigned long)Bsp_Can_GetTxLost(),
                      (unsigned long)Bsp_Can_GetTxFailCount(),
                      (unsigned long)Bsp_Can_GetTxFailRun(),
                      (unsigned long)Bsp_Can_GetTxFailRunMax());

    for (uint8_t i = 0U; i < APP_JOINT_COUNT; i++)
    {
        Struct_Dvc_M3508 *m = s_joint[i];
        if (m == NULL)
        {
            continue;
        }

        const char *name = (i == APP_JOINT_SHOULDER) ? "shoulder" : "elbow";

        App_Console_FmtF(ang_s, (int)sizeof(ang_s), m->Now_Angle, 3U);
        App_Console_FmtF(omg_s, (int)sizeof(omg_s), m->Now_Omega, 3U);

        Bsp_Serial_Printf("%-8s id=%u %s dir=%+d\r\n",
                          name,
                          (unsigned)m->Id,
                          (m->Status == DVC_M3508_STATUS_ENABLE) ? "ONLINE " : "OFFLINE",
                          (int)m->Dir_Sign);

        /* ang 是**关节(输出轴)**角度，不是电机角度。
         * rel 是相对零点的转子计数，raw 是编码器原始值 ——
         * 想自己判断方向符号时看这两个。 */
        Bsp_Serial_Printf("         ang=%8s rad  omg=%8s rad/s  rel=%ld\r\n",
                          ang_s, omg_s, (long)m->Relative_Encoder);
        Bsp_Serial_Printf("         raw=%5u  round=%ld  T=%2uC  offline=%lums  rx=%lu\r\n",
                          (unsigned)m->Rx_Encoder,
                          (long)m->Total_Round,
                          (unsigned)m->Now_Temperature,
                          (unsigned long)m->Offline_Ms,
                          (unsigned long)m->Flag);

        /* 软限位：越界时打出醒目提示 —— 这是"为什么电机不出力"的常见原因 */
        char lim_lo[16];
        char lim_hi[16];
        App_Console_FmtF(lim_lo, (int)sizeof(lim_lo), m->Limit_Min, 3U);
        App_Console_FmtF(lim_hi, (int)sizeof(lim_hi), m->Limit_Max, 3U);
        Bsp_Serial_Printf("         limit=[%s, %s]%s\r\n",
                          lim_lo, lim_hi,
                          m->Limit_Hit ? "  ** 已越界, 输出被切断 **" : "");
    }

    Bsp_Serial_Printf("motor output: %s\r\n",
                      s_enabled ? "ENABLED" : "DISABLED (input 'motor on' to enable)");
}
