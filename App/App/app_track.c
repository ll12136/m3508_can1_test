/**
 * @file    app_track.c
 * @brief   视觉闭环跟随实现（详见 app_track.h）
 */
#include "app_track.h"
#include "app_params.h"
#include "app_motor.h"
#include "app_kin.h"
#include "alg_kinematics.h"
#include "bsp_serial.h"
#include "dvc_m3508.h"

#include <math.h>
#include <stddef.h>

/* ------------------------------------------------------------------ */
/* 状态                                                                */
/* ------------------------------------------------------------------ */
static uint8_t  s_active   = 0U;
static uint8_t  s_have_tgt = 0U;
static float    s_tgt_x    = 0.0f;   /* 上位机给的目标（mm） */
static float    s_tgt_y    = 0.0f;
static float    s_cmd_x    = 0.0f;   /* 限速后"正在追"的点（mm），下发用 */
static float    s_cmd_y    = 0.0f;
static uint32_t s_last_ms  = 0U;     /* 最近一次收到目标的时刻 */
static int8_t   s_elbow    = -1;     /* 上次选的支解：1=肘上、0=另一支、-1=未知 */

/* ★ 方案 A：绝对坐标 X/Y 的"成对生效"暂存 */
static int16_t  s_val_x  = 0;
static int16_t  s_val_y  = 0;
static uint32_t s_ms_x   = 0U;
static uint32_t s_ms_y   = 0U;
static uint8_t  s_pend_x = 0U;
static uint8_t  s_pend_y = 0U;

/* ★ 进入跟随时把原来的"末端指向"存下来，退出时还原 */
static float    s_end_dir_saved = 0.0f;

#define TRACK_TICK_DT_S   0.001f     /* 1kHz */
#define TRACK_DEADBAND_MM 1.0f       /* 误差小于这个就不再动，避免抖 */
#define TRACK_R_MIN_MM    80.0f      /* 可达环带内边界（保护，避免贴近基座） */

/* ------------------------------------------------------------------ */
/* 小工具                                                              */
/* ------------------------------------------------------------------ */
static void track_clamp_reachable(float *x, float *y)
{
    float r = sqrtf((*x) * (*x) + (*y) * (*y));
    float r_max = 0.0f;

    /* 最大半径 = l1 + l2（用正解参数，随标定变） */
    float l1 = 0.0f, l2 = 0.0f, l3 = 0.0f;
    float t1o = 0.0f, t2o = 0.0f, s1 = 0.0f, s2 = 0.0f;
    Kin_GetParams(&l1, &l2, &l3, &t1o, &t2o, &s1, &s2);
    r_max = l1 + l2;

    if (r > r_max)
    {
        float k = r_max / r;
        *x *= k;
        *y *= k;
        r = r_max;
    }
    if (r < TRACK_R_MIN_MM)
    {
        if (r < 0.001f)
        {
            *x = TRACK_R_MIN_MM;   /* 原点方向未定：压到 +x 轴上 */
            *y = 0.0f;
        }
        else
        {
            float k = TRACK_R_MIN_MM / r;
            *x *= k;
            *y *= k;
        }
    }
}

/** 取当前关节角（rad）；取不到返回 0 并置 *ok=0 */
static void track_now_angles(float *t1, float *t2, uint8_t *ok)
{
    Struct_Dvc_M3508 *sh = Dvc_M3508_Get(0);
    Struct_Dvc_M3508 *el = Dvc_M3508_Get(1);

    *ok = 0U;
    *t1 = 0.0f;
    *t2 = 0.0f;
    if ((sh == NULL) || (el == NULL))
    {
        return;
    }
    *t1 = sh->Now_Angle;
    *t2 = el->Now_Angle;
    *ok = 1U;
}

/* ------------------------------------------------------------------ */
/* 对外接口                                                            */
/* ------------------------------------------------------------------ */
void App_Track_Init(void)
{
    s_active   = 0U;
    s_have_tgt = 0U;
    s_tgt_x = s_tgt_y = 0.0f;
    s_cmd_x = s_cmd_y = 0.0f;
    s_last_ms = 0U;
    s_elbow = -1;
    s_pend_x = 0U;
    s_pend_y = 0U;
    s_val_x = s_val_y = 0;
    s_ms_x = s_ms_y = 0U;
}

uint8_t App_Track_Start(void)
{
    float t1 = 0.0f, t2 = 0.0f, x = 0.0f, y = 0.0f;
    uint8_t ok = 0U;

    if (App_Motor_IsEnabled() == 0U)
    {
        return 0U;                       /* 必须先 motor on */
    }

    /* 以当前末端位置作为跟随起点（正解得到，保证不跳） */
    track_now_angles(&t1, &t2, &ok);
    if (ok != 0U)
    {
        Kin_Forward(t1, t2, &x, &y, NULL, NULL);
        s_cmd_x = x;
        s_cmd_y = y;
    }
    else
    {
        s_cmd_x = 0.0f;
        s_cmd_y = 0.0f;
    }
    s_tgt_x = s_cmd_x;
    s_tgt_y = s_cmd_y;

    App_Kin_Stop();                      /* 停掉序列走位插补，避免两套一起写设定点 */

    /* ★ 末端指向：抓球要"垂直向下"（-90°）。
     *   只在本模式内置入，退出时还原 —— 否则会改到其它已调好点位所依赖的默认值。
     *   IK 的几何是：末端 = 腕心 + L3·(cosθ, sinθ)，θ 取错会让末端位置整体偏
     *   2·L3·sin(θ/2)（θ=90° 时约 92mm ⇒ 抓不住球）。 */
    s_end_dir_saved = Kin_GetEndDir();
    Kin_SetEndDir(g_params.track_end_dir_rad);

    s_active   = 1U;
    s_have_tgt = 0U;
    s_elbow    = -1;
    s_last_ms  = HAL_GetTick();
    return 1U;
}

void App_Track_Stop(void)
{
    if (s_active != 0U)
    {
        Kin_SetEndDir(s_end_dir_saved);   /* ★ 还原末端指向（默认 0 = +x 水平） */
    }
    s_active   = 0U;
    s_have_tgt = 0U;
}

uint8_t App_Track_IsActive(void)
{
    return s_active;
}

void App_Track_SetDeltaMm(int16_t dx_mm, int16_t dy_mm)
{
    if (s_active == 0U)
    {
        return;
    }
    s_tgt_x += (float)dx_mm;
    s_tgt_y += (float)dy_mm;
    track_clamp_reachable(&s_tgt_x, &s_tgt_y);
    s_have_tgt = 1U;
    s_last_ms  = HAL_GetTick();
}

void App_Track_SetTargetMm(float x_mm, float y_mm)
{
    if (s_active == 0U)
    {
        return;
    }
    s_tgt_x = x_mm;
    s_tgt_y = y_mm;
    track_clamp_reachable(&s_tgt_x, &s_tgt_y);
    s_have_tgt = 1U;
    s_last_ms  = HAL_GetTick();
}

/* ------------------------------------------------------------------
 * ★ 方案 A：绝对坐标 X/Y 两帧"成对生效"
 * ------------------------------------------------------------------ */
static void track_apply_abs(void)
{
    uint32_t dx;

    if ((s_pend_x == 0U) || (s_pend_y == 0U))
    {
        return;                              /* 还没凑齐一对 */
    }
    dx = (s_ms_x > s_ms_y) ? (s_ms_x - s_ms_y) : (s_ms_y - s_ms_x);
    if (dx > (uint32_t)APP_TRACK_PAIR_MS)    /* 两帧间隔太大：整对丢弃 */
    {
        s_pend_x = 0U;
        s_pend_y = 0U;
        return;
    }

    s_pend_x = 0U;
    s_pend_y = 0U;                            /* 一对用掉即清，等下一对 */

    App_Track_SetTargetMm((float)s_val_x, (float)s_val_y);
}

void App_Track_SetAbsX(int16_t x_mm)
{
    if (s_active == 0U)
    {
        return;
    }
    s_val_x  = x_mm;
    s_ms_x   = HAL_GetTick();
    s_pend_x = 1U;
    track_apply_abs();
}

void App_Track_SetAbsY(int16_t y_mm)
{
    if (s_active == 0U)
    {
        return;
    }
    s_val_y  = y_mm;
    s_ms_y   = HAL_GetTick();
    s_pend_y = 1U;
    track_apply_abs();
}

void App_Track_Tick(void)
{
    float ex, ey, dist, ux, uy, step, nx, ny;
    float t1 = 0.0f, t2 = 0.0f;
    uint8_t ok = 0U;
    Struct_Kin_Solution s_up, s_dn;
    const Struct_Kin_Solution *pick = NULL;
    float vmax;

    if (s_active == 0U)
    {
        return;
    }

    /* 目标过期 ⇒ 停住（保持当前设定点，不下发新点） */
    if ((s_have_tgt == 0U) ||
        ((HAL_GetTick() - s_last_ms) > (uint32_t)g_params.track_stale_ms))
    {
        return;
    }

    ex = s_tgt_x - s_cmd_x;
    ey = s_tgt_y - s_cmd_y;
    dist = sqrtf(ex * ex + ey * ey);

    if (dist <= TRACK_DEADBAND_MM)
    {
        return;                          /* 已经到点，别抖 */
    }

    vmax = g_params.track_vmax_mm_s;
    if (vmax <= 0.0f)
    {
        vmax = 60.0f;
    }

    ux   = ex / dist;
    uy   = ey / dist;
    step = vmax * TRACK_TICK_DT_S;
    if (step > dist)
    {
        step = dist;
    }
    nx = s_cmd_x + ux * step;
    ny = s_cmd_y + uy * step;

    /* 逆解：两支都算，选"合法且离当前关节角最近"的（与 App_Kin_Goto 同策略） */
    track_now_angles(&t1, &t2, &ok);
    if (ok == 0U)
    {
        return;
    }

    if (Kin_Inverse(nx, ny, 1U, &s_up) == 0U)
    {
        pick = &s_up;
    }
    if (Kin_Inverse(nx, ny, 0U, &s_dn) == 0U)
    {
        if (pick == NULL)
        {
            pick = &s_dn;
        }
        else
        {
            float d_up = fabsf(s_up.T1 - t1) + fabsf(s_up.T2 - t2);
            float d_dn = fabsf(s_dn.T1 - t1) + fabsf(s_dn.T2 - t2);
            pick = (d_dn < d_up) ? &s_dn : &s_up;
        }
    }

    if (pick == NULL)
    {
        return;                          /* 都不可达：等下一个目标 */
    }

    /* 支解不要来回跳（跳一下机械臂会甩） */
    {
        int8_t want = (pick->Elbow_Up > 0.5f) ? 1 : 0;
        if ((s_elbow >= 0) && (want != s_elbow) && (dist > 20.0f))
        {
            /* 距离较远时不换支解，继续用上次那支的解 */
            const Struct_Kin_Solution *same =
                (s_elbow == 1) ? ((Kin_Inverse(nx, ny, 1U, &s_up) == 0U) ? &s_up : NULL)
                               : ((Kin_Inverse(nx, ny, 0U, &s_dn) == 0U) ? &s_dn : NULL);
            if (same != NULL)
            {
                pick = same;
            }
        }
        s_elbow = (pick->Elbow_Up > 0.5f) ? 1 : 0;
    }

    App_Motor_PosStart(APP_JOINT_SHOULDER, pick->T1);
    App_Motor_PosStart(APP_JOINT_ELBOW,    pick->T2);

    s_cmd_x = nx;
    s_cmd_y = ny;
}

void App_Track_Status(void)
{
    Bsp_Serial_Printf("track: %s  目标=(%.0f, %.0f)mm  当前指令点=(%.0f, %.0f)mm\r\n"
                      "       Vmax=%.0fmm/s  超时=%ums  跟随期末端指向=%.1f°\r\n",
                      (s_active != 0U) ? "ON" : "off",
                      (double)s_tgt_x, (double)s_tgt_y,
                      (double)s_cmd_x, (double)s_cmd_y,
                      (double)g_params.track_vmax_mm_s,
                      (unsigned)g_params.track_stale_ms,
                      (double)(g_params.track_end_dir_rad * 57.29578f));
}
