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
#include "app_console.h"   /* App_Console_FmtF（%.f 被 nano.specs 砍掉，必须走它） */
#include "app_grip.h"      /* App_Grip_Do：下落到位后闭合夹爪（0x0E 用）*/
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

/* ==================================================================
 * ★ 观测计数器（2026-10-16 排查"不跟随"新增）—— **纯计数，不改任何控制逻辑**
 * ------------------------------------------------------------------
 * 为什么必须有：跟随链路有 4 条**静默 return** 路径
 *   ① 没进跟随就收到目标（SetAbsX/Y / SetDeltaMm 直接 return）
 *   ② X/Y 两帧超过 APP_TRACK_PAIR_MS ⇒ 整对丢弃
 *   ③ 目标超过 track_stale_ms ⇒ Tick 返回
 *   ④ 落在死区 / 逆解不可达 ⇒ Tick 返回
 * 而 0x22/0x23 是 need_resp=0 的高频帧、**不回帧**，所以上述任一条发生时，
 * 从外部看与"程序坏了"完全一样，无法区分。这里逐条计数，使断点可判。
 * ================================================================== */
static uint8_t  s_dbg        = 0U;    /* 0=关 1=汇总 2=另加逐帧丢弃行 */
static uint32_t s_c_rx22     = 0U;    /* 收到 0x22 帧 */
static uint32_t s_c_rx23     = 0U;    /* 收到 0x23 帧 */
static uint32_t s_c_pair_ok  = 0U;    /* X/Y 成对生效 -> 目标已更新 */
static uint32_t s_c_pair_drop= 0U;    /* 两帧超窗 -> 整对丢弃 */
static uint32_t s_c_inactive = 0U;    /* 收到目标但**没在跟随** -> 静默丢弃 */
static uint32_t s_c_stale    = 0U;    /* Tick: 无目标 / 超过 track_stale_ms */
static uint32_t s_c_dead     = 0U;    /* Tick: 已在死区内 */
static uint32_t s_c_ikfail   = 0U;    /* Tick: 无可用逆解 */
static uint32_t s_c_tx       = 0U;    /* Tick: 真正下发关节设定点 */
static uint32_t s_c_start_ok = 0U;    /* Start 成功 */
static uint32_t s_c_start_fail=0U;    /* Start 失败（电机未使能）*/
static uint32_t s_c_tick      = 0U;   /* Tick 被调用次数（用于确认 1kHz 任务在跑）*/
static uint32_t s_c_desc_ok   = 0U;   /* 0x0E 下落抓取成功次数 */
static uint32_t s_c_desc_fail = 0U;   /* 0x0E 下落抓取失败/超时次数 */

/* ==================================================================
 * ★★ 新方案（2026-10-16）：**垂直下落抓取**（协议指令 0x0E）
 * ------------------------------------------------------------------
 * 与"跟随"完全独立的一套状态：跟随是**高频流**（200ms 无新帧就停），
 * 下落是**一次要跑完的动作**（不受 200ms 过期约束，只受停稳超时保护）。
 * 所以这里不借用 `s_active` / `s_have_tgt`，而是自己一套，互不干扰。
 * ================================================================== */
typedef enum
{
    TRK_DESC_IDLE = 0,   /* 没在下落 */
    TRK_DESC_MOVE,       /* 限速沿 -y 逼近 (x0, y0-depth) */
    TRK_DESC_SETTLE,     /* 命令点到位 -> 等编码器核实到位 */
    TRK_DESC_DONE        /* 已下发夹取（结果放在 s_desc_ok，等调用方取走）*/
} Enum_Track_Desc;

static Enum_Track_Desc s_desc         = TRK_DESC_IDLE;
static float    s_desc_x        = 0.0f;  /* ★ 下落期间锁定的 x（**全程不许变**）*/
static float    s_desc_y_cur    = 0.0f;  /* 当前下发用的 y（限速步进用）*/
static float    s_desc_y_tgt    = 0.0f;  /* 目标 y = 起始 y − depth */
static uint8_t  s_desc_ok       = 0U;    /* 结果：1 成功 */
static uint32_t s_desc_t0_ms    = 0U;    /* SETTLE 阶段起始时刻（HAL_GetTick）*/
static float    s_desc_dir_saved = 0.0f; /* 下落前的末端指向，结束还原 */
static const char *s_desc_reason = "空闲"; /* 结果原因（1kHz 里只赋值指针，不打印）*/

static void track_descend_tick(void);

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
        s_c_start_fail++;
        if (s_dbg != 0U)
        {
            Bsp_Serial_Printf("[TRK] start FAIL motor off\r\n");
        }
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
    s_c_start_ok++;
    if (s_dbg != 0U)
    {
        char s1[12];
        char s2[12];
        App_Console_FmtF(s1, (int)sizeof(s1), s_cmd_x, 0U);
        App_Console_FmtF(s2, (int)sizeof(s2), s_cmd_y, 0U);
        /* ≤48 字符：9600 波特下约 50ms 阻塞，由 5ms 协议任务调用，可接受 */
        Bsp_Serial_Printf("[TRK] start OK at %s,%s\r\n", s1, s2);
    }
    return 1U;
}

void App_Track_Stop(void)
{
    /* ★★ 新方案：收到"停止"时，若正在下落地**一并中止** ——
     *   "立即停"必须是真的立即停，不能出现"已停了但还在往下走"。
     *   （正常流程是香橙派先发 0x21 A1=0 再发 0x0E，所以这条只在
     *     异常顺序 / 急停时才会走到；中止后**不抓**，如实回 ERR_EXEC。）*/
    if ((s_desc == TRK_DESC_MOVE) || (s_desc == TRK_DESC_SETTLE))
    {
        s_desc    = TRK_DESC_DONE;
        s_desc_ok = 0U;
        s_c_desc_fail++;
        Kin_SetEndDir(s_desc_dir_saved);
        Bsp_Serial_Printf(">> [下落] 被\"停止\"中止 -> ERR_EXEC（不抓）\r\n");
    }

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
        s_c_inactive++;              /* ★ 断点①：没进跟随就收到目标 */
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
        s_c_pair_drop++;                     /* ★ 断点②：X/Y 超窗 */
        if (s_dbg >= 2U)
        {
            /* 本函数由 5ms 协议任务调用，**不在 1kHz 任务里** ⇒ 打印安全 */
            Bsp_Serial_Printf("[TRK] pair drop dt=%lums\r\n", (unsigned long)dx);
        }
        return;
    }

    s_pend_x = 0U;
    s_pend_y = 0U;                            /* 一对用掉即清，等下一对 */

    s_c_pair_ok++;                           /* ★ 成对生效：目标已更新 */
    App_Track_SetTargetMm((float)s_val_x, (float)s_val_y);
}

void App_Track_SetAbsX(int16_t x_mm)
{
    if (s_active == 0U)
    {
        s_c_inactive++;              /* ★ 断点①：没进跟随就收到 X */
        s_c_rx22++;
        return;
    }
    s_c_rx22++;
    s_val_x  = x_mm;
    s_ms_x   = HAL_GetTick();
    s_pend_x = 1U;
    track_apply_abs();
}

void App_Track_SetAbsY(int16_t y_mm)
{
    if (s_active == 0U)
    {
        s_c_inactive++;              /* ★ 断点①：没进跟随就收到 Y */
        s_c_rx23++;
        return;
    }
    s_c_rx23++;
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

    s_c_tick++;                     /* ★ 只要在涨就说明 1kHz 任务活着（本函数禁打印）*/

    /* ★★ 新方案：下落抓取**自己一套状态**，先于跟随判断 ——
     *   它是"一次要跑完的动作"，不受 `track_stale_ms`(200ms) 过期约束。 */
    if (s_desc != TRK_DESC_IDLE)
    {
        track_descend_tick();
        return;
    }

    if (s_active == 0U)
    {
        return;
    }

    /* 目标过期 ⇒ 停住（保持当前设定点，不下发新点） */
    if ((s_have_tgt == 0U) ||
        ((HAL_GetTick() - s_last_ms) > (uint32_t)g_params.track_stale_ms))
    {
        s_c_stale++;                /* ★ 断点③：没目标 / 超过 track_stale_ms */
        return;
    }

    ex = s_tgt_x - s_cmd_x;
    ey = s_tgt_y - s_cmd_y;
    dist = sqrtf(ex * ex + ey * ey);

    if (dist <= TRACK_DEADBAND_MM)
    {
        s_c_dead++;                      /* ★ 断点④之一：已在死区内 */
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
        s_c_ikfail++;                    /* ★ 断点④之二：取不到关节角 */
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
        s_c_ikfail++;                    /* ★ 断点④之三：两支逆解都不可达 */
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
    s_c_tx++;                                /* ★ 真正下发成功（执行段的最有力证据）*/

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

/* ==================================================================
 * ★ 观测/日志实现（2026-10-16 排查"不跟随"新增）
 * ------------------------------------------------------------------
 * 打印预算（**这条决定了本函数怎么设计，别照抄普通调试打印**）：
 *   调试台 = 软件串口 PF0/PF1 @9600 8N1 ⇒ 约 1.04 ms/字节；
 *   一行 45 字符 ≈ 47 ms。所以：
 *     · 每次调用**只打一行**（三行轮转），把单次阻塞控制在 ~50ms；
 *     · 调用点必须是 5ms 协议任务并再节流到 500ms（见 freertos.c）；
 *     · **严禁**在 1kHz 的 App_Track_Tick() 里调用本函数。
 * ================================================================== */
void App_Track_SetDebug(uint8_t level)
{
    s_dbg = (level > 2U) ? 2U : level;
}

uint8_t App_Track_GetDebug(void)
{
    return s_dbg;
}

void App_Track_ResetStats(void)
{
    s_c_rx22      = 0U; s_c_rx23      = 0U;
    s_c_pair_ok   = 0U; s_c_pair_drop = 0U;
    s_c_inactive  = 0U; s_c_stale     = 0U;
    s_c_dead      = 0U; s_c_ikfail    = 0U;
    s_c_tx        = 0U; s_c_tick      = 0U;
    s_c_start_ok  = 0U; s_c_start_fail= 0U;
}

void App_Track_DumpStats(void)
{
    static uint8_t rot = 0U;
    char a[16];
    char b[16];
    char c[16];
    char d[16];

    if (s_dbg == 0U)
    {
        return;
    }

    switch (rot)
    {
        case 0U:
            /* 断点①判据：inact>0 ⇒ 目标在收但跟随没开 */
            App_Console_FmtF(a, (int)sizeof(a), s_tgt_x, 0U);
            App_Console_FmtF(b, (int)sizeof(b), s_tgt_y, 0U);
            App_Console_FmtF(c, (int)sizeof(c), s_cmd_x, 0U);
            App_Console_FmtF(d, (int)sizeof(d), s_cmd_y, 0U);
            Bsp_Serial_Printf("[TRK] on=%u tgt=%s,%s cmd=%s,%s\r\n",
                              (unsigned)s_active, a, b, c, d);
            break;

        case 1U:
            /* 断点①/②判据：rx 涨而 ok 不涨 ⇒ 拆帧或超窗 */
            Bsp_Serial_Printf("[TRK] rx=%lu,%lu ok=%lu dr=%lu in=%lu\r\n",
                              (unsigned long)s_c_rx22, (unsigned long)s_c_rx23,
                              (unsigned long)s_c_pair_ok, (unsigned long)s_c_pair_drop,
                              (unsigned long)s_c_inactive);
            break;

        default:
            /* 断点③/④判据：tx 不涨 ⇒ 卡在过期/死区/不可达；tk 不涨 ⇒ 1kHz 任务死了 */
            Bsp_Serial_Printf("[TRK] st=%lu dd=%lu ik=%lu tx=%lu tk=%lu ds=%lu/%lu\r\n",
                              (unsigned long)s_c_stale, (unsigned long)s_c_dead,
                              (unsigned long)s_c_ikfail, (unsigned long)s_c_tx,
                              (unsigned long)s_c_tick,
                              (unsigned long)s_c_desc_ok, (unsigned long)s_c_desc_fail);
            break;
    }
    rot = (uint8_t)((rot + 1U) % 3U);
}

/* ==================================================================
 * ★★ 新方案（2026-10-16）：垂直下落抓取 —— 实现
 * ------------------------------------------------------------------
 * ⚠️⚠️ 本段除 `App_Track_StartDescend()` / `App_Track_DescendClear()` 外，
 *    都跑在 **1kHz 任务**里（`track_descend_tick()` 由 `App_Track_Tick()` 调用）
 *    ⇒ **一律不打印**，只置状态 + 记原因；文字由 5ms 的回报路径输出。
 * ================================================================== */
uint8_t App_Track_DescendBusy(void)
{
    return ((s_desc == TRK_DESC_MOVE) || (s_desc == TRK_DESC_SETTLE)) ? 1U : 0U;
}

uint8_t App_Track_DescendLastOk(void)
{
    return s_desc_ok;
}

void App_Track_DescendClear(void)
{
    if (s_desc == TRK_DESC_DONE)
    {
        s_desc    = TRK_DESC_IDLE;
        s_desc_ok = 0U;
    }
}

/** 打印下落抓取的一次性结果（**5ms 回报路径调用**，不在 1kHz 里）。 */
void App_Track_DescendReport(void)
{
    if (s_desc_ok != 0U)
    {
        Bsp_Serial_Printf(">> [下落] OK：%s\r\n", s_desc_reason);
    }
    else
    {
        Bsp_Serial_Printf(">> [下落] 失败：%s -> ERR_EXEC（不抓）\r\n", s_desc_reason);
    }
}

/** 下落失败收尾（**1kHz 上下文，禁止打印**）：还原末端指向、记状态与原因。 */
static void desc_fail_silent(const char *why)
{
    Kin_SetEndDir(s_desc_dir_saved);
    s_desc_ok     = 0U;
    s_desc        = TRK_DESC_DONE;
    s_desc_reason = why;
    s_c_desc_fail++;
}

uint8_t App_Track_StartDescend(int16_t depth_mm)
{
    float depth = (float)depth_mm;
    float t1 = 0.0f;
    float t2 = 0.0f;
    float x  = 0.0f;
    float y  = 0.0f;
    uint8_t ok = 0U;

    /* 帧内没给深度 -> 用 g_params 兜底；两者都没给就**拒绝**（不猜） */
    if (depth == 0.0f)
    {
        depth = g_params.track_descend_mm;
    }
    if (depth <= 0.0f)
    {
        Bsp_Serial_Printf(">> [下落] 拒绝：未指定下落深度"
                          "（帧 A1/A2 给 mm，或设 g_params.track_descend_mm）\r\n");
        return 0U;
    }
    if (App_Track_DescendBusy() != 0U)
    {
        Bsp_Serial_Printf(">> [下落] 拒绝：上一次下落还在进行\r\n");
        return 0U;
    }
    if (s_desc == TRK_DESC_DONE)
    {
        Bsp_Serial_Printf(">> [下落] 拒绝：上次结果未取走（App_Track_DescendClear）\r\n");
        return 0U;
    }

    /* ★ 兜底：若我方还在跟随，先干净地退出（正常流程香橙派已先发 0x21 A1=0），
     *   避免"跟随 + 下落"两套一起写关节设定点。 */
    if (s_active != 0U)
    {
        App_Track_Stop();
        Bsp_Serial_Printf(">> [下落] 检测到仍在跟随 -> 先退出跟随\r\n");
    }

    /* ★ 基准点 = **当前实际末端位置**（正解取），不是跟随的指令点 ——
     *   "从当前位置垂直下落"必须以下落这一刻的真实位置为准，
     *   否则刚跟随过/刚被动作命令挪过时会从旧点往下扎。 */
    track_now_angles(&t1, &t2, &ok);
    if (ok == 0U)
    {
        Bsp_Serial_Printf(">> [下落] 拒绝：取不到关节角（电机反馈异常）\r\n");
        return 0U;
    }
    Kin_Forward(t1, t2, &x, &y, NULL, NULL);

    App_Kin_Stop();                 /* 停掉序列插补，避免两套一起写设定点 */

    /* ★★ 只改 y：x 全程锁定 ⇒ **纯垂直下落、不做任何横移** */
    s_desc_x     = x;
    s_desc_y_cur = y;
    s_desc_y_tgt = y - depth;

    /* ★ 末端指向必须与跟随期同一个值：退出跟随时已把指向还原成默认值，
     *   不重设的话下降途中末端姿态会变，看起来就是"斜着往下走"。 */
    s_desc_dir_saved = Kin_GetEndDir();
    Kin_SetEndDir(g_params.track_end_dir_rad);

    s_desc_ok      = 0U;
    s_desc_t0_ms   = 0U;
    s_desc_reason  = "进行中";
    s_desc         = TRK_DESC_MOVE;

    if (s_dbg != 0U)
    {
        char a[12];
        char b[12];
        char c[12];
        App_Console_FmtF(a, (int)sizeof(a), s_desc_x, 0U);
        App_Console_FmtF(b, (int)sizeof(b), s_desc_y_cur, 0U);
        App_Console_FmtF(c, (int)sizeof(c), depth, 0U);
        Bsp_Serial_Printf("[TRK] descend x=%s y=%s depth=%s\r\n", a, b, c);
    }
    return 1U;
}

/* ==================================================================
 * ★★ 新方案（2026-10-16）：**单步平移**（协议指令 0x24）
 * ------------------------------------------------------------------
 * 与 `0x20`（帧内直接给 dx/dy 毫米）的区别：**每步走多远是臂侧的变量**
 * `g_params.track_step_mm`，香橙派只说"方向 + 步数" ⇒ 它不必知道 mm 刻度。
 * 复用 `0x20` 同一条增量通道（`App_Track_SetDeltaMm`），动力学完全一致。
 * ⚠️ 本函数由**5ms 协议任务**调用（不在 1kHz 里），所以可以打印；
 *    但 `0x24` 是高频指令 ⇒ **未配置的提示只打一次**，绝不刷屏
 *    （9600 波特下刷屏会把协议任务堵死、丢帧）。
 * ================================================================== */
uint8_t App_Track_Step(int8_t steps, uint8_t dir_code)
{
    static uint8_t s_warned_unset = 0U;
    float mm;
    float dx = 0.0f;
    float dy = 0.0f;

    if (g_params.track_step_mm <= 0.0f)
    {
        if (s_warned_unset == 0U)
        {
            s_warned_unset = 1U;
            Bsp_Serial_Printf(">> [单步] 未设置步长：请设 g_params.track_step_mm"
                              "（mm）—— 本提示只打一次\r\n");
        }
        return 0U;
    }

    if (steps == 0)
    {
        return 1U;                    /* 空步：当合法指令忽略（别当错误）*/
    }

    mm = fabsf((float)steps) * g_params.track_step_mm;

    switch (dir_code)
    {
        case 0U: dx =  mm; break;     /* +x */
        case 1U: dx = -mm; break;     /* −x */
        case 2U: dy =  mm; break;     /* +y */
        case 3U: dy = -mm; break;     /* −y */
        default:
            Bsp_Serial_Printf(">> [单步] 方向码 %u 非法（0=+x 1=−x 2=+y 3=−y）\r\n",
                              (unsigned)dir_code);
            return 0U;
    }

    /* 与 0x20 走同一条路：累加到 s_tgt_x/y（未开跟随时会被静默丢弃并计入 in）*/
    App_Track_SetDeltaMm((int16_t)dx, (int16_t)dy);
    return 1U;
}

/** 下落一步（**1kHz 调用，禁止打印**）。 */
static void track_descend_tick(void)
{
    float ey;
    float step;
    float vmax;
    float t1 = 0.0f;
    float t2 = 0.0f;
    uint8_t ok = 0U;
    Struct_Kin_Solution s_up, s_dn;
    const Struct_Kin_Solution *pick = NULL;

    if (s_desc == TRK_DESC_DONE)
    {
        return;
    }

    /* ---------------- 阶段 1：命令点沿 -y 限速逼近 ---------------- */
    if (s_desc == TRK_DESC_MOVE)
    {
        ey = s_desc_y_tgt - s_desc_y_cur;   /* 只有 y 在变；x 恒等于 s_desc_x */

        if (fabsf(ey) <= TRACK_DEADBAND_MM)
        {
            s_desc_t0_ms = HAL_GetTick();       /* 命令点到位 -> 开始计时核实编码器 */
            s_desc       = TRK_DESC_SETTLE;
            return;
        }

        vmax = g_params.track_vmax_mm_s;
        if (vmax <= 0.0f)
        {
            vmax = 60.0f;
        }
        step = vmax * TRACK_TICK_DT_S;
        if (step > fabsf(ey))
        {
            step = fabsf(ey);
        }
        s_desc_y_cur += (ey > 0.0f) ? step : -step;

        track_now_angles(&t1, &t2, &ok);
        if (ok == 0U)
        {
            desc_fail_silent("取不到关节角");
            return;
        }

        /* 逆解两支，选离当前关节角最近的（与跟随同策略；
         * 单向短程不需要"支解保持"那套防甩逻辑） */
        if (Kin_Inverse(s_desc_x, s_desc_y_cur, 1U, &s_up) == 0U)
        {
            pick = &s_up;
        }
        if (Kin_Inverse(s_desc_x, s_desc_y_cur, 0U, &s_dn) == 0U)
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
            desc_fail_silent("逆解不可达（深度过大/越界）");
            return;
        }

        App_Motor_PosStart(APP_JOINT_SHOULDER, pick->T1);
        App_Motor_PosStart(APP_JOINT_ELBOW,    pick->T2);
        return;
    }

    /* ---------------- 阶段 2：等编码器核实到位 ----------------
     * ★ 判据 = `App_Motor_IsPosArrived()`（编码器角进容差），
     *   超时上限复用 `g_params.prog_settle_timeout_ms`（不另造新参数）。*/
    if (s_desc == TRK_DESC_SETTLE)
    {
        if (App_Motor_IsPosArrived() != 0U)
        {
            /* ★ 核实通过 -> 闭合夹爪（与 0x0A 同口径：舵机开环，不额外等时间）*/
            App_Grip_Do(APP_GRIP_CLOSE);
            Kin_SetEndDir(s_desc_dir_saved);     /* 还原末端指向 */
            s_desc_ok     = 1U;
            s_desc        = TRK_DESC_DONE;
            s_desc_reason = "已到位并已下发夹取";
            s_c_desc_ok++;
            return;
        }

        if (s_desc_t0_ms == 0U)
        {
            s_desc_t0_ms = HAL_GetTick();        /* 兜底：正常不会走到 */
        }
        if ((uint32_t)(HAL_GetTick() - s_desc_t0_ms) >= g_params.prog_settle_timeout_ms)
        {
            desc_fail_silent("停稳超时（未到位）");
        }
        return;
    }
}
