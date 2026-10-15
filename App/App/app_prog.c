/**
 * @file    app_prog.c
 * @brief   应用层：夹取任务层状态机。
 *
 * 每条腿是一串**动作点**，按顺序执行：
 *
 *     当前位置 --(走法)--> wp[0] --(走法)--> wp[1] ... --> wp[wp_n-1]
 *              每到达一个点：需要停稳就等停稳 -> 做该点的舵机动作 -> 停留
 *
 * 典型闭环 = 去程路径 -> 夹取 -> 回程路径 -> 松手。
 *
 * 走法逐段可指定（借鉴现成的两条命令）：
 *   PROG_MOVE_LINE —— 笛卡尔直线插补（对应 `kin vmove`）
 *   PROG_MOVE_GOTO —— 关节直达（对应 `kin goto`）
 */

#include "app_prog.h"
#include "app_prog_data.h"

#include "app_kin.h"
#include "alg_kinematics.h"   /* Kin_Inverse / Kin_Forward */
#include "app_motor.h"
#include "app_grip.h"
#include "bsp_serial.h"
#include "app_console.h"   /* App_Console_FmtF：不用 %f */
#include "dvc_m3508.h"
#include "app_params.h"    /* ★ g_params.pos_retry_max：未到位重跑次数上限 */

#include <math.h>
#include <stddef.h>        /* NULL */

/* ==================================================================
 * 运动队列
 * ------------------------------------------------------------------
 * 一条腿的所有 LINE 子段展开后串在一起。存的是**关节角**。
 * 容量估算：最多 PROG_MAX_WP(6) 个子段 x 每段 20 步 = 120 步，留到 192。
 * 192 x 2 x 4B = 1.5 KB RAM。
 * ================================================================== */
#define PROG_MOTION_CAP   192U

/* ★ 编译期守卫：最坏情况下队列不能溢出。
 *   最坏 = 每个动作点都用 LINE，每段 steps_per_seg 步。
 *   改 PROG_MAX_WP 或 steps_per_seg 时这里会报错，提醒你一并改。 */
#if (PROG_MOTION_CAP < (PROG_MAX_WP * 20U))
#error "PROG_MOTION_CAP 太小：不够 PROG_MAX_WP x 20 步，请调大"
#endif

/* 每步之间的间隔（house task 是 10ms）。和 `kin` 保持一致。 */
#define PROG_TICKS_PER_STEP  5U

/* 等到位的超时。超了就**先重跑该点**（见 PROG_SETTLE 里的重试），
 * 重试用尽才中止 —— 防止某点永远到不了而卡死。
 *
 * ★ 2026-10-15：**改从 `g_params.prog_settle_timeout_ms` 取**（运行时可变，
 *   默认 8000ms），不再用编译期宏。改值只改 App/Params/app_params.c。 */

#define PROG_MAX_SUB  PROG_MAX_WP

/** s_leg_idx 的哨兵：表示当前跑的是"临时构造的腿"（0x01 机械臂折叠）。 */
#define PROG_LEG_RESET   0xFFU

/** 临时腿（坐标由 App_Prog_RunPath 传入，不属于 s_legs[]）。 */
static Struct_Prog_Leg s_reset_leg;

/** 状态机阶段。 */
typedef enum
{
    PROG_IDLE = 0,
    PROG_MOVE,      /* 正在走子段 */
    PROG_SETTLE,    /* 等停稳 */
    PROG_ACTION,    /* 动夹爪（舵机作业）*/
    PROG_DWELL,     /* 动作后停留 */
    PROG_DONE
} Enum_Prog_Phase;

/**
 * 子段：一条腿被切成的若干段，与动作点一一对应。
 *   LINE 子段 -> 展开成插补轨迹（n 步）
 *   GOTO 子段 -> 只一个目标点（n = 1）
 */
typedef struct
{
    uint16_t start;   /* 在运动队列里的起始下标 */
    uint16_t n;       /* 多少步 */
    uint8_t  stop;    /* 1 = 走完这一段要停下等停稳 */
} Struct_Prog_Sub;

/* ---- 状态 ---- */
static Enum_Prog_Phase s_phase      = PROG_IDLE;
static uint8_t   s_leg_idx     = 0U;   /* 当前腿 */
static uint8_t   s_wp_idx      = 0U;   /* 当前动作点 */
static uint8_t   s_run_all     = 0U;
static uint16_t  s_dwell_left  = 0U;
static uint32_t  s_settle_ms   = 0U;

/* ---- 运动队列 ---- */
static float    s_q_t1[PROG_MOTION_CAP];
static float    s_q_t2[PROG_MOTION_CAP];
static uint16_t s_q_n = 0U;

/* ---- 子段队列（下标与动作点一一对应）---- */
static Struct_Prog_Sub s_sub[PROG_MAX_SUB];
static uint8_t  s_sub_n    = 0U;
static uint16_t s_sub_step = 0U;   /* 当前子段内已下发步数 */
static uint16_t s_q_wait   = 0U;

/* ---- 链式参考（支解连续性）---- */
static float s_ref_t1 = 0.0f;
static float s_ref_t2 = 0.0f;
static float s_ref_x  = 0.0f;
static float s_ref_y  = 0.0f;

/* 校验用的临时缓冲（复用） */
static float s_chk_t1[PROG_MOTION_CAP];
static float s_chk_t2[PROG_MOTION_CAP];
static Struct_Prog_Sub s_chk_sub[PROG_MAX_SUB];

/**
 * 上一次运行是否正常跑完。
 *
 * 为什么要它：`App_Prog_IsRunning() == 0` 有三种含义 ——
 *   跑完了 / 被中止了 / 压根没启动。
 * 上层（作业层）必须能区分「到位」和「中途挂了」，
 * 否则会把"电机失能导致中止"误报成"完成"。
 *
 *   1 = 正常跑完（App_Prog_TaskLoop 里 s_phase -> PROG_DONE）
 *   0 = 被中止 / 失败 / 出错
 */
static uint8_t s_last_ok = 0U;

/** ★ **本动作点的重跑次数**：未到位时"重新跑到这个位置"用掉了几次。
 *  每到点成功即清零（供下一个点用）；整轮任务启动时也在
 *  prog_reset_run_state() 里清 0。上限 = g_params.pos_retry_max。 */
static uint8_t s_retry   = 0U;

/**
 * 内部：把"本次运行"的全部状态清干净。
 *
 * ★ 为什么要有它：
 *   以前这些变量靠 `prog_build_leg()` 间接清（它设 s_q_n / s_sub_n /
 *   s_sub_step / s_q_wait），而 `s_dwell_left` **从来没在启动时清过**。
 *   结果：上一轮残留的 dwell 会让新动作先空转一次；
 *   残留的 s_q_wait 会让新动作先多等几拍。
 *
 *   凡是"本次运行"的状态，**必须在启动处显式清零** ——
 *   不要依赖别的函数顺带清。
 * ================================================================== */
static void prog_reset_run_state(void)
{
    s_wp_idx     = 0U;
    s_dwell_left = 0U;
    s_settle_ms  = 0U;
    s_q_n        = 0U;
    s_sub_n      = 0U;
    s_sub_step   = 0U;
    s_q_wait     = 0U;
    s_last_ok    = 0U;
    s_retry      = 0U;
}

void App_Prog_Init(void)
{
    s_phase   = PROG_IDLE;
    s_last_ok = 0U;
    Bsp_Serial_Printf("prog: 夹取任务层就绪（%u 个点位，输入 prog 看帮助）\r\n",
                      (unsigned)PROG_POINT_COUNT);
}

uint8_t App_Prog_IsRunning(void)
{
    return (s_phase != PROG_IDLE) && (s_phase != PROG_DONE);
}

uint8_t App_Prog_LastOk(void)
{
    return s_last_ok;
}

/* ==================================================================
 * 内部：把一条腿展开成"运动队列 + 子段队列"
 * ------------------------------------------------------------------
 * @param leg      要展开的腿
 * @param commit   1 = 写进真正的队列；0 = 只写校验缓冲
 * @param err_wp   出错时是第几个动作点
 * @return 0 = 成功，1 = 参数/缓冲问题，2 = 不可达，3 = 超软限位
 * ================================================================== */
static uint8_t prog_build_leg(const Struct_Prog_Leg *leg, uint8_t commit,
                              uint8_t *err_wp)
{
    if ((leg == NULL) || (leg->wp_n == 0U) || (leg->wp_n > PROG_MAX_WP))
    {
        return 1U;
    }

    float *dst_t1 = commit ? s_q_t1 : s_chk_t1;
    float *dst_t2 = commit ? s_q_t2 : s_chk_t2;
    Struct_Prog_Sub *dst_sub = commit ? s_sub : s_chk_sub;

    uint16_t steps = leg->steps_per_seg;
    if (steps < 2U)              { steps = 2U; }
    if (steps > PROG_MOTION_CAP) { steps = PROG_MOTION_CAP; }

    float rx  = s_ref_x;
    float ry  = s_ref_y;
    float rt1 = s_ref_t1;
    float rt2 = s_ref_t2;

    uint16_t total = 0U;

    for (uint8_t p = 0U; p < leg->wp_n; p++)
    {
        const Struct_Prog_WP *w = &leg->wp[p];

        /* 最后一点必须停；挂了动作的点也必须停（否则会在移动中夹取）*/
        uint8_t is_last = (p == (uint8_t)(leg->wp_n - 1U));
        uint8_t need_stop = (w->wait_stop != 0U) || is_last ||
                            (w->action != PROG_ACT_NONE);

        if (w->move == PROG_MOVE_GOTO)
        {
            /* ---- 关节直达：只算一个点，且恒为"到点即停" ---- */
            if (total + 1U > PROG_MOTION_CAP)
            {
                if (err_wp != NULL) { *err_wp = p; }
                return 1U;
            }

            Struct_Kin_Solution s_up, s_dn;
            uint8_t ok_up = Kin_Inverse(w->pos.x, w->pos.y, 1U, &s_up);
            uint8_t ok_dn = Kin_Inverse(w->pos.x, w->pos.y, 0U, &s_dn);

            if ((ok_up != 0U) && (ok_dn != 0U))
            {
                if (err_wp != NULL) { *err_wp = p; }
                return 2U;
            }

            Struct_Dvc_M3508 *sh = Dvc_M3508_Get(0);
            Struct_Dvc_M3508 *el = Dvc_M3508_Get(1);
            if ((sh == NULL) || (el == NULL))
            {
                return 1U;
            }

            #define LIMOK(m, v) (((v) >= (m)->Limit_Min) && ((v) <= (m)->Limit_Max))
            uint8_t uok = (ok_up == 0U) && LIMOK(sh, s_up.T1) && LIMOK(el, s_up.T2);
            uint8_t dok = (ok_dn == 0U) && LIMOK(sh, s_dn.T1) && LIMOK(el, s_dn.T2);

            const Struct_Kin_Solution *pick;
            if (uok && dok)
            {
                float du = fabsf(s_up.T1 - rt1) + fabsf(s_up.T2 - rt2);
                float dd = fabsf(s_dn.T1 - rt1) + fabsf(s_dn.T2 - rt2);
                pick = (du <= dd) ? &s_up : &s_dn;
            }
            else if (uok) { pick = &s_up; }
            else if (dok) { pick = &s_dn; }
            else
            {
                if (err_wp != NULL) { *err_wp = p; }
                return 3U;
            }

            dst_t1[total] = pick->T1;
            dst_t2[total] = pick->T2;

            dst_sub[p].start = total;
            dst_sub[p].n     = 1U;
            dst_sub[p].stop  = 1U;    /* GOTO 恒为到点即停 */
            total++;

            rt1 = pick->T1;
            rt2 = pick->T2;
        }
        else
        {
            /* ---- 直线插补：展开成一段轨迹 ---- */
            if (total + steps > PROG_MOTION_CAP)
            {
                if (err_wp != NULL) { *err_wp = p; }
                return 1U;
            }

            uint16_t n = 0U;
            uint8_t rc = Kin_BuildSegment(rx, ry, w->pos.x, w->pos.y, steps,
                                          rt1, rt2,
                                          &dst_t1[total], &dst_t2[total],
                                          (uint16_t)(PROG_MOTION_CAP - total), &n);
            if (rc != 0U)
            {
                if (err_wp != NULL) { *err_wp = p; }
                return rc;
            }

            dst_sub[p].start = total;
            dst_sub[p].n     = n;
            dst_sub[p].stop  = need_stop ? 1U : 0U;
            total = (uint16_t)(total + n);

            rt1 = dst_t1[total - 1U];
            rt2 = dst_t2[total - 1U];
        }

        rx = w->pos.x;
        ry = w->pos.y;
    }

    if (commit != 0U)
    {
        s_q_n      = total;
        s_sub_n    = leg->wp_n;
        s_sub_step = 0U;
        s_q_wait   = 0U;
        s_ref_x    = rx;
        s_ref_y    = ry;
        s_ref_t1   = rt1;
        s_ref_t2   = rt2;
    }

    return 0U;
}

/** 内部：把参考点重置为"当前实际位置"。 */
static void prog_reset_ref(void)
{
    Struct_Dvc_M3508 *sh = Dvc_M3508_Get(0);
    Struct_Dvc_M3508 *el = Dvc_M3508_Get(1);
    if ((sh == NULL) || (el == NULL))
    {
        return;
    }
    s_ref_t1 = sh->Now_Angle;
    s_ref_t2 = el->Now_Angle;
    Kin_Forward(sh->Now_Angle, el->Now_Angle, &s_ref_x, &s_ref_y, NULL, NULL);
}

/** 内部：前置条件检查。 */
static uint8_t prog_precheck(void)
{
    Struct_Dvc_M3508 *sh = Dvc_M3508_Get(0);
    Struct_Dvc_M3508 *el = Dvc_M3508_Get(1);

    if ((sh == NULL) || (el == NULL))
    {
        Bsp_Serial_Printf(">> 电机对象未就绪\r\n");
        return 1U;
    }

    if (App_Motor_IsEnabled() == 0U)
    {
        Bsp_Serial_Printf(">> 电机未使能，先敲 motor on\r\n");
        return 1U;
    }
    return 0U;
}

/** 内部：检查一条腿的配置是否自洽（不涉及运动学）。 */
static uint8_t prog_check_leg_cfg(const Struct_Prog_Leg *leg, uint8_t idx)
{
    if (leg == NULL)
    {
        return 0U;   /* 没配置，跳过 */
    }
    if (leg->wp_n == 0U)
    {
        Bsp_Serial_Printf(">> 配置错误: %s 点没有动作点\r\n", App_Prog_PointName(idx));
        return 1U;
    }
    if (leg->wp_n > PROG_MAX_WP)
    {
        Bsp_Serial_Printf(">> 配置错误: %s 点动作点 %u 个，超过上限 %u\r\n",
                          App_Prog_PointName(idx), (unsigned)leg->wp_n,
                          (unsigned)PROG_MAX_WP);
        return 1U;
    }

    for (uint8_t p = 0U; p < leg->wp_n; p++)
    {
        const Struct_Prog_WP *w = &leg->wp[p];

        /* 挂动作的点必须停稳，否则会在移动中夹取 —— 自动修正并警告 */
        if ((w->action != PROG_ACT_NONE) && (w->wait_stop == 0U))
        {
            Bsp_Serial_Printf(">> [警告] %s 点第 %u 步挂了舵机动作但没设停稳，已强制停稳\r\n",
                              App_Prog_PointName(idx), (unsigned)(p + 1U));
        }
    }

    return 0U;
}

/** 内部：路径校验（只算，不动）。 */
static uint8_t prog_validate(uint8_t idx, uint8_t run_all)
{
    uint8_t err_wp = 0U;
    uint8_t bad = 0U;

    prog_reset_ref();

    for (uint8_t k = 0U; k < PROG_POINT_COUNT; k++)
    {
        uint8_t i = run_all ? k : idx;
        const Struct_Prog_Leg *leg = App_Prog_GetLeg(i);

        if (leg == NULL)        { continue; }
        if (leg->enabled == 0U) { continue; }

        if (prog_check_leg_cfg(leg, i) != 0U)
        {
            bad = 1U;
            if (run_all == 0U) { break; }
            continue;
        }

        uint8_t rc = prog_build_leg(leg, 0U, &err_wp);
        if (rc != 0U)
        {
            Bsp_Serial_Printf(">> 校验失败: %s 点 第 %u 个动作点 %s\r\n",
                              App_Prog_PointName(i), (unsigned)(err_wp + 1U),
                              (rc == 2U) ? "不可达" :
                              (rc == 3U) ? "超出软限位" : "配置/缓冲问题");
            bad = 1U;
        }

        if (run_all == 0U) { break; }
    }

    return bad;
}

/* ==================================================================
 * 公开接口
 * ================================================================== */
static uint8_t prog_start(uint8_t index, uint8_t run_all)
{
    /* ★ 顺序很重要：**先清零，再展开**。
     *   `prog_build_leg()` 会填 s_q_n / s_sub_n / s_sub_step / s_q_wait；
     *   清零放在它后面会把刚生成的轨迹队列又清空
     *   -> PROG_MOVE 里无步可发 -> **机械臂一动不动**。（踩过这个坑）*/
    prog_reset_run_state();
    prog_reset_ref();

    const Struct_Prog_Leg *leg = App_Prog_GetLeg(index);
    uint8_t err_wp = 0U;
    if (prog_build_leg(leg, 1U, &err_wp) != 0U)
    {
        Bsp_Serial_Printf(">> %s 点展开失败（第 %u 个动作点）\r\n",
                          App_Prog_PointName(index), (unsigned)(err_wp + 1U));
        return 3U;
    }

    s_leg_idx = index;
    s_run_all = run_all;
    s_phase   = PROG_MOVE;

    Bsp_Serial_Printf(">> 开始 %s 点: %u 个动作点 / %u 步\r\n",
                      App_Prog_PointName(index),
                      (unsigned)s_sub_n, (unsigned)s_q_n);
    return 0U;
}

uint8_t App_Prog_Run(uint8_t index)
{
    if (index >= PROG_POINT_COUNT)
    {
        Bsp_Serial_Printf(">> 点位下标 0~%u\r\n", (unsigned)(PROG_POINT_COUNT - 1U));
        return 4U;
    }
    if (App_Prog_IsRunning() != 0U)
    {
        Bsp_Serial_Printf(">> 正在执行中，先敲 prog stop\r\n");
        return 1U;
    }
    if (prog_precheck() != 0U)
    {
        return 2U;
    }
    if (prog_validate(index, 0U) != 0U)
    {
        Bsp_Serial_Printf(">> 路径校验未通过，已拒绝执行（机器未动）\r\n");
        return 3U;
    }
    return prog_start(index, 0U);
}

uint8_t App_Prog_RunAll(void)
{
    if (App_Prog_IsRunning() != 0U)
    {
        Bsp_Serial_Printf(">> 正在执行中，先敲 prog stop\r\n");
        return 1U;
    }
    if (prog_precheck() != 0U)
    {
        return 2U;
    }
    if (prog_validate(0U, 1U) != 0U)
    {
        Bsp_Serial_Printf(">> 有路径校验未通过，已拒绝执行（机器未动）\r\n");
        return 3U;
    }

    Bsp_Serial_Printf(">> 开始全部点位\r\n");
    return prog_start(0U, 1U);
}

/**
 * 内部：取当前正在跑的那条腿。
 *
 * 为什么要这个：
 *   临时腿是一条**临时构造**的腿，坐标由 App_Prog_RunPath() 传入，
 *   不属于 s_legs[]。（0x01 复位 / 0x02 立起 / 0x03 00 都走这条路）
 *   用 s_leg_idx = PROG_LEG_RESET 作为哨兵，这里返回那个临时腿。
 */
static const Struct_Prog_Leg *prog_cur_leg(void)
{
    if (s_leg_idx == PROG_LEG_RESET)
    {
        return &s_reset_leg;
    }
    return App_Prog_GetLeg(s_leg_idx);
}

uint8_t App_Prog_RunPath(const Struct_Prog_Pnt *pts, uint8_t n)
{
    if ((pts == NULL) || (n == 0U))
    {
        Bsp_Serial_Printf(">> [作业] 路径为空\r\n");
        return 1U;
    }
    if (n > PROG_MAX_WP)
    {
        n = PROG_MAX_WP;
    }

    if (App_Prog_IsRunning() != 0U)
    {
        Bsp_Serial_Printf(">> [作业] 机械臂正忙，拒绝走位\r\n");
        return 1U;
    }

    /* 构造临时腿：全部用 LINE 直线插补（= **vmove**），
     * 不挂任何舵机动作。
     *
     * 为什么固定用 vmove 而不是 goto：
     *   作业层传进来的是**笛卡尔坐标**（x, y），
     *   直线插补保证末端沿直线走；关节直走（GOTO）会让末端画一条弧线，
     *   半路可能撞到台面或工件。
     *
     * ⚠️ **不能挂动作** —— 这就是"复位/立起不抓取"的保证。 */
    for (uint8_t i = 0U; i < PROG_MAX_WP; i++)
    {
        s_reset_leg.wp[i].pos.x     = 0.0f;
        s_reset_leg.wp[i].pos.y     = 0.0f;
        s_reset_leg.wp[i].move      = PROG_MOVE_LINE;
        s_reset_leg.wp[i].action    = PROG_ACT_NONE;
        s_reset_leg.wp[i].dwell_ms  = 0U;
        s_reset_leg.wp[i].wait_stop = 1U;   /* 每个点都停稳 */
    }

    for (uint8_t i = 0U; i < n; i++)
    {
        s_reset_leg.wp[i].pos.x = pts[i].x;
        s_reset_leg.wp[i].pos.y = pts[i].y;
    }
    s_reset_leg.wp_n          = n;
    s_reset_leg.steps_per_seg = 20U;
    s_reset_leg.enabled       = 1U;

    /* ★ **先清零，再展开** —— 清零放后面会把刚生成的队列又清空。
     *   `prog_build_leg()` 会填 s_q_n / s_sub_n / s_sub_step / s_q_wait。 */
    prog_reset_run_state();
    prog_reset_ref();

    uint8_t err_wp = 0U;
    if (prog_build_leg(&s_reset_leg, 1U, &err_wp) != 0U)
    {
        Bsp_Serial_Printf(">> [作业] 路径不可达（第 %u 点），拒绝执行\r\n",
                          (unsigned)(err_wp + 1U));
        return 1U;
    }

    s_leg_idx = PROG_LEG_RESET;
    s_run_all = 0U;
    s_phase   = PROG_MOVE;

    return 0U;
}

uint8_t App_Prog_DryRun(void)
{
    Bsp_Serial_Printf("--- prog dry: 空跑校验（不动机器）---\r\n");

    if (prog_validate(0U, 1U) != 0U)
    {
        Bsp_Serial_Printf(">> 校验未通过\r\n");
        return 1U;
    }

    Bsp_Serial_Printf(">> 全部路径通过（可达 + 软限位内）\r\n");
    return 0U;
}

void App_Prog_Stop(void)
{
    App_Kin_Stop();          /* 先让 Kin 停掉 */

    prog_reset_run_state();  /* ★ 本次运行的状态全部清零 */
    s_phase   = PROG_IDLE;
    s_run_all = 0U;
    Bsp_Serial_Printf(">> prog 已中止（关节保持当前位置）\r\n");
}

/** 内部：进入下一条腿；没有了就结束。 */
static void prog_next_leg(void)
{
    uint8_t next;

    /* 临时腿（0x01 折叠 / 0x02 立起）跑完就结束 —— 它不在 s_legs[] 里，
     * 不能顺着下标找。
     *
     * ⚠️ 这里**也要置 s_last_ok = 1**！
     *    漏了它的话：机械臂明明到位了，作业层却报"走位中途失败"。
     *    （踩过这个坑：0x02 到位了却回 ERR_EXEC）*/
    if (s_leg_idx == PROG_LEG_RESET)
    {
        s_phase   = PROG_DONE;
        s_last_ok = 1U;
        return;
    }

    next = (uint8_t)(s_leg_idx + 1U);

    while (next < PROG_POINT_COUNT)
    {
        const Struct_Prog_Leg *l = App_Prog_GetLeg(next);
        if ((l != NULL) && (l->enabled != 0U))
        {
            break;
        }
        next++;
    }

    if ((s_run_all == 0U) || (next >= PROG_POINT_COUNT))
    {
        s_phase   = PROG_DONE;
        s_last_ok = 1U;   /* ★ 正常跑完 */
        Bsp_Serial_Printf(">> prog 完成\r\n");
        return;
    }

    const Struct_Prog_Leg *leg = App_Prog_GetLeg(next);
    uint8_t err_wp = 0U;
    if (prog_build_leg(leg, 1U, &err_wp) != 0U)
    {
        /* 展开失败 = 真失败，s_last_ok 保持 0 */
        Bsp_Serial_Printf(">> %s 点展开失败，中止\r\n", App_Prog_PointName(next));
        s_phase = PROG_DONE;
        return;
    }

    s_leg_idx   = next;
    s_wp_idx    = 0U;
    s_phase     = PROG_MOVE;
    s_sub_step  = 0U;
    s_q_wait    = 0U;
    s_settle_ms = 0U;
    Bsp_Serial_Printf(">> 前往 %s 点\r\n", App_Prog_PointName(next));
}

/** 内部：执行当前动作点挂的舵机作业。 */
static void prog_do_action(void)
{
    const Struct_Prog_Leg *leg = prog_cur_leg();
    if ((leg == NULL) || (s_wp_idx >= leg->wp_n))
    {
        return;
    }

    switch (leg->wp[s_wp_idx].action)
    {
        case PROG_ACT_GRIP:
            App_Grip_Do(APP_GRIP_CLOSE);
            Bsp_Serial_Printf("   [%s #%u] 夹取\r\n",
                              App_Prog_PointName(s_leg_idx), (unsigned)(s_wp_idx + 1U));
            break;

        case PROG_ACT_OPEN:
            App_Grip_Do(APP_GRIP_OPEN);
            Bsp_Serial_Printf("   [%s #%u] 松手\r\n",
                              App_Prog_PointName(s_leg_idx), (unsigned)(s_wp_idx + 1U));
            break;

        case PROG_ACT_OPEN_LOOSE:
            App_Grip_DoLoose();
            Bsp_Serial_Printf("   [%s #%u] 松开\r\n",
                              App_Prog_PointName(s_leg_idx), (unsigned)(s_wp_idx + 1U));
            break;

        case PROG_ACT_TAP:
            /* ★ 拍打是**非阻塞**的：这里只启动，
             *   时序由 App_Grip_TaskLoop() 推进，
             *   完成由 App_Grip_TapBusy() 告诉我们。 */
            App_Grip_Tap();
            Bsp_Serial_Printf("   [%s #%u] 拍打\r\n",
                              App_Prog_PointName(s_leg_idx), (unsigned)(s_wp_idx + 1U));
            break;

        default:
            break;   /* 无动作 */
    }
}

/** 内部：当前动作点是否有舵机动作。 */
static uint8_t prog_wp_has_action(void)
{
    const Struct_Prog_Leg *leg = prog_cur_leg();
    if ((leg == NULL) || (s_wp_idx >= leg->wp_n))
    {
        return 0U;
    }
    return (leg->wp[s_wp_idx].action != PROG_ACT_NONE) ? 1U : 0U;
}

/** 内部：当前动作点的停留时间（换算成 tick）。 */
static uint16_t prog_wp_dwell_ticks(void)
{
    const Struct_Prog_Leg *leg = prog_cur_leg();
    if ((leg == NULL) || (s_wp_idx >= leg->wp_n))
    {
        return 0U;
    }
    return (uint16_t)(leg->wp[s_wp_idx].dwell_ms / 10U);
}

/** 内部：当前位置点到头了，往下推进。 */
static void prog_advance_wp(void)
{
    const Struct_Prog_Leg *leg = prog_cur_leg();
    uint8_t wp_n = (leg != NULL) ? leg->wp_n : 0U;

    if ((uint8_t)(s_wp_idx + 1U) < wp_n)
    {
        s_wp_idx++;
        s_sub_step = 0U;
        s_q_wait   = 0U;
        s_phase    = PROG_MOVE;
    }
    else
    {
        prog_next_leg();
    }
}

void App_Prog_TaskLoop(void)
{
    if ((s_phase == PROG_IDLE) || (s_phase == PROG_DONE))
    {
        return;
    }

    /* ⚠️ 不再因为"电机未使能"就中止 ——
     *    作业层会**自动使能**电机，而 C620 反馈 Status 有几毫秒延迟。
     *    在那几毫秒里这里会误判成"被失能"而把刚启动的作业打断。
     *    现在由作业层在走位前确认使能状态。 */

    switch (s_phase)
    {
        case PROG_MOVE:
        {
            if (s_wp_idx >= s_sub_n)
            {
                s_phase     = PROG_SETTLE;
                s_settle_ms = 0U;
                return;
            }

            const Struct_Prog_Sub *sub = &s_sub[s_wp_idx];

            /* 限速 */
            if (s_q_wait > 0U)
            {
                s_q_wait--;
                return;
            }
            s_q_wait = PROG_TICKS_PER_STEP;

            if (s_sub_step < sub->n)
            {
                uint16_t k = (uint16_t)(sub->start + s_sub_step);
                App_Motor_PosStart(APP_JOINT_SHOULDER, s_q_t1[k]);
                App_Motor_PosStart(APP_JOINT_ELBOW,    s_q_t2[k]);
                s_sub_step++;
                return;
            }

            /* 本动作点的运动下发完毕 */
            if (sub->stop != 0U)
            {
                s_phase     = PROG_SETTLE;
                s_settle_ms = 0U;
            }
            else
            {
                /* "经过"型路径点 -> 直接接着走下一个（不停） */
                prog_advance_wp();
            }
            break;
        }

        case PROG_SETTLE:
        {
            if (App_Motor_IsPosArrived() != 0U)
            {
                s_retry = 0U;   /* ★ 本动作点已到位置：重跑计数清零（给下一个点用）*/
                if (prog_wp_has_action() != 0U)
                {
                    s_phase = PROG_ACTION;
                }
                else
                {
                    prog_advance_wp();
                }
                break;
            }

            s_settle_ms += 10U;

            /* ★ 诊断（2026-10-15 加）：停稳超过 2s 还在等时，每 1s 打一次当前误差 ——
             *   用来区分"**在慢慢爬**（误差在变小）"和"**卡住不动**（误差不变）"。
             *   cmd02 跑不完的成因就靠这一条判定。 */
            if ((s_settle_ms >= 2000U) && ((s_settle_ms % 1000U) == 0U))
            {
                char d1[12], d2[12];
                App_Console_FmtF(d1, (int)sizeof(d1),
                                 App_Motor_GetPosError(APP_JOINT_SHOULDER), 3U);
                App_Console_FmtF(d2, (int)sizeof(d2),
                                 App_Motor_GetPosError(APP_JOINT_ELBOW), 3U);
                Bsp_Serial_Printf(">> %s 点第 %u 个动作点：%ums 未到位"
                                  "（误差 大臂=%s 小臂=%s rad；变小=慢，不变=卡）\r\n",
                                  App_Prog_PointName(s_leg_idx),
                                  (unsigned)(s_wp_idx + 1U),
                                  (unsigned)s_settle_ms, d1, d2);
            }

            if (s_settle_ms >= g_params.prog_settle_timeout_ms)
            {
                /* ★★ 未到位（编码器角 ≠ 目标角，App_Motor_IsPosArrived() 仍为 0）
                 *    -> **重新跑到这个位置**：把本动作点的运动队列**从头重发**
                 *       （s_sub_step/s_q_wait 清零后回到 PROG_MOVE），
                 *       重跑次数上限 = g_params.pos_retry_max（0 = 不重跑）。
                 *    次数用完仍不到位，才走下面的失败路径（s_last_ok 保持 0）。*/
                if (s_retry < g_params.pos_retry_max)
                {
                    s_retry++;
                    Bsp_Serial_Printf(">> %s 点第 %u 个动作点未到位 -> "
                                      "第 %u 次重跑到该点\r\n",
                                      App_Prog_PointName(s_leg_idx),
                                      (unsigned)(s_wp_idx + 1U),
                                      (unsigned)s_retry);
                    s_sub_step  = 0U;
                    s_q_wait    = 0U;
                    s_settle_ms = 0U;
                    s_phase     = PROG_MOVE;   /* 重发这一段 */
                    break;
                }

                float e1 = App_Motor_GetPosError(APP_JOINT_SHOULDER);
                float e2 = App_Motor_GetPosError(APP_JOINT_ELBOW);

                /* ⚠️ 不能用 %.3f —— nano.specs 砍掉了 %f，会打成空白。
                 *    必须用 App_Console_FmtF 转成字符串。 */
                char e1_s[16], e2_s[16];
                App_Console_FmtF(e1_s, (int)sizeof(e1_s), e1, 3U);
                App_Console_FmtF(e2_s, (int)sizeof(e2_s), e2, 3U);

                Bsp_Serial_Printf(">> %s 点第 %u 个动作点未能在 %ums 内到位，中止\r\n",
                                  App_Prog_PointName(s_leg_idx),
                                  (unsigned)(s_wp_idx + 1U),
                                  (unsigned)g_params.prog_settle_timeout_ms);
                Bsp_Serial_Printf("   误差: 大臂=%s 小臂=%s rad\r\n", e1_s, e2_s);

                /* 顺便把当前角也打出来，方便判断是"没走到"还是"坐标偏了" */
                Struct_Dvc_M3508 *sh2 = Dvc_M3508_Get(0);
                Struct_Dvc_M3508 *el2 = Dvc_M3508_Get(1);
                if ((sh2 != NULL) && (el2 != NULL))
                {
                    char a1_s[16], a2_s[16], t1_s[16], t2_s[16];
                    App_Console_FmtF(a1_s, (int)sizeof(a1_s), sh2->Now_Angle, 3U);
                    App_Console_FmtF(a2_s, (int)sizeof(a2_s), el2->Now_Angle, 3U);
                    App_Console_FmtF(t1_s, (int)sizeof(t1_s), sh2->Target_Pos + sh2->Pos_Bias, 3U);
                    App_Console_FmtF(t2_s, (int)sizeof(t2_s), el2->Target_Pos + el2->Pos_Bias, 3U);
                    Bsp_Serial_Printf("   大臂: 当前=%s 目标=%s rad\r\n", a1_s, t1_s);
                    Bsp_Serial_Printf("   小臂: 当前=%s 目标=%s rad\r\n", a2_s, t2_s);
                }

                s_phase = PROG_DONE;
            }
            break;
        }

        case PROG_ACTION:
        {
            prog_do_action();
            s_dwell_left = prog_wp_dwell_ticks();
            s_phase = PROG_DWELL;
            break;
        }

        case PROG_DWELL:
        {
            if (s_dwell_left > 0U)
            {
                s_dwell_left--;
                break;
            }
            prog_advance_wp();
            break;
        }

        default:
            break;
    }
}

/* ==================================================================
 * 打印
 * ================================================================== */
static void prog_pr(const char *label, float v, uint8_t dec)
{
    char s[16];
    App_Console_FmtF(s, (int)sizeof(s), v, dec);
    Bsp_Serial_Printf("%s%s", label, s);
}

void App_Prog_DumpPoint(uint8_t index)
{
    const Struct_Prog_Leg *leg = App_Prog_GetLeg(index);
    if (leg == NULL)
    {
        Bsp_Serial_Printf("点位下标 0~%u\r\n", (unsigned)(PROG_POINT_COUNT - 1U));
        return;
    }

    Bsp_Serial_Printf("--- %s 点 [%u] ---  动作点 %u 个  插补步数 %u  使能 %s\r\n",
                      App_Prog_PointName(index), (unsigned)index,
                      (unsigned)leg->wp_n, (unsigned)leg->steps_per_seg,
                      leg->enabled ? "是" : "否");

    Bsp_Serial_Printf("  #  走法  坐标(mm)         到达后   停留    停稳\r\n");
    for (uint8_t p = 0U; p < leg->wp_n; p++)
    {
        const Struct_Prog_WP *w = &leg->wp[p];
        const char *mv = (w->move == PROG_MOVE_GOTO) ? "G" : "L";
        const char *act = (w->action == PROG_ACT_GRIP) ? "夹取" :
                          (w->action == PROG_ACT_OPEN) ? "松手" :
                          (w->action == PROG_ACT_TAP)  ? "拍打" :
                          (w->action == PROG_ACT_OPEN_LOOSE) ? "松开" : "-";

        Bsp_Serial_Printf("  %u   %s   (", (unsigned)(p + 1U), mv);
        prog_pr("", w->pos.x, 0U);
        prog_pr(",", w->pos.y, 0U);
        Bsp_Serial_Printf(")      %s    %ums   %s\r\n",
                          act, (unsigned)w->dwell_ms,
                          w->wait_stop ? "是" : "否");
    }

    Bsp_Serial_Printf("  走法: L=LINE(直线插补)  G=GOTO(关节直达,到点即停)\r\n");
    Bsp_Serial_Printf("  执行顺序: 逐点移动 -> 停稳 -> 舵机动作 -> 停留 -> 下一个点\r\n");
}

void App_Prog_Dump(void)
{
    static const char *phases[6] = { "空闲", "运动", "等停稳", "舵机", "停留", "完成" };

    Bsp_Serial_Printf("--- 夹取任务层 ---\r\n");
    Bsp_Serial_Printf("  状态: %s", phases[(s_phase < 6U) ? s_phase : 0U]);
    if (App_Prog_IsRunning() != 0U)
    {
        Bsp_Serial_Printf("   当前=%s 点  动作点 %u/%u",
                          App_Prog_PointName(s_leg_idx),
                          (unsigned)(s_wp_idx + 1U), (unsigned)s_sub_n);
    }
    Bsp_Serial_Printf("\r\n\r\n");

    Bsp_Serial_Printf("  点 使能 动作点序列（走法:坐标:动作）\r\n");
    for (uint8_t i = 0U; i < PROG_POINT_COUNT; i++)
    {
        const Struct_Prog_Leg *leg = App_Prog_GetLeg(i);
        if (leg == NULL) { continue; }

        Bsp_Serial_Printf("  %s  %s  ", App_Prog_PointName(i), leg->enabled ? "是" : "否");

        for (uint8_t p = 0U; p < leg->wp_n; p++)
        {
            const Struct_Prog_WP *w = &leg->wp[p];
            char px[16], py[16];
            App_Console_FmtF(px, (int)sizeof(px), w->pos.x, 0U);
            App_Console_FmtF(py, (int)sizeof(py), w->pos.y, 0U);

            Bsp_Serial_Printf("%s(%s,%s)%s ",
                              (w->move == PROG_MOVE_GOTO) ? "G" : "L",
                              px, py,
                              (w->action == PROG_ACT_GRIP) ? "夹" :
                              (w->action == PROG_ACT_OPEN) ? "松" : "");
        }
        Bsp_Serial_Printf("\r\n");
    }

    Bsp_Serial_Printf("\r\n  走法: L=LINE(直线插补,经过不停)  G=GOTO(关节直达,停下等稳)\r\n");
    Bsp_Serial_Printf("  动作: 夹=夹取  松=松手  拍=拍打  开=松开  (空=纯路径点)\r\n");
    Bsp_Serial_Printf("  改坐标: 编辑 App/App/app_prog_data.c 后重新烧录\r\n");
    Bsp_Serial_Printf("  命令: prog dry | prog run <0~%u> | prog runall | prog stop | prog pnt <n>\r\n",
                      (unsigned)(PROG_POINT_COUNT - 1U));
}
