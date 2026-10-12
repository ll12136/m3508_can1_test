/**
 * @file    app_kin.c
 * @brief   应用层：运动学命令与标定（给命令行用）。
 *
 * 标定思路：
 *   现在 alg_kinematics 里的几何参数（连杆绝对角偏置、转向符号）是**猜的**，
 *   必须用实测数据修正。标定流程见 `kin` 命令的帮助。
 *
 *   唯一可靠的验证手段是 `kin check`（正解 -> 逆解 -> 正解闭环），
 *   但那只验证**算法**；**几何参数**要靠实测末端位置对比。
 */

#include "app_kin.h"

#include "alg_kinematics.h"
#include "bsp_serial.h"
#include "app_console.h"   /* App_Console_FmtF：不用 %f */
#include "app_motor.h"
#include "dvc_m3508.h"

#include <math.h>

#define R2D (180.0f / 3.14159265f)

void App_Kin_Init(void)
{
    /* 目前不需要额外初始化：alg_kinematics 用静态默认值起步。
     * 参数由命令行 `kin set` 现场修改。 */
}

/* ---- 内部：定点打印一个浮点 ---- */
static void pr(const char *label, float v, uint8_t dec)
{
    char s[16];
    App_Console_FmtF(s, (int)sizeof(s), v, dec);
    Bsp_Serial_Printf("%s%s", label, s);
}

void App_Kin_Dump(void)
{
    float l1, l2, l3, t1o, phio, s1, s2;
    Kin_GetParams(&l1, &l2, &l3, &t1o, &phio, &s1, &s2);

    Bsp_Serial_Printf("--- 运动学参数 ---\r\n");
    pr("  连杆 L1(肩->肘)=", l1, 1U);  Bsp_Serial_Printf(" mm\r\n");
    pr("       L2(肘->腕)=", l2, 1U);  Bsp_Serial_Printf(" mm\r\n");
    pr("       L3(腕->末端)=", l3, 1U); Bsp_Serial_Printf(" mm\r\n");
    pr("  折叠位大臂绝对角=", t1o * R2D, 1U);  Bsp_Serial_Printf(" deg\r\n");
    pr("  折叠位小臂相对角=", phio * R2D, 1U); Bsp_Serial_Printf(" deg\r\n");
    pr("  大臂角符号=", s1, 0U);
    pr("   小臂角符号=", s2, 0U);  Bsp_Serial_Printf("\r\n");

    /* 当前关节角下的正解 —— 方便和实测尺子对比 */
    Struct_Dvc_M3508 *sh = Dvc_M3508_Get(0);
    Struct_Dvc_M3508 *el = Dvc_M3508_Get(1);
    if ((sh != NULL) && (el != NULL))
    {
        float x, y, wx, wy;
        Kin_Forward(sh->Now_Angle, el->Now_Angle, &x, &y, &wx, &wy);

        char a1s[16], a2s[16];
        App_Console_FmtF(a1s, (int)sizeof(a1s), sh->Now_Angle, 3U);
        App_Console_FmtF(a2s, (int)sizeof(a2s), el->Now_Angle, 3U);

        Bsp_Serial_Printf("  当前关节角: 大臂=%s  小臂=%s rad\r\n", a1s, a2s);
        pr("  => 正解末端 = (", x, 1U);
        pr(", ", y, 1U);
        Bsp_Serial_Printf(") mm\r\n");
        pr("     腕心 = (", wx, 1U);
        pr(", ", wy, 1U);
        Bsp_Serial_Printf(") mm\r\n");

        /* 一行速览：方便和运动学沙盒 / 实物直接对比。
         * 格式: 肩/肘(度) -> 末端(x,y) */
        char d1[16], d2[16], xs[16], ys[16];
        App_Console_FmtF(d1, (int)sizeof(d1), sh->Now_Angle * R2D, 1U);
        App_Console_FmtF(d2, (int)sizeof(d2), el->Now_Angle * R2D, 1U);
        App_Console_FmtF(xs, (int)sizeof(xs), x, 1U);
        App_Console_FmtF(ys, (int)sizeof(ys), y, 1U);
        Bsp_Serial_Printf("  [速览] 肩=%s 肘=%s 度  ->  末端(%s, %s) mm\r\n",
                          d1, d2, xs, ys);
    }

    Bsp_Serial_Printf("\r\n标定提示: 把臂摆到某姿态，用尺子量末端坐标，\r\n");
    Bsp_Serial_Printf("          和上面的'正解末端'对比，差得多就调 kin set。\r\n");
}

void App_Kin_Forward(float t1, float t2)
{
    float x, y, wx, wy;
    Kin_Forward(t1, t2, &x, &y, &wx, &wy);

    pr("正解: 关节(", t1, 3U);
    pr(", ", t2, 3U);
    Bsp_Serial_Printf(") rad\r\n");
    pr("  腕心 = (", wx, 1U); pr(", ", wy, 1U); Bsp_Serial_Printf(") mm\r\n");
    pr("  末端 = (", x, 1U);  pr(", ", y, 1U);  Bsp_Serial_Printf(") mm\r\n");
}

void App_Kin_Inverse(float x, float y)
{
    Struct_Kin_Solution s;
    char buf[16];

    pr("逆解 目标末端 = (", x, 1U); pr(", ", y, 1U); Bsp_Serial_Printf(") mm\r\n");

    uint8_t r1 = Kin_Inverse(x, y, 1U, &s);
    if (r1 == 0U)
    {
        App_Console_FmtF(buf, (int)sizeof(buf), s.T1, 3U);
        Bsp_Serial_Printf("  肘上支: 大臂=%s rad (", buf);
        App_Console_FmtF(buf, (int)sizeof(buf), s.T1 * R2D, 1U);
        Bsp_Serial_Printf("%s deg)\r\n", buf);

        App_Console_FmtF(buf, (int)sizeof(buf), s.T2, 3U);
        Bsp_Serial_Printf("          小臂=%s rad (", buf);
        App_Console_FmtF(buf, (int)sizeof(buf), s.T2 * R2D, 1U);
        Bsp_Serial_Printf("%s deg)\r\n", buf);
    }
    else
    {
        Bsp_Serial_Printf("  肘上支: 不可达\r\n");
    }

    uint8_t r2 = Kin_Inverse(x, y, 0U, &s);
    if (r2 == 0U)
    {
        App_Console_FmtF(buf, (int)sizeof(buf), s.T1, 3U);
        Bsp_Serial_Printf("  肘下支: 大臂=%s rad (", buf);
        App_Console_FmtF(buf, (int)sizeof(buf), s.T1 * R2D, 1U);
        Bsp_Serial_Printf("%s deg)\r\n", buf);

        App_Console_FmtF(buf, (int)sizeof(buf), s.T2, 3U);
        Bsp_Serial_Printf("          小臂=%s rad (", buf);
        App_Console_FmtF(buf, (int)sizeof(buf), s.T2 * R2D, 1U);
        Bsp_Serial_Printf("%s deg)\r\n", buf);
    }
    else
    {
        Bsp_Serial_Printf("  肘下支: 不可达\r\n");
    }
}

void App_Kin_Check(void)
{
    /* 在行程内取一批点，做正解->逆解闭环 */
    static const float T1[] = { 0.0f, 0.3f, 0.6f, 0.9f, 1.2f, 1.5f, 1.8f };
    static const float T2[] = { 0.0f, -0.3f, -0.6f, -0.9f, -1.2f, -1.5f };

    Bsp_Serial_Printf("--- 运动学闭环自检 (正解->逆解->正解) ---\r\n");

    uint16_t total = 0U, ok = 0U;
    float max_err = 0.0f;

    for (uint8_t i = 0U; i < (uint8_t)(sizeof(T1) / sizeof(T1[0])); i++)
    {
        for (uint8_t j = 0U; j < (uint8_t)(sizeof(T2) / sizeof(T2[0])); j++)
        {
            Struct_Kin_Solution s;
            total++;
            if (Kin_SelfCheck(T1[i], T2[j], &s) == 0U)
            {
                ok++;
            }
            if (s.Err_Mm > max_err)
            {
                max_err = s.Err_Mm;
            }
        }
    }

    Bsp_Serial_Printf("  取点 %u 个，闭环通过 %u 个\r\n",
                      (unsigned)total, (unsigned)ok);

    char s[16];
    App_Console_FmtF(s, (int)sizeof(s), max_err, 4U);
    Bsp_Serial_Printf("  最大回代误差 = %s mm\r\n", s);
    Bsp_Serial_Printf("  判据: 误差应 < 0.01mm（算法对不对）\r\n");
    Bsp_Serial_Printf("       但这**不验证几何参数** —— 参数要靠实测末端位置对比\r\n");
}

void App_Kin_SetSigns(float s1, float s2)
{
    Kin_SetSigns(s1, s2);
}

/* ==================================================================
 * 轨迹（直线插补）
 * ------------------------------------------------------------------
 * 为什么要预计算：每一段都要逆解，逆解不便宜（含 atan2/acos）。
 * 预先把整条轨迹的关节角算好存下来，TaskLoop 里只做下发，开销极小。
 *
 * 步数上限 60：60 x 2 x 4B = 480 字节 RAM，可接受。
 * ================================================================== */
#define KIN_TRAJ_MAX_STEPS 60U

/* 公共内核的输出缓冲（`kin vmove` 用）。prog 任务层有自己的缓冲。 */
static float    s_traj_t1[KIN_TRAJ_MAX_STEPS];
static float    s_traj_t2[KIN_TRAJ_MAX_STEPS];
static uint16_t s_traj_n     = 0U;    /* 总段数（含起点，段数 = n-1） */
static uint16_t s_traj_idx   = 0U;    /* 下一次要下发的下标 */
static uint8_t  s_traj_on    = 0U;    /* 1 = 正在走 */
static uint32_t s_traj_wait  = 0U;    /* 距离下一段还差几个 tick */

/* 每段之间的间隔（house task 是 10ms，所以这里按 tick 数算）。
 * 50ms 是折中：走太慢整体耗时长；太快关节（粘滞系统）跟不上，
 * 会表现为"一步一跳"而不是平滑直线。 */
#define KIN_TRAJ_TICKS_PER_STEP  5U

uint8_t App_Kin_IsMoving(void)
{
    return s_traj_on;
}

void App_Kin_Stop(void)
{
    s_traj_on   = 0U;
    s_traj_n    = 0U;
    s_traj_idx  = 0U;
    s_traj_wait = 0U;
}

void App_Kin_TrajStatus(void)
{
    if (s_traj_on == 0U)
    {
        Bsp_Serial_Printf("轨迹: 空闲\r\n");
        return;
    }
    Bsp_Serial_Printf("轨迹: 进行中 %u/%u 段\r\n",
                      (unsigned)s_traj_idx, (unsigned)(s_traj_n - 1U));
}

/* ==================================================================
 * 直线插补内核（公共）
 * ------------------------------------------------------------------
 * `kin vmove` 和 `prog` 任务层都用这个函数把笛卡尔直线展开成关节轨迹。
 *
 * 为什么"选离上一个路点最近的支解"很重要：
 *   2R 臂对同一个末端点有两支解（肘上/肘下）。如果中途换了支解，
 *   关节角会突然跳变，末端猛甩一下 —— 可能撞到东西。
 * ================================================================== */
uint8_t Kin_BuildSegment(float x0, float y0, float x1, float y1,
                         uint16_t n_steps,
                         float ref_t1, float ref_t2,
                         float *out_t1, float *out_t2,
                         uint16_t out_cap, uint16_t *out_n)
{
    (void)x0;   /* 起点只用于插值参数，方向由 (x1-x0) 决定 */
    (void)y0;

    if (out_n != NULL) { *out_n = 0U; }

    if ((out_t1 == NULL) || (out_t2 == NULL) || (n_steps < 2U))
    {
        return 1U;
    }
    if (n_steps > out_cap)
    {
        return 1U;
    }

    Struct_Dvc_M3508 *sh = Dvc_M3508_Get(0);
    Struct_Dvc_M3508 *el = Dvc_M3508_Get(1);
    if ((sh == NULL) || (el == NULL))
    {
        return 1U;
    }

    float r1 = ref_t1;
    float r2 = ref_t2;

    for (uint16_t i = 0U; i < n_steps; i++)
    {
        float t = (float)i / (float)(n_steps - 1U);
        float x = x0 + (x1 - x0) * t;
        float y = y0 + (y1 - y0) * t;

        Struct_Kin_Solution s_up, s_dn;
        uint8_t ok_up = Kin_Inverse(x, y, 1U, &s_up);
        uint8_t ok_dn = Kin_Inverse(x, y, 0U, &s_dn);

        if ((ok_up != 0U) && (ok_dn != 0U))
        {
            return 2U;   /* 不可达 */
        }

        #define LIMOK(m, v) (((v) >= (m)->Limit_Min) && ((v) <= (m)->Limit_Max))
        uint8_t uok = (ok_up == 0U) && LIMOK(sh, s_up.T1) && LIMOK(el, s_up.T2);
        uint8_t dok = (ok_dn == 0U) && LIMOK(sh, s_dn.T1) && LIMOK(el, s_dn.T2);

        const Struct_Kin_Solution *pick;
        if (uok && dok)
        {
            float du = fabsf(s_up.T1 - r1) + fabsf(s_up.T2 - r2);
            float dd = fabsf(s_dn.T1 - r1) + fabsf(s_dn.T2 - r2);
            pick = (du <= dd) ? &s_up : &s_dn;
        }
        else if (uok) { pick = &s_up; }
        else if (dok) { pick = &s_dn; }
        else
        {
            return 3U;   /* 有解但超软限位 */
        }

        out_t1[i] = pick->T1;
        out_t2[i] = pick->T2;
        r1 = pick->T1;
        r2 = pick->T2;
    }

    if (out_n != NULL) { *out_n = n_steps; }
    return 0U;
}

uint8_t App_Kin_VMove(float x_mm, float y_to, uint16_t steps)
{
    Struct_Dvc_M3508 *sh = Dvc_M3508_Get(0);
    Struct_Dvc_M3508 *el = Dvc_M3508_Get(1);
    if ((sh == NULL) || (el == NULL))
    {
        return 1U;
    }

    if (steps < 2U)          { steps = 2U; }
    if (steps > KIN_TRAJ_MAX_STEPS) { steps = KIN_TRAJ_MAX_STEPS; }

    /* 起点用**当前正解末端**的坐标，而不是假设的当前位置 ——
     * 这样即使之前有偏差，轨迹也从实际位置开始。 */
    float x_from = 0.0f;
    float y_from = 0.0f;
    Kin_Forward(sh->Now_Angle, el->Now_Angle, &x_from, &y_from, NULL, NULL);

    /* ---- 用公共内核展开整段（不可达 / 超限位都在这里拦住）---- */
    uint16_t n = 0U;
    uint8_t rc = Kin_BuildSegment(x_from, y_from, x_mm, y_to, steps,
                                  sh->Now_Angle, el->Now_Angle,
                                  s_traj_t1, s_traj_t2,
                                  KIN_TRAJ_MAX_STEPS, &n);
    if (rc != 0U)
    {
        Bsp_Serial_Printf(">> vmove 目标 (%d, %d) %s\r\n",
                          (int)x_mm, (int)y_to,
                          (rc == 2U) ? "不可达" : "超出软限位");
        return rc;
    }

    /* ---- 开跑 ---- */
    s_traj_n    = n;
    s_traj_idx  = 0U;
    s_traj_wait = 0U;
    s_traj_on   = 1U;

    Bsp_Serial_Printf(">> vmove x=%d  y %d -> %d mm  分 %u 段\r\n",
                      (int)x_mm, (int)y_from, (int)y_to, (unsigned)steps);
    Bsp_Serial_Printf("   每段约 50ms，总时长约 %u ms\r\n",
                      (unsigned)(steps * 50U));
    return 0U;
}

void App_Kin_TaskLoop(void)
{
    if (s_traj_on == 0U)
    {
        return;
    }

    if (s_traj_idx >= s_traj_n)
    {
        s_traj_on = 0U;
        Bsp_Serial_Printf(">> 轨迹完成\r\n");
        return;
    }

    /* 限速：每 KIN_TRAJ_TICKS_PER_STEP 个 tick 才推进一段。
     * 不限速的话 house task 的 10ms 周期会直接变成段间隔，
     * 关节根本来不及反应。 */
    if (s_traj_wait > 0U)
    {
        s_traj_wait--;
        return;
    }
    s_traj_wait = KIN_TRAJ_TICKS_PER_STEP;

    App_Motor_PosStart(APP_JOINT_SHOULDER, s_traj_t1[s_traj_idx]);
    App_Motor_PosStart(APP_JOINT_ELBOW,    s_traj_t2[s_traj_idx]);

    s_traj_idx++;
}

uint8_t App_Kin_Goto(float x_mm, float y_mm)
{
    Struct_Dvc_M3508 *sh = Dvc_M3508_Get(0);
    Struct_Dvc_M3508 *el = Dvc_M3508_Get(1);
    if ((sh == NULL) || (el == NULL))
    {
        return 1U;
    }

    /* 两支解都算出来，选一个"合法且离当前位置最近"的 */
    Struct_Kin_Solution s_up, s_dn;
    uint8_t ok_up = Kin_Inverse(x_mm, y_mm, 1U, &s_up);
    uint8_t ok_dn = Kin_Inverse(x_mm, y_mm, 0U, &s_dn);

    if ((ok_up != 0U) && (ok_dn != 0U))
    {
        Bsp_Serial_Printf(">> 目标不可达（超出工作空间）\r\n");
        return 1U;
    }

    /* 软限位检查 */
    #define IN_LIMIT(m, v) (((v) >= (m)->Limit_Min) && ((v) <= (m)->Limit_Max))

    uint8_t up_ok = (ok_up == 0U) &&
                    IN_LIMIT(sh, s_up.T1) && IN_LIMIT(el, s_up.T2);
    uint8_t dn_ok = (ok_dn == 0U) &&
                    IN_LIMIT(sh, s_dn.T1) && IN_LIMIT(el, s_dn.T2);

    if ((up_ok == 0U) && (dn_ok == 0U))
    {
        Bsp_Serial_Printf(">> 有解但超出软限位，拒绝\r\n");
        Bsp_Serial_Printf("   （该坐标需要关节走到行程之外）\r\n");
        return 2U;
    }

    /* 选离当前位置近的那支（关节走的路短、更安全） */
    const Struct_Kin_Solution *pick;
    if (up_ok == 0U)
    {
        pick = &s_dn;
    }
    else if (dn_ok == 0U)
    {
        pick = &s_up;
    }
    else
    {
        float d_up = fabsf(s_up.T1 - sh->Now_Angle) + fabsf(s_up.T2 - el->Now_Angle);
        float d_dn = fabsf(s_dn.T1 - sh->Now_Angle) + fabsf(s_dn.T2 - el->Now_Angle);
        pick = (d_up <= d_dn) ? &s_up : &s_dn;
    }

    /* 下发目标 */
    App_Motor_PosStart(APP_JOINT_SHOULDER, pick->T1);
    App_Motor_PosStart(APP_JOINT_ELBOW,    pick->T2);

    char b[16];
    Bsp_Serial_Printf(">> goto (%d, %d) mm   用%s支解\r\n",
                      (int)x_mm, (int)y_mm,
                      (pick->Elbow_Up > 0.5f) ? "肘上" : "肘下");
    App_Console_FmtF(b, (int)sizeof(b), pick->T1, 3U);
    Bsp_Serial_Printf("   大臂 -> %s rad   ", b);
    App_Console_FmtF(b, (int)sizeof(b), pick->T2, 3U);
    Bsp_Serial_Printf("小臂 -> %s rad\r\n", b);

    return 0U;
}

uint8_t App_Kin_Set(float l1, float l2, float l3, float t1_off_deg, float phi_off_deg)
{
    if ((l1 <= 0.0f) || (l2 <= 0.0f) || (l3 <= 0.0f))
    {
        return 1U;
    }

    Kin_SetLinks(l1, l2, l3);
    Kin_SetOffsets(t1_off_deg / R2D, phi_off_deg / R2D);
    return 0U;
}
