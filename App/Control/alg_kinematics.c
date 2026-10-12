/**
 * @file    alg_kinematics.c
 * @brief   控制层：平面 2 连杆运动学（正解 / 逆解）。
 */

#include "alg_kinematics.h"
#include "alg_math.h"

#include <math.h>

/* ---- 可标定参数 ---- */
static float s_l1 = KIN_DEFAULT_L1;
static float s_l2 = KIN_DEFAULT_L2;
static float s_l3 = KIN_DEFAULT_L3;

static float s_t1_off   = KIN_DEFAULT_T1_OFFSET;
static float s_phi_off  = KIN_DEFAULT_PHI_OFFSET;

static float s_t1_sign = KIN_DEFAULT_T1_SIGN;
static float s_t2_sign = KIN_DEFAULT_T2_SIGN;

/* 末端指向：默认指向 +x（水平朝右）。
 * 本臂末端姿态由腕关节舵机单独保持，IK 只关心腕心位置。 */
static float s_end_dir = 0.0f;

/* ==================================================================
 * 关节角 -> 连杆绝对角
 * ------------------------------------------------------------------
 *   a1  = T1_Offset + T1_Sign * t1     大臂绝对角
 *   phi = Phi_Offset + T2_Sign * t2    小臂**相对**大臂的角
 *   a2  = a1 + phi                     小臂绝对角
 *
 * ⚠️ a2 不能独立设！它由"大臂方向 + 相对角"决定。
 *    这是踩过的坑：把小臂当独立角会导致逆解分支选择错误，
 *    正解/逆解闭环误差几百 mm。
 * ================================================================== */
static void joint_to_abs(float t1, float t2, float *a1, float *a2)
{
    *a1 = s_t1_off + s_t1_sign * t1;
    *a2 = *a1 + (s_phi_off + s_t2_sign * t2);
}

void Kin_SetLinks(float l1, float l2, float l3)
{
    if (l1 > 0.0f) { s_l1 = l1; }
    if (l2 > 0.0f) { s_l2 = l2; }
    if (l3 > 0.0f) { s_l3 = l3; }
}

void Kin_SetOffsets(float t1_off, float phi_off)
{
    s_t1_off  = t1_off;
    s_phi_off = phi_off;
}

void Kin_SetSigns(float s1, float s2)
{
    s_t1_sign = (s1 < 0.0f) ? -1.0f : +1.0f;
    s_t2_sign = (s2 < 0.0f) ? -1.0f : +1.0f;
}

void Kin_GetParams(float *l1, float *l2, float *l3,
                   float *t1_off, float *phi_off,
                   float *s1, float *s2)
{
    if (l1 != NULL)      { *l1 = s_l1; }
    if (l2 != NULL)      { *l2 = s_l2; }
    if (l3 != NULL)      { *l3 = s_l3; }
    if (t1_off != NULL)  { *t1_off = s_t1_off; }
    if (phi_off != NULL) { *phi_off = s_phi_off; }
    if (s1 != NULL)      { *s1 = s_t1_sign; }
    if (s2 != NULL)      { *s2 = s_t2_sign; }
}

void Kin_SetEndDir(float end_dir_rad)
{
    s_end_dir = end_dir_rad;
}

float Kin_GetEndDir(void)
{
    return s_end_dir;
}

void Kin_Forward(float t1, float t2,
                 float *x_mm, float *y_mm,
                 float *wx_mm, float *wy_mm)
{
    float a1, a2;
    joint_to_abs(t1, t2, &a1, &a2);

    float ex = s_l1 * cosf(a1);
    float ey = s_l1 * sinf(a1);

    float wxx = ex + s_l2 * cosf(a2);
    float wyy = ey + s_l2 * sinf(a2);

    if (wx_mm != NULL) { *wx_mm = wxx; }
    if (wy_mm != NULL) { *wy_mm = wyy; }

    if (x_mm != NULL) { *x_mm = wxx + s_l3 * cosf(s_end_dir); }
    if (y_mm != NULL) { *y_mm = wyy + s_l3 * sinf(s_end_dir); }
}

uint8_t Kin_Inverse(float x_mm, float y_mm, uint8_t elbow_up,
                    Struct_Kin_Solution *out)
{
    if (out == NULL)
    {
        return 1U;
    }

    out->Valid    = 0U;
    out->T1       = 0.0f;
    out->T2       = 0.0f;
    out->Elbow_Up = 0.0f;
    out->Err_Mm   = 0.0f;

    /* ---- 1) 末端 -> 腕心 ---- */
    float wxx = x_mm - s_l3 * cosf(s_end_dir);
    float wyy = y_mm - s_l3 * sinf(s_end_dir);

    float r2 = wxx * wxx + wyy * wyy;
    float r  = sqrtf(r2);

    float r_max = s_l1 + s_l2;
    float r_min = (s_l1 > s_l2) ? (s_l1 - s_l2) : (s_l2 - s_l1);

    if ((r > r_max) || (r < r_min))
    {
        return 1U;   /* 不可达 */
    }

    /* ---- 2) 余弦定理求**相对角** phi 的余弦 ----
     *
     *   r^2 = L1^2 + L2^2 + 2*L1*L2*cos(phi)
     *
     * ⚠️ 注意是 **+** 2*L1*L2*cos(phi)：因为 phi 是"小臂相对大臂"的
     *    转角，phi = 0 表示两连杆同向（伸直，r = L1+L2），
     *    phi = ±pi 表示对折（r = |L1-L2|）。
     *    用 cos 的符号约定搞反会导致解出互补的角。 */
    float cos_phi = (r2 - s_l1 * s_l1 - s_l2 * s_l2) / (2.0f * s_l1 * s_l2);
    if (cos_phi >  1.0f) { cos_phi =  1.0f; }
    if (cos_phi < -1.0f) { cos_phi = -1.0f; }

    /* 两支解：phi 取正或负 —— 对应小臂在大臂的两侧（肘上/肘下） */
    float phi_mag = acosf(cos_phi);
    float phi     = (elbow_up != 0U) ? phi_mag : -phi_mag;

    /* ---- 3) 由腕心方向与肘部几何求 a1 ----
     *
     *   a1 = atan2(wy, wx) - atan2(L2*sin(phi), L1 + L2*cos(phi))
     */
    float a1 = atan2f(wyy, wxx)
             - atan2f(s_l2 * sinf(phi), s_l1 + s_l2 * cosf(phi));

    /* ---- 4) 绝对角 -> 关节角（反解 offset / sign）---- */
    float t1 = (s_t1_sign != 0.0f) ? (a1 - s_t1_off) / s_t1_sign : 0.0f;
    float t2 = (s_t2_sign != 0.0f) ? (phi - s_phi_off) / s_t2_sign : 0.0f;

    out->T1       = t1;
    out->T2       = t2;
    out->Elbow_Up = (elbow_up != 0U) ? 1.0f : 0.0f;
    out->Valid    = 1U;

    /* ---- 5) 回代校验 ---- */
    float bx, by;
    Kin_Forward(t1, t2, &bx, &by, NULL, NULL);
    float dx = bx - x_mm;
    float dy = by - y_mm;
    out->Err_Mm = sqrtf(dx * dx + dy * dy);

    return 0U;
}

uint8_t Kin_SelfCheck(float t1, float t2, Struct_Kin_Solution *out)
{
    if (out == NULL)
    {
        return 1U;
    }

    /* 正解 -> 逆解，两支都试，取回代误差小的那支 */
    float x, y;
    Kin_Forward(t1, t2, &x, &y, NULL, NULL);

    Struct_Kin_Solution s_up, s_dn;
    uint8_t ok_up = Kin_Inverse(x, y, 1U, &s_up);
    uint8_t ok_dn = Kin_Inverse(x, y, 0U, &s_dn);

    if ((ok_up != 0U) && (ok_dn != 0U))
    {
        return 1U;   /* 都不可达 */
    }

    const Struct_Kin_Solution *best;
    if (ok_up != 0U)      { best = &s_dn; }
    else if (ok_dn != 0U) { best = &s_up; }
    else                  { best = (s_up.Err_Mm <= s_dn.Err_Mm) ? &s_up : &s_dn; }

    *out = *best;
    return (out->Err_Mm < 1.0f) ? 0U : 1U;
}
