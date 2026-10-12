/**
 * @file    app_wrist.c
 * @brief   应用层：腕关节联动（保持末端水平）。
 */

#include "app_wrist.h"

#include "bsp_servo.h"
#include "bsp_serial.h"
#include "app_console.h"   /* App_Console_FmtF：不用 %f 的定点打印 */
#include "dvc_m3508.h"     /* 读两个关节的角度 */

/* ==================================================================
 * 联动公式
 * ------------------------------------------------------------------
 *   腕关节舵机角(度) = (K1 * 大臂角 + K2 * 小臂角) * 180/pi + Bias_deg
 *
 *   - 大臂角/小臂角单位是 rad（dvc_m3508 里算好的）
 *   - K1/K2 是**无量纲系数**
 *   - Bias_deg 是「大臂小臂都为 0（折叠位）时，舵机应该在的角度」，单位**度**
 *
 * ★ 实机标定值 ★
 *   Bias_deg = 143      实测：折叠位（两关节都 0）时舵机应在 143 度
 *   K1 = -1, K2 = -1    实测试出来的
 *
 * ⚠️ 注意 K1 是**负**的：大臂角 t1 增大时舵机角**减小**。
 *    我原先按"抬高就增大"推成 +1，是错的 —— 以实测为准。
 *
 * 行程推算（143 度是**最大角**，之后一路减小）：
 *   单动大臂: |K1| * 1.803 rad = 103 度  ->  135 - 103 = 32  度
 *   单动小臂: |K2| * 1.500 rad =  86 度  ->  135 -  86 = 49  度
 *   两关节同时走满: 103 + 86 = 189 度    ->  135 - 189 = -54 度  ← 会超！
 *
 *   => **只要不同时把两个关节走满，就在 0~270 度行程内**。
 *      正常作业不会两轴同时满行程。极端情况会撞 0 度极限 ——
 *      标定时盯住，撞了就 `wrist off`。
 * ================================================================== */
/* ==================================================================
 * 联动系数—— ★ 符号推导（不要再改回 -1！）
 * ------------------------------------------------------------------
 * 几何关系：
 *   夹爪指向角 D = (a1 + phi) + 舵机角 + C
 *     a1   = 大臂绝对角 = T1_OFF + S1*t1
 *     phi  = 小臂相对角 = PHI_OFF + S2*t2
 *     C    = 舵机安装常数
 *
 *   要让 D 固定（末端保持审态），就要：
 *     舵机角 = D - C - (a1 + phi)
 *   带入 S1 = S2 = -1：
 *     a1 + phi = (T1_OFF+PHI_OFF) - (t1 + t2)
 *   =>  舵机角 = 常数 + (t1 + t2)
 *
 * ★ 所以 K1 = K2 = **+1**（同号）。
 *
 * ⚠️ 踩过的坑：一直写成 -1，补偿方向反了。
 *    实测现象：0x02 立起后夹爪指向**前下方**，
 *    而正常应该指向**正下方**。两者差 38.5 度（在 (300,350)）。
 *
 * 验算（bias = 135）：
 *   折叠位    t1+t2 =   0.0 度  ->  舵机 135.0 度
 *   (300,350) t1+t2 = -19.3 度  ->  舵机 154.3 度   ✅
 * ================================================================== */
#define WRIST_K1_DEFAULT      (-1.0f)
#define WRIST_K2_DEFAULT      (-1.0f)

/* 折叠位时的舵机角（度）。
 * 它是联动的基准点（gain=0 时腕关节停在这里）。
 * ★ 现场标定：把机械臂放折叠位，用 `servo 1 <us>` 找到
 *   夹爪真正垂直的脉宽，换算成度就是它。
 *   换算: deg = (us - 500) / 2000 * 270 */
#define WRIST_BIAS_DEG_DEFAULT (143.0f)   /* 折叠位时腕关节的水平角 */

/**
 * 上电是否自动开启联动。
 *
 * 0 = **不开**（当前）—— 上电站在复位态，腕关节不跟随。
 *     需要保持末端水平时手动敲 `wrist on`。
 * 1 = 开机即自动 `wrist on` + `gain = 1.0`
 *
 * 为什么改成 0：
 *   上电时机械臂默认就在零点（折叠位），腕关节应该停在复位角不动。
 *   联动一旦开着，后续 `zero` / 复位都会把 CH1 抢过去重算目标角，
 *   与舵机序列打架。
 *
 * ⚠️ 即使手动开了联动，它也只在**两个关节电机都使能且在线**时
 *    才真正动作（见 App_Wrist_TaskLoop 里的 Status 判断）。
 */
#define WRIST_AUTO_ENABLE  0

static float   s_k1       = WRIST_K1_DEFAULT;
static float   s_k2       = WRIST_K2_DEFAULT;
static float   s_bias_deg = WRIST_BIAS_DEG_DEFAULT;

#if WRIST_AUTO_ENABLE
static float   s_gain     = 1.0f;   /* 上电即满增益联动 */
static uint8_t s_enabled  = 1U;     /* 上电即开启 */
#else
static float   s_gain     = 0.0f;
static uint8_t s_enabled  = 0U;
#endif

#define RAD2DEG(r) ((r) * 180.0f / 3.14159265f)

void App_Wrist_Init(void)
{
    s_gain    = 1.0f;   /* 默认满增益；enabled=0 时不会动作，开的瞬间就是完整补偿 */
    s_enabled = 0U;     /* 上电默认不联动 */

    /* ⚠️ **不在这里设 CH1**！
     *
     * 原来这里会把 CH1 设到 bias（143 度 / 1559us），
     * 而上电序列第 1 步又把它设到另一个值
     * —— 两者不一致时腕关节会**先动一下再回来**。
     *
     * 现在 CH1 的初始位置由：
     *   Bsp_Servo_InitPreload()  在 PWM 启动前装载 SERVO_BOOT_US_WRIST
     *   上电序列第 1 步（SEQ_CH_WRIST）再确认一次同一个值
     * 两者一致，不会来回摆。
     *
     * s_bias_deg 仍然是**联动公式的偏置**（度），只是不再用来设初始位置。 */
    (void)s_bias_deg;

    Bsp_Serial_Printf("wrist: 联动默认关闭（需要末端保持水平时敲 wrist on）\r\n");
}

void App_Wrist_TaskLoop(void)
{
    if (s_enabled == 0U)
    {
        return;
    }

    Struct_Dvc_M3508 *sh = Dvc_M3508_Get(0);   /* 大臂 */
    Struct_Dvc_M3508 *el = Dvc_M3508_Get(1);   /* 小臂 */

    if ((sh == NULL) || (el == NULL))
    {
        return;
    }

    /* 离线时不要跟着乱动 —— 角度值可能是旧的无意义值 */
    if ((sh->Status != DVC_M3508_STATUS_ENABLE) ||
        (el->Status != DVC_M3508_STATUS_ENABLE))
    {
        return;
    }

    /* 完整联动角（度） */
    float target = RAD2DEG(s_k1 * sh->Now_Angle + s_k2 * el->Now_Angle) + s_bias_deg;

    /* 增益缩放：gain=0 -> 停在 bias；gain=1 -> 完整联动。
     * 标定时从 0 慢慢加，看方向对不对、会不会撞极限。 */
    float out = s_bias_deg + s_gain * (target - s_bias_deg);

    (void)Bsp_Servo_SetAngle(BSP_SERVO_CH1, out);
}

void App_Wrist_SetCoef(float k1, float k2, float bias_deg)
{
    s_k1       = k1;
    s_k2       = k2;
    s_bias_deg = bias_deg;
}

void App_Wrist_GetCoef(float *k1, float *k2, float *bias_deg)
{
    if (k1 != NULL)       { *k1 = s_k1; }
    if (k2 != NULL)       { *k2 = s_k2; }
    if (bias_deg != NULL) { *bias_deg = s_bias_deg; }
}

void App_Wrist_SetGain(float gain)
{
    if (gain < 0.0f) { gain = 0.0f; }
    if (gain > 1.0f) { gain = 1.0f; }
    s_gain = gain;
}

float App_Wrist_GetGain(void)
{
    return s_gain;
}

void App_Wrist_Enable(uint8_t on)
{
    s_enabled = (on != 0U) ? 1U : 0U;

    /* ★ 开启时把 gain 拉满！
     *
     * 踩过的坑：`App_Wrist_Init()` 把 gain 置成 0（为了避免"上电瞬间满增益"），
     * 而这里只置 s_enabled。结果通过 API 开启时：
     *     out = bias + 0 * (target - bias) = bias
     * **补偿量恒为零** —— 看起来像"补偿太小"，实际是根本没补偿。
     *
     * 手动 `wrist on` 之所以对，是因为用户另外敲了 `wrist gain 1.0`。
     *
     * ⚠️ 标时想从 0 慢慢加的话，开完再敲 `wrist gain <x>` 覆盖即可。 */
    if (on != 0U)
    {
        s_gain = 1.0f;
    }
}

uint8_t App_Wrist_IsEnabled(void)
{
    return s_enabled;
}

void App_Wrist_Dump(void)
{
    char k1_s[16], k2_s[16], bias_s[16], gain_s[16], tgt_s[16], cur_s[16];

    App_Console_FmtF(k1_s,   (int)sizeof(k1_s),   s_k1,        3U);
    App_Console_FmtF(k2_s,   (int)sizeof(k2_s),   s_k2,        3U);
    App_Console_FmtF(bias_s, (int)sizeof(bias_s), s_bias_deg,  1U);
    App_Console_FmtF(gain_s, (int)sizeof(gain_s), s_gain,      2U);

    /* 当前算出来的目标角（度） */
    Struct_Dvc_M3508 *sh = Dvc_M3508_Get(0);
    Struct_Dvc_M3508 *el = Dvc_M3508_Get(1);

    float tgt_deg = s_bias_deg;
    if ((sh != NULL) && (el != NULL))
    {
        float full = RAD2DEG(s_k1 * sh->Now_Angle + s_k2 * el->Now_Angle) + s_bias_deg;
        tgt_deg = s_bias_deg + s_gain * (full - s_bias_deg);
    }

    App_Console_FmtF(tgt_s, (int)sizeof(tgt_s), tgt_deg, 1U);
    App_Console_FmtF(cur_s, (int)sizeof(cur_s),
                     Bsp_Servo_GetAngle(BSP_SERVO_CH1), 1U);

    Bsp_Serial_Printf("--- 腕关节联动 (CH1) ---\r\n");
    Bsp_Serial_Printf("  %s   gain=%s   K1=%s  K2=%s  bias=%s deg\r\n",
                      s_enabled ? "ON " : "OFF", gain_s, k1_s, k2_s, bias_s);

    /* ★ 把**输入**也打出来 —— 光看目标角定不了案。
     * 目标角不对时，要能看出是“输入角度不对”还是“公式不对”。 */
    if ((sh != NULL) && (el != NULL))
    {
        char t1_s[16], t2_s[16], sum_s[16];
        App_Console_FmtF(t1_s,  (int)sizeof(t1_s),  sh->Now_Angle, 4U);
        App_Console_FmtF(t2_s,  (int)sizeof(t2_s),  el->Now_Angle, 4U);
        App_Console_FmtF(sum_s, (int)sizeof(sum_s), RAD2DEG(s_k1 * sh->Now_Angle
                                                          + s_k2 * el->Now_Angle), 2U);
        Bsp_Serial_Printf("  输入: 大臂=%s rad   小臂=%s rad\r\n", t1_s, t2_s);
        Bsp_Serial_Printf("        (K1*大臂 + K2*小臂)*57.3 = %s deg\r\n", sum_s);
    }

    Bsp_Serial_Printf("  目标角=%s deg   实际角=%s deg   脉宽=%u us\r\n",
                      tgt_s, cur_s, (unsigned)Bsp_Servo_GetPulse(BSP_SERVO_CH1));
    Bsp_Serial_Printf("  公式: 舵机角 = (K1*大臂 + K2*小臂)*57.3 + bias，再按 gain 缩放\r\n");
    Bsp_Serial_Printf("  K1=K2=+1 时，机械臂上升 -> 舵机角变小（指向保持）\r\n");
    Bsp_Serial_Printf("  ⚠️ 大臂/小臂角是**相对编码器值**，零点靠 `zero` 标定。\r\n");
    Bsp_Serial_Printf("     上电时臂不在折叠位的话，这里全会偏。\r\n");
}
