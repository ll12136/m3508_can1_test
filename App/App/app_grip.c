/**
 * @file    app_grip.c
 * @brief   应用层：夹爪控制（前爪 CH2 + 后爪 CH3）。
 */

#include "app_grip.h"

#include "bsp_servo.h"

#include "cmsis_os.h"   /* osKernelGetTickCount */
#include "bsp_serial.h"
#include "app_console.h"   /* App_Console_FmtF：不用 %f */

#include <stddef.h>        /* NULL */

/* ==================================================================
 * 夹爪标定值
 * ------------------------------------------------------------------
 * 机构：前爪(CH2) + 后爪(CH3)，相对运动夹住物体。
 *
 * ★ 实机标定值（用户实测确定）★
 *     前爪 CH2:  松手=1800us  夹取=2000us
 *     后爪 CH3:  松手=1500us  夹取=1700us
 *
 * 注意：两个爪的"夹取"都是**脉宽增大**（同向），不是我之前猜的相反。
 *       数值不同只是因为两个舵机的机械安装位置不同。
 *
 * 重新标定方法（如果换了夹爪或改了机械）：
 *      servo 2 1500 / 1600 / ...    手动找到位置
 *      grip cfg 0 <松手us> <夹取us>
 *      grip cfg 1 <松手us> <夹取us>
 *      grip off / grip on           验证
 * ================================================================== */

#define GRIP_CH_FRONT   0U   /* 前爪 = CH2 */
#define GRIP_CH_REAR    1U   /* 后爪 = CH3 */

typedef struct
{
    Enum_Bsp_Servo servo;    /* 对应的舵机通道 */
    float    open_deg;       /* "松手/收起"角度（度）*/
    float    close_deg;      /* 夹取角度（度）*/
    float    strike_deg;     /* 拍打到位角度（度）*/

    /* ★ **松开位**：第二种张开角度。
     *
     * 为什么要它：现有的 `open_deg` **不适用所有地方** ——
     *   某些抓取点需要张得更开（避开工件/台面）。
     *   `OPEN` 不受影响，两者独立。
     *
     * ⚠️ 放在**结构体末尾**（不打断旧字段序）。 */
    float    loose_deg;
} Struct_Grip;

/* ★ 实机标定值——**角度制**。
 * 三通道统一 270 度量程，换算：deg = (us - 500) / 2000 * 270
 *
 * ⚠️ 这些是从原来的**脉宽标定值**换算来的，
 *    物理位置不变（因为量程也换算了）。
 *
 * strike_deg = **拍打到位角度**，现场用 `grip strike 0 <度>` 调。
 *   ⚠️ 拍打**只用前爪**（见 App_Grip_Tap），后爪的 strike_deg 不参与。
 *
 * 字段顺序：通道, 松手/收起, 夹取, 拍打, **松开位** */
static Struct_Grip s_grip[2] =
{
    /* 前爪 CH2：松手 168.5 / 夹取 202.5 / 拍打 220 / 松开 150 */
    { BSP_SERVO_CH2, 168.5f, 202.5f, 220.0f, 180.0f },
    /* 后爪 CH3：收起 130 / 夹取 162
     *   —— 它**参与**夹取和放下（open_deg 就是"收起位"），
     *      只有**拍打**不用它。 */
    { BSP_SERVO_CH3, 130.0f, 162.0f, 150.0f, 140.0f },
};

static Enum_App_Grip s_state = APP_GRIP_OPEN;

/* ==================================================================
 * 拍打（tap）时序 —— **只用前爪 CH2**
 * ------------------------------------------------------------------
 *   前爪张开 -> (等 OUT_MS) -> 前爪拍到位 -> (等 HIT_MS)
 *     -> 前爪回位张开 -> (等 BACK_MS) -> 完成
 *
 *   后爪全程不动。
 *
 * ⚠️ **非阻塞**：只记阶段和时刻，靠 App_Grip_TaskLoop() 推进。
 *    绝对不能在任务里 delay —— 会把 10ms 的周期任务卡住。
 * ================================================================== */
#define GRIP_TAP_OUT_MS     250U   /* 张开后等多久再拍 */
#define GRIP_TAP_HIT_MS     200U   /* 拍到位的保持 */
#define GRIP_TAP_BACK_MS    50U   /* 回位后等多久算完成 */

typedef enum
{
    GRIP_TAP_IDLE = 0,
    GRIP_TAP_OPEN,     /* 已张开，等 OUT_MS */
    GRIP_TAP_HIT,      /* 已拍到位，等 HIT_MS */
    GRIP_TAP_BACK     /* 已回位，等 BACK_MS */
} Enum_Grip_Tap;

static Enum_Grip_Tap s_tap     = GRIP_TAP_IDLE;
static uint32_t      s_tap_tick = 0U;

void App_Grip_Init(void)
{
    s_state = APP_GRIP_OPEN;

    for (uint8_t i = 0U; i < 2U; i++)
    {
        /* 两个爪都到 open_deg：
         *   前爪 -> 张开（安全，不会夹住东西）
         *   后爪 -> 收起位（130 度）*/
        (void)Bsp_Servo_SetAngle(s_grip[i].servo, s_grip[i].open_deg);
    }
}

/** 内部：把一个通道设到指定角度。 */
static void grip_apply_ch(uint8_t ch, float deg)
{
    (void)Bsp_Servo_SetAngle(s_grip[ch].servo, deg);
}

void App_Grip_Do(Enum_App_Grip action)
{
    s_state = action;

    for (uint8_t i = 0U; i < 2U; i++)
    {
        /* 三态：
         *   CLOSE      -> close_deg（前 202.5 / 后 162）
         *   OPEN       -> open_deg （前 168.5 / 后 130）
         *   OPEN_LOOSE -> loose_deg（前 150 / 后 115）★ 更开 */
        float deg;
        if (action == APP_GRIP_CLOSE)          { deg = s_grip[i].close_deg; }
        else if (action == APP_GRIP_OPEN_LOOSE) { deg = s_grip[i].loose_deg; }
        else                                    { deg = s_grip[i].open_deg; }
        grip_apply_ch(i, deg);
    }
}

Enum_App_Grip App_Grip_Get(void)
{
    return s_state;
}

/* ==================================================================
 * 拍打（tap）
 * ================================================================== */

/* ==================================================================
 * 拍打只用**前爪**（CH2）
 * ------------------------------------------------------------------
 * 后爪不参与拍打（收起不用）。
 *
 * ⚠️ 所以拍打时**不能调 App_Grip_Do()** ——
 *    它会把两个爪一起动，把后爪也拉走。
 *    这里只写 CH2。
 * ================================================================== */

/** 内部：只把**前爪**设到指定角度。 */
static void grip_apply_front(float deg)
{
    grip_apply_ch(GRIP_CH_FRONT, deg);
}

void App_Grip_Tap(void)
{
    if (s_tap != GRIP_TAP_IDLE)
    {
        return;   /* 已经在拍，不重复启动 */
    }

    /* 第 1 步：前爪先张开（抬起来才有"拍"的行程）
     * —— **只动前爪**，后爪不碰。 */
    grip_apply_front(s_grip[GRIP_CH_FRONT].open_deg);

    s_tap      = GRIP_TAP_OPEN;
    s_tap_tick = (uint32_t)osKernelGetTickCount();
}

uint8_t App_Grip_TapBusy(void)
{
    return (s_tap != GRIP_TAP_IDLE) ? 1U : 0U;
}

void App_Grip_TaskLoop(void)
{
    uint32_t now;
    uint32_t elapsed;
    uint32_t need;

    if (s_tap == GRIP_TAP_IDLE)
    {
        return;   /* 零开销 */
    }

    now     = (uint32_t)osKernelGetTickCount();
    elapsed = (uint32_t)(now - s_tap_tick);   /* 无符号差值，天然处理回绕 */

    switch (s_tap)
    {
        case GRIP_TAP_OPEN:
            need = GRIP_TAP_OUT_MS;
            if (elapsed >= need)
            {
                /* ★ 拍下去 —— 只动前爪 */
                grip_apply_front(s_grip[GRIP_CH_FRONT].strike_deg);
                s_tap      = GRIP_TAP_HIT;
                s_tap_tick = now;
            }
            break;

        case GRIP_TAP_HIT:
            need = GRIP_TAP_HIT_MS;
            if (elapsed >= need)
            {
                /* 回位：前爪张开（只动前爪） */
                grip_apply_front(s_grip[GRIP_CH_FRONT].open_deg);
                s_tap      = GRIP_TAP_BACK;
                s_tap_tick = now;
            }
            break;

        case GRIP_TAP_BACK:
            need = GRIP_TAP_BACK_MS;
            if (elapsed >= need)
            {
                s_tap = GRIP_TAP_IDLE;        /* 完成 */
            }
            break;

        default:
            s_tap = GRIP_TAP_IDLE;
            break;
    }
}

uint8_t App_Grip_SetStrike(uint8_t ch, float strike_deg)
{
    if (ch > 1U)
    {
        return 1U;
    }
    if ((strike_deg < 0.0f) || (strike_deg > 270.0f))
    {
        return 1U;
    }

    s_grip[ch].strike_deg = strike_deg;
    return 0U;
}

void App_Grip_GetStrike(uint8_t ch, float *strike_deg)
{
    if ((ch > 1U) || (strike_deg == NULL))
    {
        return;
    }
    *strike_deg = s_grip[ch].strike_deg;
}

void App_Grip_DoLoose(void)
{
    App_Grip_Do(APP_GRIP_OPEN_LOOSE);
}

float App_Grip_LooseDeg(uint8_t ch)
{
    return (ch > 1U) ? 0.0f : s_grip[ch].loose_deg;
}

uint8_t App_Grip_SetLoose(uint8_t ch, float loose_deg)
{
    if (ch > 1U)
    {
        return 1U;
    }
    if ((loose_deg < 0.0f) || (loose_deg > 270.0f))
    {
        return 1U;
    }
    s_grip[ch].loose_deg = loose_deg;
    return 0U;
}

void App_Grip_GetLoose(uint8_t ch, float *loose_deg)
{
    if ((ch > 1U) || (loose_deg == NULL))
    {
        return;
    }
    *loose_deg = s_grip[ch].loose_deg;
}

uint8_t App_Grip_SetPos(uint8_t ch, float open_deg, float close_deg)
{
    if (ch > 1U)
    {
        return 1U;
    }
    /* 三通道统一 270 度量程 */
    if ((open_deg < 0.0f) || (open_deg > 270.0f) ||
        (close_deg < 0.0f) || (close_deg > 270.0f))
    {
        return 1U;
    }

    s_grip[ch].open_deg  = open_deg;
    s_grip[ch].close_deg = close_deg;
    return 0U;
}

void App_Grip_GetPos(uint8_t ch, float *open_deg, float *close_deg)
{
    if (ch > 1U)
    {
        return;
    }
    if (open_deg != NULL)  { *open_deg  = s_grip[ch].open_deg; }
    if (close_deg != NULL) { *close_deg = s_grip[ch].close_deg; }
}

/* ==================================================================
 * 角度访问器
 * ================================================================== */
float App_Grip_RestDeg(uint8_t ch)
{
    return (ch > 1U) ? 0.0f : s_grip[ch].open_deg;
}

float App_Grip_CloseDeg(uint8_t ch)
{
    return (ch > 1U) ? 0.0f : s_grip[ch].close_deg;
}

uint8_t App_Grip_IsUsed(uint8_t ch)
{
    /* 两个爪都参与夹取/放下（只有拍打不用后爪）*/
    return (ch > 1U) ? 0U : 1U;
}

float App_Grip_FrontRestDeg(void)
{
    return App_Grip_RestDeg(GRIP_CH_FRONT);
}

void App_Grip_FrontRelease(void)
{
    grip_apply_front(App_Grip_RestDeg(GRIP_CH_FRONT));
}

void App_Grip_Dump(void)
{
    static const char *names[2] = { "前爪", "后爪" };

    Bsp_Serial_Printf("--- 夹爪（前爪 CH2 / 后爪 CH3）---\r\n");
    Bsp_Serial_Printf("  当前状态: %s\r\n",
                      (s_state == APP_GRIP_CLOSE) ? "夹取" : "放下");
    Bsp_Serial_Printf("  通道  名称  放下/收起   松开      夹取      拍打      当前\r\n");

    for (uint8_t i = 0U; i < 2U; i++)
    {
        char o[12], c[12], k[12], n[12];

        char lo[12];
        App_Console_FmtF(o,  (int)sizeof(o),  s_grip[i].open_deg,  1U);
        App_Console_FmtF(lo, (int)sizeof(lo), s_grip[i].loose_deg, 1U);
        App_Console_FmtF(c,  (int)sizeof(c),  s_grip[i].close_deg, 1U);
        App_Console_FmtF(k,  (int)sizeof(k),  s_grip[i].strike_deg, 1U);
        App_Console_FmtF(n,  (int)sizeof(n),
                         Bsp_Servo_GetAngle(s_grip[i].servo), 1U);

        /* 拍打只用前爪 -> 后爪那一列打 "-" */
        if (i == (uint8_t)GRIP_CH_FRONT)
        {
            Bsp_Serial_Printf("  %-4s  %s  %5s度    %5s度   %5s度   %5s度   %5s度\r\n",
                              Bsp_Servo_Name(s_grip[i].servo), names[i], o, lo, c, k, n);
        }
        else
        {
            Bsp_Serial_Printf("  %-4s  %s  %5s度    %5s度   %5s度   %5s     %5s度\r\n",
                              Bsp_Servo_Name(s_grip[i].servo), names[i], o, lo, c,
                              "不用", n);
        }
    }


    Bsp_Serial_Printf("  标定: grip cfg <0前|1后> <放下/收起度> <夹取度>\r\n");
    Bsp_Serial_Printf("        grip strike 0 <度>        改前爪拍打位\r\n");
    Bsp_Serial_Printf("        grip loose <0前|1后> <度>    改松开位\r\n");
    Bsp_Serial_Printf("  验证: grip on = 夹取   grip off = 放下   grip tap = 拍打\r\n");
    Bsp_Serial_Printf("  拍打**只用前爪**；夹取/放下/松开**两个爪都用**\r\n");
    Bsp_Serial_Printf("  后爪收起位 = s_grip[1].open_deg（130 度）\r\n");
}
