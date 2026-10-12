/**
 * @file    bsp_servo.c
 * @brief   BSP 层：舵机 PWM 输出（TIM1，3 通道）。
 */

#include "bsp_servo.h"

#include "tim.h"        /* htim1 */
#include "bsp_serial.h" /* Bsp_Servo_Dump 要打印 */
#include "app_console.h"/* App_Console_FmtF：不用 %f 的定点打印 */

/* ==================================================================
 * TIM1 时基 -> 脉宽换算
 * ------------------------------------------------------------------
 * CubeMX 配置：Prescaler=167, Period=19999, 时钟 168MHz
 *   168MHz / (167+1) = 1MHz  ->  1 计数 = 1us
 *   (19999+1) = 20000 计数  ->  20ms 周期  ->  50Hz
 * 所以 **Compare 值 = 脉宽微秒数**，不需要任何换算。
 * ================================================================== */
#define SERVO_TIM          (&htim1)
#define SERVO_MIN_US       500U     /* 硬下限：绝不输出比这更窄的脉宽 */
#define SERVO_MAX_US       2500U    /* 硬上限：绝不输出比这更宽的脉宽 */

typedef struct
{
    uint32_t channel;       /* TIM_CHANNEL_x */
    uint16_t center_us;     /* 中位脉宽（上电初值） */
    uint16_t min_us;        /* 该通道允许的最窄脉宽 */
    uint16_t max_us;        /* 该通道允许的最宽脉宽 */
    uint16_t pulse_us;      /* 当前脉宽 */
    float    range_deg;     /* min_us..max_us 对应的角度行程 */
    uint8_t  started;       /* PWM 是否已启动 */
} Struct_Servo;

static Struct_Servo s_servo[BSP_SERVO_COUNT] =
{
    /* ★ **三个通道统一 270 度** ——
     *   这样"度"在三个舵机上口径一致（1度 = 1度），
     *   表里不用再区分"腕关节的 200 度"和"夹爪的 200 度"。
     *   0.5ms -> 0 度，2.5ms -> 270 度（标准 270 度舵机）。
     *
     *   ⚠️ 如果夹爪实际只有 180 度行程，输入 >180度会顶到机械限位；
     *     那时用 `servo range <ch> 500 2500 180` 改回来。 */
    { TIM_CHANNEL_1, 1500U, SERVO_MIN_US, SERVO_MAX_US, 1500U, 270.0f, 0U },  /* CH1 腕关节 */
    { TIM_CHANNEL_2, 1500U, SERVO_MIN_US, SERVO_MAX_US, 1500U, 270.0f, 0U },  /* CH2 前爪 */
    { TIM_CHANNEL_3, 1500U, SERVO_MIN_US, SERVO_MAX_US, 1500U, 270.0f, 0U },  /* CH3 后爪 */
};

static const char *s_names[BSP_SERVO_COUNT] = { "CH1", "CH2", "CH3" };

/** 通道用途（给打印用）。 */
static const char *s_usage[BSP_SERVO_COUNT] = { "腕关节", "夹爪", "夹爪" };

/** 把脉宽限幅到该通道允许范围，并加一层全局硬限幅。 */
static uint16_t clamp_pulse(const Struct_Servo *s, uint16_t us)
{
    if (us < s->min_us) { us = s->min_us; }
    if (us > s->max_us) { us = s->max_us; }

    /* 双保险：不管配置成什么，都不越过全局硬限幅 */
    if (us < SERVO_MIN_US) { us = SERVO_MIN_US; }
    if (us > SERVO_MAX_US) { us = SERVO_MAX_US; }

    return us;
}

/** 真正写寄存器。 */
static void apply(Struct_Servo *s)
{
    if (s->started == 0U)
    {
        return;
    }
    __HAL_TIM_SET_COMPARE(SERVO_TIM, s->channel, (uint32_t)s->pulse_us);
}

void Bsp_Servo_Init(void)
{
    for (uint8_t i = 0U; i < (uint8_t)BSP_SERVO_COUNT; i++)
    {
        Struct_Servo *s = &s_servo[i];

        /* ⚠️ 顺序很重要：先把 compare 设成**期望的初值**，再启动 PWM。
         *    反过来的话，启动瞬间会以 CubeMX 里的 Pulse=0 输出一个
         *    0.5us 级的窄脉冲，舵机可能猛冲到一端。
         *
         *    pulse_us 已经由 Bsp_Servo_InitPreload() 设好（没调就是中位）。
         *    这里只是把它写进 compare 寄存器。 */
        s->pulse_us = clamp_pulse(s, s->pulse_us);
        __HAL_TIM_SET_COMPARE(SERVO_TIM, s->channel, (uint32_t)s->pulse_us);

        if (HAL_TIM_PWM_Start(SERVO_TIM, s->channel) == HAL_OK)
        {
            s->started = 1U;
        }
    }
}

void Bsp_Servo_InitPreload(const uint16_t *us)
{
    if (us == NULL)
    {
        return;
    }

    for (uint8_t i = 0U; i < (uint8_t)BSP_SERVO_COUNT; i++)
    {
        /* 只改软件记录值；真正写寄存器在 Bsp_Servo_Init() 里做，
         * 因为那时 PWM 还没启动（started=0 时 apply() 是空操作）。 */
        s_servo[i].pulse_us = clamp_pulse(&s_servo[i], us[i]);
    }
}

void Bsp_Servo_InitPreloadDeg(const float *deg)
{
    if (deg == NULL)
    {
        return;
    }

    for (uint8_t i = 0U; i < (uint8_t)BSP_SERVO_COUNT; i++)
    {
        Struct_Servo *s = &s_servo[i];
        if (s->range_deg <= 0.0f)
        {
            continue;
        }
        float span = (float)(s->max_us - s->min_us);
        float us   = (float)s->min_us + (deg[i] / s->range_deg) * span;
        if (us < 0.0f) { us = 0.0f; }
        s->pulse_us = clamp_pulse(s, (uint16_t)us);
    }
}

void Bsp_Servo_DumpPulse(const char *tag)
{
    Bsp_Serial_Printf("  [%s] CH1=%uus CH2=%uus CH3=%uus\r\n",
                      (tag != NULL) ? tag : "?",
                      (unsigned)s_servo[0].pulse_us,
                      (unsigned)s_servo[1].pulse_us,
                      (unsigned)s_servo[2].pulse_us);
}

uint8_t Bsp_Servo_SetPulse(Enum_Bsp_Servo ch, uint16_t pulse_us)
{
    if ((uint32_t)ch >= (uint32_t)BSP_SERVO_COUNT)
    {
        return 1U;
    }

    Struct_Servo *s = &s_servo[ch];
    s->pulse_us = clamp_pulse(s, pulse_us);
    apply(s);
    return 0U;
}

uint16_t Bsp_Servo_GetPulse(Enum_Bsp_Servo ch)
{
    if ((uint32_t)ch >= (uint32_t)BSP_SERVO_COUNT)
    {
        return 0U;
    }
    return s_servo[ch].pulse_us;
}

/**
 * @brief 按角度设置通道。
 *
 * @return **0 = 成功**；
 *         1 = ch 越界（不是合法通道）
 *         2 = 该通道量程为 0（会除零）
 *
 * ⚠️ 踩过的坑：调用方写成 `if (SetAngle(...) == 0U) 报错`，
 *    把**成功**当成失败 —— 舵机其实转了，日志却报"通道不存在"。
 *    约定统一为：**0 = 成功，非 0 = 失败**。
 */
uint8_t Bsp_Servo_SetAngle(Enum_Bsp_Servo ch, float deg)
{
    if ((uint32_t)ch >= (uint32_t)BSP_SERVO_COUNT)
    {
        return 1U;   /* 通道越界 */
    }

    Struct_Servo *s = &s_servo[ch];

    if (s->range_deg <= 0.0f)
    {
        return 2U;   /* 行程为 0 会除零 */
    }

    /* 角度 -> 脉宽：线性映射 */
    float span = (float)(s->max_us - s->min_us);
    float us   = (float)s->min_us + (deg / s->range_deg) * span;

    if (us < 0.0f) { us = 0.0f; }

    return Bsp_Servo_SetPulse(ch, (uint16_t)us);
}

float Bsp_Servo_GetAngle(Enum_Bsp_Servo ch)
{
    if ((uint32_t)ch >= (uint32_t)BSP_SERVO_COUNT)
    {
        return 0.0f;
    }

    const Struct_Servo *s = &s_servo[ch];
    float span = (float)(s->max_us - s->min_us);

    if (span <= 0.0f)
    {
        return 0.0f;
    }

    return ((float)s->pulse_us - (float)s->min_us) / span * s->range_deg;
}

uint8_t Bsp_Servo_SetRange(Enum_Bsp_Servo ch, uint16_t min_us, uint16_t max_us,
                           float range_deg)
{
    if ((uint32_t)ch >= (uint32_t)BSP_SERVO_COUNT)
    {
        return 1U;
    }
    if ((min_us >= max_us) || (range_deg <= 0.0f))
    {
        return 1U;
    }
    if ((min_us < SERVO_MIN_US) || (max_us > SERVO_MAX_US))
    {
        return 1U;   /* 拒绝越界的配置 */
    }

    Struct_Servo *s = &s_servo[ch];
    s->min_us    = min_us;
    s->max_us    = max_us;
    s->range_deg = range_deg;

    /* 范围变了 -> 当前脉宽可能越界，重新限幅并应用 */
    s->pulse_us = clamp_pulse(s, s->pulse_us);
    apply(s);
    return 0U;
}

uint8_t Bsp_Servo_SetCenter(Enum_Bsp_Servo ch, uint16_t center_us)
{
    if ((uint32_t)ch >= (uint32_t)BSP_SERVO_COUNT)
    {
        return 1U;
    }

    Struct_Servo *s = &s_servo[ch];
    s->center_us = clamp_pulse(s, center_us);
    return 0U;
}

void Bsp_Servo_CenterAll(void)
{
    for (uint8_t i = 0U; i < (uint8_t)BSP_SERVO_COUNT; i++)
    {
        (void)Bsp_Servo_SetPulse((Enum_Bsp_Servo)i, s_servo[i].center_us);
    }
}

void Bsp_Servo_Dump(void)
{
    Bsp_Serial_Printf("--- servo (TIM1, 50Hz, 1us/count) ---\r\n");

    for (uint8_t i = 0U; i < (uint8_t)BSP_SERVO_COUNT; i++)
    {
        const Struct_Servo *s = &s_servo[i];

        char ang_s[16];
        char rng_s[16];
        char ctr_s[16];
        App_Console_FmtF(ang_s, (int)sizeof(ang_s), Bsp_Servo_GetAngle((Enum_Bsp_Servo)i), 1U);

        /* ⚠️ range_deg / 中位角也要用 FmtF 转 —— nano.specs 不支持 %f，
         *    直接写 %.0f 会打成空白（本工程踩过多次）。 */
        App_Console_FmtF(rng_s, (int)sizeof(rng_s), s->range_deg, 0U);
        App_Console_FmtF(ctr_s, (int)sizeof(ctr_s),
                         ((float)s->center_us - 500.0f) / 2000.0f * s->range_deg, 1U);

        /* ★ 统一显示**角度**（脉宽只是驱动内部量，不在这里露出来） */
        Bsp_Serial_Printf("  %s %-6s %s  \u5f53\u524d=%s\u5ea6  \u91cf\u7a0b=0~%s\u5ea6  \u4e2d\u4f4d=%s\u5ea6  (raw %uus)\r\n",
                          s_names[i],
                          s_usage[i],
                          s->started ? "ON " : "OFF",
                          ang_s, rng_s, ctr_s,
                          (unsigned)s->pulse_us);
    }
}

const char *Bsp_Servo_Name(Enum_Bsp_Servo ch)
{
    if ((uint32_t)ch >= (uint32_t)BSP_SERVO_COUNT)
    {
        return "?";
    }
    return s_names[ch];
}
