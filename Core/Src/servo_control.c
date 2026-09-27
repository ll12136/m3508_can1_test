#include "servo_control.h"
#include "app_peripherals.h"
#include "stm32f4xx_hal.h"

/*
 * ===== 1. 接线与行程标定 =====
 * 【已确认】本机三个舵机接在 C 板 PWM 排针最前面三路，也就是
 *   TIM1_CH1 = PE9（第 1 个舵机）
 *   TIM1_CH2 = PE11（第 2 个舵机）
 *   TIM1_CH3 = PE13（第 3 个舵机）
 * 剩下的 TIM1_CH4(PE14) / TIM8_CH1(PC6) / TIM8_CH2(PI6) / TIM8_CH3(PI7)
 * 没人用，但仍然会照常输出中位脉宽（1.5ms），不会乱动，也不影响舵机。
 *
 * 要换接线，只改下面 channel 这一列（SERVO_CH_TIM1_CH1 … SERVO_CH_TIM8_CH3）。
 * 每项 = { 通道, 下限角度, 上限角度, 下限脉宽us, 上限脉宽us }。
 */
volatile ServoConfig servo_config[APP_SERVO_COUNT] = {
    { SERVO_CH_TIM1_CH1, 0, 180, 500, 2500 },   /* 舵机 1：PE9  */
    { SERVO_CH_TIM1_CH2, 0, 180, 500, 2500 },   /* 舵机 2：PE11 */
    { SERVO_CH_TIM1_CH3, 0, 180, 500, 2500 },   /* 舵机 3：PE13 */
};

/* ===== 2. 运行状态（Ozone 可直接看/改）===== */
volatile int16_t servo_target_deg[APP_SERVO_COUNT] = { 90, 90, 90 };
volatile int16_t servo_output_deg[APP_SERVO_COUNT] = { 90, 90, 90 };

/*
 * ===== 上电初始角度（三个舵机各自，单位：度）=====
 * 上电、还没收到任何串口命令之前，三个舵机就停在这三个角度上。
 * 三个独立的具名全局变量，Ozone 里按名字就能找到、直接改，
 * 改完重新上电（或复位）生效。
 * 默认 90° = 180° 舵机的中位，对应 1.5ms 脉宽。
 */
volatile int16_t servo_boot_deg_1 = 100;   /* 上电时第 1 个舵机的角度（120） */
volatile int16_t servo_boot_deg_2 = 0;   /* 上电时第 2 个舵机的角度 */
volatile int16_t servo_boot_deg_3 = 0;   /* 上电时第 3 个舵机的角度 */

/* 上电初始角度 → 第 N 个舵机 的引用表（顺序就是 servo_config[] 的顺序） */
static volatile int16_t *const servo_boot_refs[APP_SERVO_COUNT] = {
    &servo_boot_deg_1, &servo_boot_deg_2, &servo_boot_deg_3,
};

/*
 * ===== 3. 命令动作角度（三个舵机各自转到多少度，单位：度）=====
 * 这三个都是独立的具名全局变量，Ozone 里按名字就能找到、直接改，
 * 改完下一条 0x04 命令生效，不用重新烧录。
 * 现在先给中位 90°，量好机械行程后直接改这三个数。
 */
volatile int16_t servo_04_deg_1 = 90;   /* 0x04 时第 1 个舵机转到多少度 */
volatile int16_t servo_04_deg_2 = 90;   /* 0x04 时第 2 个舵机转到多少度 */
volatile int16_t servo_04_deg_3 = 90;   /* 0x04 时第 3 个舵机转到多少度 */

/*
 * 「命令 → 那三个变量」的引用表。
 * 下面这一行就是 0x04 命令引用的三个变量；命令处理代码只认这张表，
 * 所以改角度不用碰任何逻辑，加命令也只需要在这里加一行。
 * （元素个数必须正好等于 APP_SERVO_COUNT，少了或多了编译会直接报错。）
 */
typedef struct {
    volatile int16_t *deg[APP_SERVO_COUNT];
} ServoActionRef;

static const ServoActionRef servo_action_refs[SERVO_ACTION_COUNT] = {
    { { &servo_04_deg_1, &servo_04_deg_2, &servo_04_deg_3 } },   /* 0x04 */
};

/* PWM 通道 → (定时器, 通道号) 的映射，和 ServoChannel 的顺序一一对应 */
typedef struct {
    TIM_HandleTypeDef *timer;
    uint32_t channel;
} ServoChannelMap;

static const ServoChannelMap servo_channel_map[SERVO_CH_COUNT] = {
    { &htim1, TIM_CHANNEL_1 },   /* PE9  */
    { &htim1, TIM_CHANNEL_2 },   /* PE11 */
    { &htim1, TIM_CHANNEL_3 },   /* PE13 */
    { &htim1, TIM_CHANNEL_4 },   /* PE14 */
    { &htim8, TIM_CHANNEL_1 },   /* PC6  */
    { &htim8, TIM_CHANNEL_2 },   /* PI6  */
    { &htim8, TIM_CHANNEL_3 },   /* PI7  */
};

/*
 * 输出角度的真实状态，单位是「千分之一度」。
 * 为什么不用整度：平滑速度是 0.5度/ms，用整度做「每周期走多少」会被整数
 * 除法截断成 0，结果就是输出永远不动（这个坑已经踩过一次了）。
 * servo_output_deg[] 只是它的整度镜像，方便在 Ozone 里看。
 */
static int32_t servo_output_millideg[APP_SERVO_COUNT];

static int16_t clamp_deg(int16_t deg, int16_t minimum, int16_t maximum)
{
    if (deg < minimum) {
        return minimum;
    }
    if (deg > maximum) {
        return maximum;
    }
    return deg;
}

/* 千分之一度 → 脉宽：在 [min_deg, max_deg] 和 [pulse_min_us, pulse_max_us] 之间线性插值 */
static uint16_t millideg_to_pulse_us(const volatile ServoConfig *config, int32_t millideg)
{
    const int32_t min_md = (int32_t)config->min_deg * 1000;
    const int32_t max_md = (int32_t)config->max_deg * 1000;
    const int32_t span_md = max_md - min_md;
    const int32_t span_us = (int32_t)config->pulse_max_us - (int32_t)config->pulse_min_us;

    int32_t md = millideg;
    if (md < min_md) {
        md = min_md;
    }
    if (md > max_md) {
        md = max_md;
    }

    int32_t pulse;
    if (span_md == 0) {
        pulse = (int32_t)config->pulse_min_us;
    } else {
        pulse = (int32_t)config->pulse_min_us + (span_us * (md - min_md)) / span_md;
    }

    /* 再按脉宽范围兜一次底，避免标定填反时输出超范围 */
    const int16_t lo = (config->pulse_min_us < config->pulse_max_us)
        ? config->pulse_min_us : config->pulse_max_us;
    const int16_t hi = (config->pulse_min_us < config->pulse_max_us)
        ? config->pulse_max_us : config->pulse_min_us;
    if (pulse < lo) {
        pulse = lo;
    }
    if (pulse > hi) {
        pulse = hi;
    }
    return (uint16_t)pulse;
}

void Servo_SetChannelPulseUs(ServoChannel channel, uint16_t pulse_us)
{
    if (channel >= SERVO_CH_COUNT) {
        return;
    }
    const ServoChannelMap *map = &servo_channel_map[channel];
    __HAL_TIM_SET_COMPARE(map->timer, map->channel, pulse_us);
}

/* 把某个舵机的输出角度换算成脉宽写到硬件上 */
static void servo_write_output(uint8_t index)
{
    const uint16_t pulse = millideg_to_pulse_us(&servo_config[index],
                                                servo_output_millideg[index]);
    Servo_SetChannelPulseUs((ServoChannel)servo_config[index].channel, pulse);
}

void Servo_SetTargetDeg(uint8_t index, int16_t deg)
{
    if (index >= APP_SERVO_COUNT) {
        return;
    }
    servo_target_deg[index] =
        clamp_deg(deg, servo_config[index].min_deg, servo_config[index].max_deg);
}

int16_t Servo_GetTargetDeg(uint8_t index)
{
    return (index < APP_SERVO_COUNT) ? servo_target_deg[index] : 0;
}

bool Servo_ApplyAction(uint8_t action_index)
{
    if (action_index >= SERVO_ACTION_COUNT) {
        return false;
    }
    /* 只是把那三个角度变量「引用」过来当目标；平滑输出交给 1ms 的
     * Servo_ControlTick1ms()，所以这个函数可以安全地在串口接收中断里调用。 */
    for (uint8_t i = 0U; i < APP_SERVO_COUNT; i++) {
        Servo_SetTargetDeg(i, *servo_action_refs[action_index].deg[i]);
    }
    return true;
}

void Servo_Init(void)
{
    /*
     * 上电流程刻意分成「先算脉宽 → 再起振」，而不是先给中位再改：
     * 如果先输出 1.5ms 再改成初始角度，舵机会先往中位窜一下再拐回来。
     * 这里让每个通道起振时的比较值就已经是最终角度对应的脉宽，
     * 所以第一个完整脉冲就是初始角度，上电不会有多余动作。
     */
    /* 1) 三个舵机的目标角度 / 输出角度都对齐到「上电初始角度」 */
    for (uint8_t i = 0U; i < APP_SERVO_COUNT; i++) {
        const int16_t boot_deg = clamp_deg(*servo_boot_refs[i],
                                           servo_config[i].min_deg,
                                           servo_config[i].max_deg);
        servo_output_millideg[i] = (int32_t)boot_deg * 1000;
        servo_output_deg[i] = boot_deg;
        servo_target_deg[i] = boot_deg;
    }

    /* 2) 逐路算比较值：被舵机占用的通道用该舵机的初始角度，其余用中位脉宽 */
    for (uint8_t ch = 0U; ch < (uint8_t)SERVO_CH_COUNT; ch++) {
        uint16_t pulse = APP_SERVO_PULSE_NEUTRAL_US;
        for (uint8_t i = 0U; i < APP_SERVO_COUNT; i++) {
            if (servo_config[i].channel == ch) {
                pulse = millideg_to_pulse_us(&servo_config[i], servo_output_millideg[i]);
                break;
            }
        }
        Servo_SetChannelPulseUs((ServoChannel)ch, pulse);
    }

    /* 3) 7 路一起起振 */
    for (uint8_t ch = 0U; ch < (uint8_t)SERVO_CH_COUNT; ch++) {
        const ServoChannelMap *map = &servo_channel_map[ch];
        if (HAL_TIM_PWM_Start(map->timer, map->channel) != HAL_OK) {
            Error_Handler();
        }
    }
}

void Servo_ControlTick1ms(void)
{
    for (uint8_t i = 0U; i < APP_SERVO_COUNT; i++) {
        /* 全程用「千分之一度」做运算，避免整数除法把步进截断成 0 */
        const int32_t target_md = (int32_t)servo_target_deg[i] * 1000;
        int32_t output_md = servo_output_millideg[i];

        if (output_md == target_md) {
            continue;
        }

        /* 每周期最多走 APP_SERVO_SLEW_MILLIDEG_PER_TICK 千分之一度 */
        const int32_t step = APP_SERVO_SLEW_MILLIDEG_PER_TICK;
        const int32_t delta = target_md - output_md;
        if (delta > 0) {
            output_md += (delta > step) ? step : delta;
        } else {
            output_md -= ((-delta) > step) ? step : delta;
        }

        servo_output_millideg[i] = output_md;
        servo_output_deg[i] = (int16_t)(output_md / 1000);   /* 整度镜像，仅供观察 */
        servo_write_output(i);
    }
}
