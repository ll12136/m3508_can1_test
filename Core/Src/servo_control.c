#include "servo_control.h"
#include "app_peripherals.h"
#include "stm32f4xx_hal.h"

/*
 * 所有可调的东西（接线/行程 servo_config[]、上电初始角度 servo_boot_deg_*、
 * 每条命令的舵机角度 arm_poses[].servo_deg[]）定义都在 Core/Src/app_config.c。
 * 本文件只保留两部分：
 *   1) 指向「上电初始角度」那三个变量的引用表
 *   2) 驱动逻辑：起振、角度→脉宽换算、平滑输出
 */

/* 上电初始角度 → 第 N 个舵机 的引用表（顺序就是 servo_config[] 的顺序） */
static volatile int16_t *const servo_boot_refs[APP_SERVO_COUNT] = {
    &servo_boot_deg_1, &servo_boot_deg_2, &servo_boot_deg_3,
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
    /* 记下来，方便在 Ozone 里直接盯：它永远在 pulse_min~pulse_max 之间 */
    servo_pulse_us[index] = pulse;
}

void Servo_SetTargetDeg(uint8_t index, int16_t deg)
{
    if (index >= APP_SERVO_COUNT) {
        return;
    }
    const int16_t clamped = clamp_deg(deg, servo_config[index].min_deg,
                                      servo_config[index].max_deg);
    if (clamped != deg) {
        /* 填的角度超出机械安全范围了：削掉，并记一笔，方便在 Ozone 里发现 */
        servo_clamped_count[index]++;
    }
    servo_target_deg[index] = clamped;
}

int16_t Servo_GetTargetDeg(uint8_t index)
{
    return (index < APP_SERVO_COUNT) ? servo_target_deg[index] : 0;
}

bool Servo_AllSettled(void)
{
    for (uint8_t i = 0U; i < APP_SERVO_COUNT; i++) {
        if (servo_output_millideg[i] != (int32_t)servo_target_deg[i] * 1000) {
            return false;
        }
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
    /* 1) 三个舵机的目标角度 / 输出角度都对齐到「上电初始角度」
     *    （同样按机械安全范围限幅，填超了也会记进 servo_clamped_count[]） */
    for (uint8_t i = 0U; i < APP_SERVO_COUNT; i++) {
        const int16_t boot_deg = *servo_boot_refs[i];
        const int16_t clamped = clamp_deg(boot_deg, servo_config[i].min_deg,
                                          servo_config[i].max_deg);
        if (clamped != boot_deg) {
            servo_clamped_count[i]++;
        }
        servo_output_millideg[i] = (int32_t)clamped * 1000;
        servo_output_deg[i] = clamped;
        servo_target_deg[i] = clamped;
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

    /* 4) 把每个舵机的实际脉宽记一份，方便在 Ozone 里直接盯（值不变，只是记录） */
    for (uint8_t i = 0U; i < APP_SERVO_COUNT; i++) {
        servo_write_output(i);
    }
}

void Servo_ControlTick1ms(void)
{
    for (uint8_t i = 0U; i < APP_SERVO_COUNT; i++) {
        /*
         * ⚠ 这里刻意用「线性插值」：角度是 0~max_deg 这条线段上的绝对位置，
         *   直接朝目标直线走，**不做任何 mod 360 / 累加**，所以永远走最短的
         *   那条直线路径，从 150° 回 0° 就是往回走 150°，不可能绕另一圈。
         *   有机械限位的舵机也只能这么走：它的世界里「0~max」是一条线段，
         *   不是圆圈，"绕短边"会撞进机械死区。
         *   全程用千分之一度运算，避免整数除法把步进截断成 0。
         */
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
