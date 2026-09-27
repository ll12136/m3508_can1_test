#include "motor_control.h"
#include "can_port.h"
#include "app_config.h"
#include "stm32f4xx_hal.h"

/* M3508/C620 反馈的单圈编码器分辨率为 8192。 */
#define MOTOR_ENCODER_COUNTS_PER_REV 8192L
/* 位置外环参数：位置误差换算为期望转速，并限制运动和保持阶段的最高转速。
 * 外接减速组换成 14:1 后总减速比 ≈268.84:1，输出轴比原来慢 2.69 倍，
 * 所以最高转速相应提高：1000 转子rpm ≈ 输出轴 3.7rpm ≈ 22°/s。 */
#define MOTOR_MAX_TARGET_RPM         1000.0f
/* 加减速斜率：每个 1 ms 控制周期允许的转速变化量(rpm)，
 * 4.0 即 4000 rpm/s，同时用于斜坡限幅和梯形减速曲线。 */
#define MOTOR_ACCEL_RPM_PER_TICK        4.0f
#define MOTOR_DECEL_RPM_PER_TICK        4.0f
/* ===== 位置外环（角度环）：P + I，输出是期望转速(rpm) =====
 * 必须有积分项：重载/重力下只有 P 的话，只能靠稳态位置误差去换转矩，
 * 表现就是「停不到位 / 太重起不来」。
 * 结构参考 TarsGo MotorController 的串级 PID：角度外环 → 速度内环 → CAN 电流。
 *
 * ⚠ 关键：两个轴的外接减速组不一样（大臂 36行星14:1、小臂 36行星5.2:1），
 *   转子计数 → 输出轴角度的换算系数差了 14/5.2 = 2.69 倍：
 *       大臂 8192 × (3591/187) × 14 / 360 = 6117.7 计数/度
 *       小臂 8192 × (3591/187) × 5.2 / 360 = 2272.3 计数/度
 *   所以位置环的增益、容差、阈值**一律按「输出轴角度」标定**，再用各自的
 *   计数/度换算成计数（见 motor_counts_per_output_deg[] 和 Motor_Init）。
 *   如果照抄同一份「计数」参数，小臂的刚度会只有大臂的 1/2.69，容差却松 2.69 倍，
 *   看起来就像「小臂没有位置环」。
 */
#define MOTOR_POSITION_KP_RPM_PER_OUT_DEG   490.0f   /* 大臂 490/6117.7 ≈ 0.080 rpm/计数
                                                      * 小臂 490/2272.3 ≈ 0.216 rpm/计数 */
#define MOTOR_POSITION_KI_RPM_PER_OUT_DEG     6.0f   /* 同上，按各自计数/度换算 */
#define MOTOR_POSITION_INTEGRAL_LIMIT       200.0f
#define MOTOR_HOLD_MAX_RPM                   30.0f
/* 到位容差：输出轴千分之一度。80 = 0.080°（大臂 489 计数、小臂 182 计数）。
 * 两级减速箱静摩擦和回差都比较大，容差太小会永远判不到到位、卡在 MOVING 里磨。 */
#define MOTOR_POSITION_TOLERANCE_MILLIDEG      80L
#define MOTOR_SETTLE_SPEED_RPM               10.0f
/* 速度内环参数：1 ms 离散 PI，输出单位为 C620 电流命令值。
 * 增益与限流已按「重载机械臂」重新放大：
 * 原来 KP=1.0、限流 2000(≈2.4A) 对重载根本推不动，M3508/C620 额定 20A(16384)。 */
#define MOTOR_KP                      8.0f
#define MOTOR_KI_PER_TICK              0.002f
#define MOTOR_SPEED_FILTER_ALPHA       0.05f
#define MOTOR_CURRENT_LIMIT        8000.0f
#define MOTOR_INTEGRAL_LIMIT       4000.0f
/* 持续旋转模式专用速度环参数：增益比位置环更大，保证能可靠起转。 */
#define MOTOR_SPIN_KP                 10.0f
#define MOTOR_SPIN_KI_PER_TICK         0.005f
/* 静止且离目标较远时短暂提高启动转矩，检测到起转后自动退出补偿。 */
#define MOTOR_STARTUP_MIN_CURRENT       3000.0f
#define MOTOR_STARTUP_MAX_SPEED_RPM        5.0f
#define MOTOR_STARTUP_MIN_ERROR_MILLIDEG   7L   /* 0.007°：大臂 43 计数、小臂 16 计数 */
/* 首次反馈后延时启动，并在反馈超过 100 ms 未更新时停机。 */
#define MOTOR_START_DELAY_MS       5000U
#define MOTOR_FEEDBACK_TIMEOUT_MS   100U

/* Ozone 中直接添加 motor 即可观察两个电机：motor[0]=大臂，motor[1]=小臂。 */
volatile MotorControl motor[MOTOR_COUNT];

/* 每个电机各自一份的一秒统计窗口（仅用于调试观测，不参与闭环计算）。 */
static int32_t speed_sum[MOTOR_COUNT];
static float filtered_speed_sum[MOTOR_COUNT];
static uint16_t speed_samples[MOTOR_COUNT];
static int16_t speed_min[MOTOR_COUNT];
static int16_t speed_max[MOTOR_COUNT];
static int16_t current_min[MOTOR_COUNT];
static int16_t current_max[MOTOR_COUNT];
static float filtered_speed_min[MOTOR_COUNT];
static float filtered_speed_max[MOTOR_COUNT];
static uint16_t previous_encoder[MOTOR_COUNT];

/* ===== 每个轴「转子计数 ↔ 输出轴角度」的换算系数 =====
 * 下标与 motor[] 一致：0 = 大臂(ID1, 36行星14:1)，1 = 小臂(ID2, 36行星5.2:1)。
 * 这两个数只在 app_config.h 里定义一次，arm_system.c 的姿态表也用同一套，
 * 千万不要在别处再抄一份（抄错就会出现「大臂准、小臂差 2.7 倍」这种问题）。
 */
static const int32_t motor_counts_per_output_deg[MOTOR_COUNT] = {
    MOTOR_COUNTS_PER_OUTPUT_DEG,      /* 大臂：6118 计数/度 */
    FOREARM_COUNTS_PER_OUTPUT_DEG,    /* 小臂：2272 计数/度 */
};

/* 由上面的系数在 Motor_Init() 里算出来的「计数制」位置环参数，
 * 这样两个轴的手感（折算到输出轴角度）才是同一套。 */
static float position_kp_rpm_per_count[MOTOR_COUNT];
static float position_ki_rpm_per_count[MOTOR_COUNT];
static int32_t position_tolerance_counts[MOTOR_COUNT];
static int32_t startup_min_error_counts[MOTOR_COUNT];

static float clampf(float value, float minimum, float maximum)
{
    if (value > maximum) {
        return maximum;
    }
    if (value < minimum) {
        return minimum;
    }
    return value;
}

static float absf(float value)
{
    return value < 0.0f ? -value : value;
}

static int32_t absi32(int32_t value)
{
    return value < 0 ? -value : value;
}

/*
 * 整数平方根（逐位逼近法）。用来按剩余距离算“还能刹得住”的最高转速，
 * 这样就不需要 math.h / 链接 libm，不给裸机工程引入额外依赖。
 */
static uint32_t isqrt_u32(uint32_t value)
{
    uint32_t result = 0U;
    uint32_t bit = 1UL << 30;

    while (bit > value) {
        bit >>= 2;
    }
    while (bit != 0U) {
        if (value >= result + bit) {
            value -= result + bit;
            result = (result >> 1) + bit;
        } else {
            result >>= 1;
        }
        bit >>= 2;
    }
    return result;
}

static float slew_speed(float current, float desired)
{
    /*
     * 加速和减速采用不同斜率。接近目标时允许更快减速，降低越过目标后
     * 反向修正的幅度，使机械运动更平顺。
     */
    const bool accelerating = (current == 0.0f) ||
        ((current > 0.0f) == (desired > 0.0f) && absf(desired) > absf(current));
    const float step = accelerating ? MOTOR_ACCEL_RPM_PER_TICK : MOTOR_DECEL_RPM_PER_TICK;

    if (desired > current + step) {
        return current + step;
    }
    if (desired < current - step) {
        return current - step;
    }
    return desired;
}

/* 绝对定位模式：把「编码器值 + 圈数」换算成多圈绝对终点 */
static bool start_configured_position_target(uint8_t index)
{
    volatile MotorControl *m = &motor[index];

    if (!m->position_target_configured || !m->feedback_seen ||
        m->turn_count == 0U || m->target_encoder >= MOTOR_ENCODER_COUNTS_PER_REV) {
        return false;
    }

    /*
     * turn_count 表示沿编码器递增方向第几次到达目标单圈编码器值。
     * 即使启动值恰好等于目标值，turn_count=1 也必须完整转过一圈。
     */
    const int32_t boot_encoder = m->boot_total_counts % MOTOR_ENCODER_COUNTS_PER_REV;
    int32_t first_arrival_counts = (int32_t)m->target_encoder - boot_encoder;
    if (first_arrival_counts <= 0) {
        first_arrival_counts += MOTOR_ENCODER_COUNTS_PER_REV;
    }
    const int32_t offset_counts = first_arrival_counts +
        ((int32_t)m->turn_count - 1L) * MOTOR_ENCODER_COUNTS_PER_REV;

    m->target_offset_counts = offset_counts;
    m->target_total_counts = m->boot_total_counts + offset_counts;
    m->position_target_ready = true;
    m->position_reached = false;
    m->integral_output = 0.0f;
    m->position_integral = 0.0f;
    m->target_rpm = 0.0f;
    m->state = MOTOR_STATE_MOVING;
    return true;
}

void Motor_Init(void)
{
    for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
        /* 按各轴自己的计数/度，把「输出轴角度制」的位置环参数换算成计数。 */
        const float counts_per_deg = (float)motor_counts_per_output_deg[i];
        position_kp_rpm_per_count[i] = MOTOR_POSITION_KP_RPM_PER_OUT_DEG / counts_per_deg;
        position_ki_rpm_per_count[i] = MOTOR_POSITION_KI_RPM_PER_OUT_DEG / counts_per_deg;
        position_tolerance_counts[i] =
            (int32_t)((counts_per_deg * (float)MOTOR_POSITION_TOLERANCE_MILLIDEG) / 1000.0f);
        startup_min_error_counts[i] =
            (int32_t)((counts_per_deg * (float)MOTOR_STARTUP_MIN_ERROR_MILLIDEG) / 1000.0f);

        /* 清除上一次运行残留，并在收到反馈前保持零输出。 */
        motor[i] = (MotorControl){0};
        motor[i].state = MOTOR_STATE_WAIT_FEEDBACK;
        speed_min[i] = INT16_MAX;
        speed_max[i] = INT16_MIN;
        current_min[i] = INT16_MAX;
        current_max[i] = INT16_MIN;
        filtered_speed_min[i] = 32767.0f;
        filtered_speed_max[i] = -32768.0f;
    }
}

bool Motor_SetPositionTarget(uint8_t index, uint16_t target_encoder, uint16_t turn_count)
{
    volatile MotorControl *m = &motor[index];

    /* 参数越界或电机已经执行目标时，不允许中途改写轨迹终点。 */
    if (index >= MOTOR_COUNT || target_encoder >= MOTOR_ENCODER_COUNTS_PER_REV ||
        turn_count == 0U ||
        m->state == MOTOR_STATE_MOVING || m->state == MOTOR_STATE_HOLDING) {
        return false;
    }

    m->target_encoder = target_encoder;
    m->turn_count = turn_count;
    m->position_target_configured = true;
    m->position_target_ready = false;
    m->position_reached = false;

    if (m->state == MOTOR_STATE_READY) {
        return start_configured_position_target(index);
    }
    return true;
}

bool Motor_SetRelativeTarget(uint8_t index, int32_t offset_counts)
{
    if (index >= MOTOR_COUNT || !Motor_CanSetRelativeTarget(index)) {
        return false;
    }
    volatile MotorControl *m = &motor[index];
    m->target_offset_counts = offset_counts;
    /* 目标 = 该电机上电位置 + 偏移，所以姿态是「相对上电」的绝对位置 */
    m->target_total_counts = m->boot_total_counts + offset_counts;
    m->position_target_ready = true;
    m->position_reached = false;
    m->integral_output = 0.0f;
    m->position_integral = 0.0f;
    m->target_rpm = 0.0f;
    m->state = MOTOR_STATE_MOVING;
    return true;
}

bool Motor_CanSetRelativeTarget(uint8_t index)
{
    if (index >= MOTOR_COUNT) {
        return false;
    }
    return motor[index].feedback_seen &&
        (motor[index].state == MOTOR_STATE_READY ||
         motor[index].state == MOTOR_STATE_HOLDING);
}

bool Motor_SetSpinSpeed(uint8_t index, int16_t rpm)
{
    /*
     * 持续单向旋转：rpm 的符号决定方向，绝对值是转子目标转速；
     * rpm==0 表示停止，并停在当前编码器位置。
     */
    if (index >= MOTOR_COUNT || motor[index].state == MOTOR_STATE_FAULT) {
        return false;
    }
    volatile MotorControl *m = &motor[index];

    m->spin_rpm = rpm;
    m->spin_requested = (rpm != 0);
    m->integral_output = 0.0f;
    m->target_rpm = (float)rpm;

    if (!m->feedback_seen) {
        return true;
    }

    if (rpm == 0) {
        /* 停止：把目标设成当前位置再进入保持，避免反向去找零点。 */
        m->target_total_counts = m->total_encoder_counts;
        m->position_target_configured = false;
        m->position_error_counts = 0;
        m->position_reached = true;
        m->state = MOTOR_STATE_HOLDING;
    } else if (m->state == MOTOR_STATE_READY ||
               m->state == MOTOR_STATE_MOVING ||
               m->state == MOTOR_STATE_HOLDING) {
        m->state = MOTOR_STATE_SPIN;
    }
    return true;
}

/* 单个电机的反馈解析（C620 0x201/0x202/... 格式相同）*/
static void motor_on_feedback(uint8_t index, const uint8_t data[8])
{
    volatile MotorControl *m = &motor[index];
    const uint32_t now_ms = HAL_GetTick();
    const uint16_t encoder = (uint16_t)(((uint16_t)data[0] << 8) | data[1]);

    /*
     * 单圈编码器在 8191/0 处回绕。将跨零点的大跳变修正为最短增量，
     * 再累加得到连续的多圈位置 total_encoder_counts。
     */
    if (!m->feedback_seen) {
        previous_encoder[index] = encoder;
        m->total_encoder_counts = encoder;
        m->boot_total_counts = encoder;
    } else {
        int32_t delta = (int32_t)encoder - (int32_t)previous_encoder[index];
        if (delta > MOTOR_ENCODER_COUNTS_PER_REV / 2L) {
            delta -= MOTOR_ENCODER_COUNTS_PER_REV;
        } else if (delta < -MOTOR_ENCODER_COUNTS_PER_REV / 2L) {
            delta += MOTOR_ENCODER_COUNTS_PER_REV;
        }
        m->total_encoder_counts += delta;
        previous_encoder[index] = encoder;
    }
    m->encoder = encoder;
    m->speed_rpm = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
    /* 一阶低通抑制速度反馈噪声，位置环和速度环使用滤波后的速度判稳。 */
    if (!m->feedback_seen) {
        m->filtered_speed_rpm = (float)m->speed_rpm;
    } else {
        m->filtered_speed_rpm += MOTOR_SPEED_FILTER_ALPHA *
            ((float)m->speed_rpm - m->filtered_speed_rpm);
    }
    m->measured_current = (int16_t)(((uint16_t)data[4] << 8) | data[5]);
    m->temperature = data[6];
    m->last_feedback_ms = now_ms;
    m->feedback_count++;

    /* 汇总最近约一秒的速度和电流范围，供 Ozone 判断振荡与限幅。 */
    if (m->speed_rpm < speed_min[index]) speed_min[index] = m->speed_rpm;
    if (m->speed_rpm > speed_max[index]) speed_max[index] = m->speed_rpm;
    if (m->command_current < current_min[index]) current_min[index] = m->command_current;
    if (m->command_current > current_max[index]) current_max[index] = m->command_current;
    if (m->filtered_speed_rpm < filtered_speed_min[index]) {
        filtered_speed_min[index] = m->filtered_speed_rpm;
    }
    if (m->filtered_speed_rpm > filtered_speed_max[index]) {
        filtered_speed_max[index] = m->filtered_speed_rpm;
    }
    speed_sum[index] += m->speed_rpm;
    filtered_speed_sum[index] += m->filtered_speed_rpm;
    speed_samples[index]++;
    if (speed_samples[index] >= 1000U) {
        m->speed_min_1s = speed_min[index];
        m->speed_max_1s = speed_max[index];
        m->speed_avg_1s = (int16_t)(speed_sum[index] / (int32_t)speed_samples[index]);
        m->filtered_speed_min_1s = (int16_t)filtered_speed_min[index];
        m->filtered_speed_max_1s = (int16_t)filtered_speed_max[index];
        m->filtered_speed_avg_1s = (int16_t)(filtered_speed_sum[index] /
            (float)speed_samples[index]);
        m->current_min_1s = current_min[index];
        m->current_max_1s = current_max[index];
        m->stats_windows++;
        speed_sum[index] = 0;
        filtered_speed_sum[index] = 0.0f;
        speed_samples[index] = 0;
        speed_min[index] = INT16_MAX;
        speed_max[index] = INT16_MIN;
        current_min[index] = INT16_MAX;
        current_max[index] = INT16_MIN;
        filtered_speed_min[index] = 32767.0f;
        filtered_speed_max[index] = -32768.0f;
    }

    /* 首帧有效反馈只启动 5 秒倒计时，此时仍发送零电流。 */
    if (!m->feedback_seen && m->state != MOTOR_STATE_FAULT) {
        m->feedback_seen = true;
        m->can_link_established = true;
        m->tx_error = false;
        m->target_rpm = 0.0f;
        m->integral_output = 0.0f;
        m->command_current = 0;
        m->position_target_ready = false;
        m->position_reached = false;
        m->start_delay_ms = now_ms;
        m->state = MOTOR_STATE_WAIT_DELAY;
    }
}

void Motor_OnCanFeedback(uint32_t id, const uint8_t data[8])
{
    if (data == NULL) {
        return;
    }
    for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
        if (id == (uint32_t)(MOTOR_FEEDBACK_ID_BASE + i * MOTOR_FEEDBACK_ID_STEP)) {
            motor_on_feedback(i, data);
            return;
        }
    }
    /* 其他电调 ID 的反馈忽略 */
}

/* 单个电机的 1ms 状态机；返回 true 表示本周期需要下发 CAN 电流帧 */
static bool motor_tick(uint8_t index)
{
    volatile MotorControl *m = &motor[index];
    const uint32_t now_ms = HAL_GetTick();
    bool should_transmit = false;

    /* 没有反馈绝不启动；运行中反馈超时则清零控制量并进入故障态。 */
    if (!m->feedback_seen) {
        m->command_current = 0;
        if (m->state != MOTOR_STATE_FAULT) {
            m->state = MOTOR_STATE_WAIT_FEEDBACK;
        }
        /*
         * 电调尚未上电时不主动发帧，避免无人 ACK 导致 Bus-Off。总线一旦
         * 收到过有效反馈，等待和故障状态就持续用零帧覆盖旧命令。
         */
        should_transmit = m->can_link_established;
    } else if ((uint32_t)(now_ms - m->last_feedback_ms) > MOTOR_FEEDBACK_TIMEOUT_MS) {
        /* 该电机反馈超时：只清零自己并置故障，另一个电机不受影响 */
        m->feedback_seen = false;
        m->command_current = 0;
        m->integral_output = 0.0f;
        m->target_rpm = 0.0f;
        m->state = MOTOR_STATE_FAULT;
        should_transmit = true;   /* 让本帧把它的电流清零发出去 */
    } else if (m->state == MOTOR_STATE_WAIT_DELAY) {
        m->command_current = 0;
        should_transmit = true;
        if ((uint32_t)(now_ms - m->start_delay_ms) >= MOTOR_START_DELAY_MS) {
            m->state = MOTOR_STATE_READY;
            if (m->spin_requested) {
                m->state = MOTOR_STATE_SPIN;
            } else if (m->position_target_configured) {
                (void)start_configured_position_target(index);
            } else {
                m->position_reached = true;
            }
        }
    } else if (m->state == MOTOR_STATE_SPIN) {
        /*
         * 持续单向旋转：跳过位置环，直接给速度内环一个恒定目标转速。
         * 用比位置环大得多的速度环增益，比例项本身就能提供足够的起步转矩。
         */
        m->target_rpm = (float)m->spin_rpm;
        const float spin_error = m->target_rpm - m->filtered_speed_rpm;
        m->integral_output = clampf(
            m->integral_output + MOTOR_SPIN_KI_PER_TICK * spin_error,
            -MOTOR_INTEGRAL_LIMIT,
            MOTOR_INTEGRAL_LIMIT);
        const float spin_output = clampf(
            MOTOR_SPIN_KP * spin_error + m->integral_output,
            -MOTOR_CURRENT_LIMIT,
            MOTOR_CURRENT_LIMIT);
        m->command_current = (int16_t)spin_output;
        should_transmit = true;
    } else if (m->state == MOTOR_STATE_MOVING || m->state == MOTOR_STATE_HOLDING) {
        m->position_error_counts = m->target_total_counts - m->total_encoder_counts;

        /*
         * ===== 位置外环：P + I（对应 TarsGo 串级 PID 的外环）=====
         * 输出是期望转速。积分项负责把「托住负载 / 消除稳态误差」所需的
         * 转速命令累积出来；重载下不会再停在离目标很远的地方。
         */
        m->position_integral = clampf(
            m->position_integral + position_ki_rpm_per_count[index] *
                (float)m->position_error_counts,
            -MOTOR_POSITION_INTEGRAL_LIMIT,
            MOTOR_POSITION_INTEGRAL_LIMIT);
        float desired_rpm = position_kp_rpm_per_count[index] *
            (float)m->position_error_counts + m->position_integral;

        /*
         * “只允许正向”的守卫只对绝对定位（Motor_SetPositionTarget）有效：
         * 它是沿编码器递增方向找目标，第一次到达或越过就该停下。
         * 相对移动（Motor_SetRelativeTarget，可正可负）绝不能套这个守卫，
         * 否则负向目标会因为误差为负被立刻判成“已到位”，卡在 30 rpm 的
         * 保持转速上硬顶负载 —— 表现就是只啸叫、不动作。
         */
        if (m->state == MOTOR_STATE_MOVING && m->position_target_configured &&
            m->position_error_counts <= 0L) {
            m->state = MOTOR_STATE_HOLDING;
            m->position_reached = true;
            m->integral_output = 0.0f;
            desired_rpm = 0.0f;
        }

        float speed_limit = (m->state == MOTOR_STATE_HOLDING) ?
            MOTOR_HOLD_MAX_RPM : MOTOR_MAX_TARGET_RPM;

        /*
         * ===== 加减速（梯形速度曲线）=====
         * 运动段按剩余距离限制最高转速：v ≤ sqrt(2·a·d)。
         * 距离远时全速跑，接近目标时自动按 √d 降速，保证一定刹得住，
         * 于是整段动作是「匀加速 → 匀速 → 匀减速 → 停」，不会冲过头再回退。
         */
        if (m->state == MOTOR_STATE_MOVING) {
            const float decel_rpm_per_s = MOTOR_DECEL_RPM_PER_TICK * 1000.0f;
            const float remaining_rev = (float)absi32(m->position_error_counts) /
                (float)MOTOR_ENCODER_COUNTS_PER_REV;
            /* 系数 120 = 2×60：减速度用 rpm/s、距离用圈，算出来就是 rpm。 */
            const float stop_speed_sq = 120.0f * decel_rpm_per_s * remaining_rev;
            /* 只有“刹得住的速度”低于当前限速时才需要限制，顺便避免开方溢出。 */
            if (stop_speed_sq < (MOTOR_MAX_TARGET_RPM * MOTOR_MAX_TARGET_RPM)) {
                const float stop_speed = (float)isqrt_u32((uint32_t)stop_speed_sq);
                if (stop_speed < speed_limit) {
                    speed_limit = stop_speed;
                }
            }
        }

        desired_rpm = clampf(desired_rpm, -speed_limit, speed_limit);
        m->target_rpm = slew_speed(m->target_rpm, desired_rpm);

        /*
         * 位置和速度同时进入容差才算到位，随后切换到低速限幅的保持状态。
         * 注意：这里故意不清零 PI 积分，否则重载会在“到位”的瞬间失去保持
         * 转矩而往下坠，然后再也回不来。
         */
        if (m->state == MOTOR_STATE_MOVING &&
            absi32(m->position_error_counts) <= position_tolerance_counts[index] &&
            absf(m->filtered_speed_rpm) <= MOTOR_SETTLE_SPEED_RPM) {
            m->state = MOTOR_STATE_HOLDING;
            m->position_reached = true;
        }

        /*
         * 速度 PI 内环带积分限幅和总输出限幅，避免积分饱和及首次测试电流过大。
         */
        const float error = m->target_rpm - m->filtered_speed_rpm;
        m->integral_output = clampf(
            m->integral_output + MOTOR_KI_PER_TICK * error,
            -MOTOR_INTEGRAL_LIMIT,
            MOTOR_INTEGRAL_LIMIT);
        float output = clampf(
            MOTOR_KP * error + m->integral_output,
            -MOTOR_CURRENT_LIMIT,
            MOTOR_CURRENT_LIMIT);

        /* 起步补偿：静止且离目标还远时，给一个方向正确的最小转矩克服静摩擦。 */
        if (m->state == MOTOR_STATE_MOVING &&
            absi32(m->position_error_counts) > startup_min_error_counts[index] &&
            absf(m->filtered_speed_rpm) <= MOTOR_STARTUP_MAX_SPEED_RPM &&
            absf(output) < MOTOR_STARTUP_MIN_CURRENT) {
            output = (m->position_error_counts > 0) ? MOTOR_STARTUP_MIN_CURRENT
                                                    : -MOTOR_STARTUP_MIN_CURRENT;
        }
        m->command_current = (int16_t)output;
        should_transmit = true;
    } else {
        m->command_current = 0;
    }

    return should_transmit;
}

void Motor_ControlTick1ms(void)
{
    bool should_transmit = false;

    for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
        if (motor_tick(i)) {
            should_transmit = true;
        }
    }
    if (!should_transmit) {
        return;
    }

    /* 一帧 0x200 同时下发两个电机的电流 */
    if (!CAN_SendMotorCurrent(motor[MOTOR_INDEX_ARM].command_current,
                              motor[MOTOR_INDEX_FOREARM].command_current)) {
        for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
            motor[i].tx_error = true;
            motor[i].command_current = 0;
            motor[i].integral_output = 0.0f;
            motor[i].target_rpm = 0.0f;
            motor[i].state = MOTOR_STATE_FAULT;
        }
    }
}

void Motor_Stop(void)
{
    /* 软件状态先归零；总线仍在线时再主动覆盖电调中的上一帧命令。 */
    const bool bus_was_online = Motor_AnyLinkEstablished();
    for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
        motor[i].feedback_seen = false;
        motor[i].command_current = 0;
        motor[i].integral_output = 0.0f;
        motor[i].target_rpm = 0.0f;
        motor[i].state = MOTOR_STATE_FAULT;
    }
    CAN_AbortPendingMotorCommands();
    if (bus_was_online) {
        (void)CAN_SendMotorCurrent(0, 0);
    }
}

void Motor_OnCanError(uint32_t error_code)
{
    for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
        motor[i].can_error_code = error_code;
        motor[i].can_error_count++;
        if (!motor[i].can_link_established) {
            motor[i].can_error_before_feedback_count++;
        }
    }
    if (!Motor_AnyLinkEstablished()) {
        return;
    }
    for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
        motor[i].tx_error = true;
    }
    Motor_Stop();
}

bool Motor_AnyFault(void)
{
    for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
        if (motor[i].state == MOTOR_STATE_FAULT) {
            return true;
        }
    }
    return false;
}

bool Motor_AnyLinkEstablished(void)
{
    for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
        if (motor[i].can_link_established) {
            return true;
        }
    }
    return false;
}
