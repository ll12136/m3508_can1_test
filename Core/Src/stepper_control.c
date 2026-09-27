#include "stepper_control.h"
#include "app_config.h"
#include "app_peripherals.h"
#include "main.h"

/* ===== X42S 自由协议常量（手册 5.1 / 5.3 / 5.5）===== */
#define X42_ADDR                0x01U
#define X42_CHECKSUM            0x6BU
#define X42_CMD_READ_POS        0x36U   /* 读实时位置：回复 Addr+36+符号+4B位置+6B = 8 字节 */
#define X42_CMD_READ_STATUS     0x3AU   /* 读状态标志：回复 Addr+3A+标志+6B = 4 字节 */
#define X42_CMD_MOVE_TRAPEZOID  0xFDU   /* X 固件：梯形曲线加减速位置模式，16 字节 */

#define X42_QUERY_INTERVAL_MS    50U
#define X42_REPLY_TIMEOUT_MS    300U
#define X42_MOVE_TIMEOUT_MS    8000U
/* 到位窗口：电机侧 0.1°，20 即 2.0°（经 14:1 后输出轴约 0.14°）*/
#define X42_POSITION_WINDOW_TENTHS 20L

/* ===== 小臂运动参数（手册 5.3.10，按需要调）=====
 * 都是电机侧的量；因为有 14:1 减速组，输出轴速度 = 电机速度 / 14。 */
#define X42_MOVE_SPEED_TENTH_RPM 2000U  /* 最大速度 200.0 RPM */
#define X42_MOVE_ACCEL_RPM_S      800U  /* 加速加速度 800 RPM/S */
#define X42_MOVE_DECEL_RPM_S      800U  /* 减速加速度 800 RPM/S */

#define X42_MOVE_MODE_RELATIVE_NOW 0x02U  /* 运动模式 02：相对当前实时位置 */

volatile StepperControl stepper;

static uint32_t last_query_ms;
static uint32_t move_start_ms;
static bool query_position = true;
static uint8_t rx_frame[8];
static uint8_t rx_length;
static uint8_t rx_expected;

static int32_t abs_i32(int32_t value)
{
    return value < 0 ? -value : value;
}

/* 下发 0xFD 位置命令：相对当前位置移动 delta（电机侧 0.1°，带符号）*/
static void x42_send_move(int32_t delta_tenths_deg)
{
    uint8_t frame[16];
    const uint8_t direction = (delta_tenths_deg < 0) ? 0x01U : 0x00U; /* 00=CW 正 / 01=CCW 负 */
    const uint32_t magnitude = (uint32_t)abs_i32(delta_tenths_deg);

    frame[0]  = X42_ADDR;
    frame[1]  = X42_CMD_MOVE_TRAPEZOID;
    frame[2]  = direction;
    frame[3]  = (uint8_t)(X42_MOVE_ACCEL_RPM_S >> 8);   /* 加速加速度，大端 */
    frame[4]  = (uint8_t)(X42_MOVE_ACCEL_RPM_S);
    frame[5]  = (uint8_t)(X42_MOVE_DECEL_RPM_S >> 8);   /* 减速加速度，大端 */
    frame[6]  = (uint8_t)(X42_MOVE_DECEL_RPM_S);
    frame[7]  = (uint8_t)(X42_MOVE_SPEED_TENTH_RPM >> 8); /* 最大速度(0.1RPM)，大端 */
    frame[8]  = (uint8_t)(X42_MOVE_SPEED_TENTH_RPM);
    frame[9]  = (uint8_t)(magnitude >> 24);             /* 位置角度(0.1°)，大端 4 字节 */
    frame[10] = (uint8_t)(magnitude >> 16);
    frame[11] = (uint8_t)(magnitude >> 8);
    frame[12] = (uint8_t)(magnitude);
    frame[13] = X42_MOVE_MODE_RELATIVE_NOW;             /* 运动模式：相对当前实时位置 */
    frame[14] = 0x00U;                                  /* 同步标志：立即执行 */
    frame[15] = X42_CHECKSUM;

    (void)HAL_UART_Transmit_IT(X42_UART_HANDLE, frame, sizeof(frame));
}

void Stepper_Init(void)
{
    stepper = (StepperControl){0};
    stepper.state = STEPPER_IDLE;
    stepper.position_reached = true;
    /* 改用 UART 位置命令后不再需要 X42 的 EN/DIR/STP 三根线，
     * 这里也就不再动那些引脚（gpio.c 仍按输出初始化，悬空无影响）。 */
}

bool Stepper_BaselineReady(void)
{
    return stepper.position_feedback_seen && stepper.status_feedback_seen;
}

bool Stepper_CanMove(void)
{
    return stepper.state == STEPPER_IDLE && Stepper_BaselineReady();
}

bool Stepper_MoveToRelative(int32_t offset_tenths_deg)
{
    if (!Stepper_CanMove()) {
        stepper.move_rejected_count++;
        return false;
    }

    /* 目标 = 上电位置 + 偏移，单位都是电机侧 0.1° */
    stepper.target_position_tenths_deg = stepper.boot_position_tenths_deg + offset_tenths_deg;
    const int32_t delta = stepper.target_position_tenths_deg - stepper.reported_position_tenths_deg;
    stepper.position_error_tenths = delta;
    stepper.position_reached = false;

    if (delta == 0) {
        stepper.position_reached = true;
        return true;
    }

    x42_send_move(delta);
    stepper.state = STEPPER_MOVING;
    stepper.move_count++;
    move_start_ms = HAL_GetTick();
    return true;
}

void Stepper_ControlTick1ms(void)
{
    const uint32_t now = HAL_GetTick();

    /* 交替查询实时位置(0x36) 和 状态标志(0x3A)，各 50ms 一次 */
    if ((uint32_t)(now - last_query_ms) >= X42_QUERY_INTERVAL_MS) {
        static uint8_t query[3];
        last_query_ms = now;
        const bool sending_position_query = query_position;
        query[0] = X42_ADDR;
        query[1] = sending_position_query ? X42_CMD_READ_POS : X42_CMD_READ_STATUS;
        query[2] = X42_CHECKSUM;

        const HAL_StatusTypeDef tx_status = HAL_UART_Transmit_IT(X42_UART_HANDLE, query, sizeof(query));
        if (tx_status == HAL_OK) {
            query_position = !query_position;
            if (stepper.query_count == 0U) {
                stepper.first_query_ms = now;
            }
            stepper.query_count++;
            if (sending_position_query) {
                stepper.position_query_count++;
            } else {
                stepper.status_query_count++;
            }
        } else if (tx_status == HAL_BUSY) {
            stepper.query_busy_count++;
        } else {
            stepper.query_error_count++;
        }
    }

    /* 通讯健康：两类反馈都建立过之后，任一类超时即判故障 */
    const bool baseline_ready = Stepper_BaselineReady();
    const bool position_missing = baseline_ready &&
        (uint32_t)(now - stepper.last_position_reply_ms) > X42_REPLY_TIMEOUT_MS;
    const bool status_missing = baseline_ready &&
        (uint32_t)(now - stepper.last_status_reply_ms) > X42_REPLY_TIMEOUT_MS;
    stepper.communication_ok = baseline_ready && !position_missing && !status_missing;
    if (baseline_ready && (position_missing || status_missing)) {
        Stepper_FaultStop();
        return;
    }

    /* 运动到位判定：X42 的位置到达标志(Prf_TF) 置位，或位置误差进入窗口 */
    if (stepper.state == STEPPER_MOVING) {
        stepper.position_error_tenths =
            stepper.target_position_tenths_deg - stepper.reported_position_tenths_deg;
        if (stepper.driver_position_reached ||
            abs_i32(stepper.position_error_tenths) <= X42_POSITION_WINDOW_TENTHS) {
            stepper.state = STEPPER_IDLE;
            stepper.position_reached = true;
        } else if ((uint32_t)(now - move_start_ms) > X42_MOVE_TIMEOUT_MS) {
            stepper.move_timeout_count++;
            Stepper_FaultStop();
        }
    }
}

void Stepper_Stop(void)
{
    stepper.state = STEPPER_IDLE;
    stepper.position_reached = false;
}

void Stepper_FaultStop(void)
{
    stepper.state = STEPPER_FAULT;
}

void Stepper_OnPulse(void)
{
    /* 已改用 UART 位置命令，STEP 脉冲方式废弃，这里保留空实现 */
}

void Stepper_OnUartByte(uint8_t byte)
{
    if (rx_length == 0U) {
        if (byte == X42_ADDR) {
            rx_frame[rx_length++] = byte;
        }
        return;
    }
    rx_frame[rx_length++] = byte;
    if (rx_length == 2U) {
        rx_expected = (rx_frame[1] == X42_CMD_READ_POS) ? 8U :
                      ((rx_frame[1] == X42_CMD_READ_STATUS) ? 4U : 0U);
        if (rx_expected == 0U) {
            rx_length = 0U;
        }
        return;
    }
    if (rx_length < rx_expected) {
        return;
    }
    if (rx_frame[rx_expected - 1U] == X42_CHECKSUM) {
        const uint32_t now = HAL_GetTick();
        if (rx_frame[1] == X42_CMD_READ_POS) {
            /* Addr + 36 + 符号 + 位置(4B,大端) + 6B，单位 0.1°（X 固件）*/
            const uint32_t magnitude = ((uint32_t)rx_frame[3] << 24) |
                                       ((uint32_t)rx_frame[4] << 16) |
                                       ((uint32_t)rx_frame[5] << 8) |
                                       (uint32_t)rx_frame[6];
            const int32_t signed_magnitude =
                (rx_frame[2] == 0x01U) ? -(int32_t)magnitude : (int32_t)magnitude;
            stepper.reported_position_tenths_deg =
                (int32_t)X42_FEEDBACK_SIGN * signed_magnitude;
            if (!stepper.position_feedback_seen) {
                stepper.boot_position_tenths_deg = stepper.reported_position_tenths_deg;
                stepper.position_feedback_seen = true;
            }
            stepper.relative_position_tenths_deg =
                stepper.reported_position_tenths_deg - stepper.boot_position_tenths_deg;
            stepper.last_position_reply_ms = now;
            stepper.position_reply_count++;
        } else if (rx_frame[1] == X42_CMD_READ_STATUS) {
            /* Addr + 3A + 状态标志 + 6B（手册 5.5.15）*/
            stepper.status_flags = rx_frame[2];
            stepper.enabled = (rx_frame[2] & 0x01U) != 0U;                 /* Ens_TF */
            stepper.driver_position_reached = (rx_frame[2] & 0x02U) != 0U; /* Prf_TF */
            stepper.stalled = (rx_frame[2] & 0x04U) != 0U;                 /* Cgi_TF */
            stepper.stall_protected = (rx_frame[2] & 0x08U) != 0U;         /* Cgp_TF */
            stepper.power_off = (rx_frame[2] & 0x80U) != 0U;               /* Oac_TF */
            stepper.status_feedback_seen = true;
            stepper.last_status_reply_ms = now;
            stepper.status_reply_count++;
            if (stepper.stalled || stepper.stall_protected || stepper.power_off) {
                stepper.state = STEPPER_FAULT;
            }
        }
        stepper.last_reply_ms = now;
        stepper.reply_count++;
        stepper.communication_ok = Stepper_BaselineReady();
    }
    rx_length = 0U;
}
