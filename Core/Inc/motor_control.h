#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

/*
 * 双 M3508 控制（都在 CAN1 上，用 C620 控制帧 0x200 的字节位置区分）：
 *   索引 0 = 大臂（电调 ID 1，反馈 0x201）
 *   索引 1 = 小臂（电调 ID 2，反馈 0x202）
 * 一帧 0x200 同时带两个电机的电流命令：DATA[0..1]=ID1，DATA[2..3]=ID2。
 */

#define MOTOR_COUNT          2U
#define MOTOR_INDEX_ARM      0U   /* 大臂 */
#define MOTOR_INDEX_FOREARM  1U   /* 小臂 */

typedef enum {
    /* 状态机保证未收到反馈、启动延时和故障期间都不会输出运动电流。 */
    MOTOR_STATE_BOOT = 0,
    MOTOR_STATE_WAIT_FEEDBACK,
    MOTOR_STATE_WAIT_DELAY,
    MOTOR_STATE_READY,
    MOTOR_STATE_SPIN,       /* 持续单向旋转：只跑速度内环，不做位置控制 */
    MOTOR_STATE_MOVING,
    MOTOR_STATE_HOLDING,
    MOTOR_STATE_FAULT
} MotorState;

typedef struct {
    /* 以下成员声明为 volatile，便于中断与主循环共享，也方便 Ozone 实时观察。 */
    volatile MotorState state;
    volatile bool feedback_seen;
    volatile bool can_link_established;
    volatile bool tx_error;
    volatile uint32_t can_error_code;
    volatile uint32_t can_error_count;
    volatile uint32_t can_error_before_feedback_count;
    volatile uint16_t encoder;
    volatile int16_t speed_rpm;
    volatile float filtered_speed_rpm;
    volatile int16_t measured_current;
    volatile uint8_t temperature;
    volatile int16_t command_current;
    volatile float target_rpm;
    volatile float integral_output;
    volatile float position_integral;       /* 位置环(角度环)积分项，输出为期望转速rpm */
    volatile uint16_t target_encoder;       /* 目标单圈编码器值：0~8191。 */
    volatile uint16_t turn_count;           /* 正方向第几次到达目标值。 */
    volatile bool position_target_configured;
    volatile bool spin_requested;           /* 是否要求持续单向旋转。 */
    volatile int16_t spin_rpm;              /* 持续旋转目标转速(rpm)，符号决定方向。 */
    volatile int32_t total_encoder_counts;
    volatile int32_t target_total_counts;
    volatile int32_t boot_total_counts;
    volatile int32_t target_offset_counts;
    volatile int32_t position_error_counts;
    volatile bool position_target_ready;
    volatile bool position_reached;
    volatile uint32_t last_feedback_ms;
    volatile uint32_t start_delay_ms;
    volatile uint32_t feedback_count;
    volatile uint32_t tx_busy_count;
    volatile int16_t speed_min_1s;
    volatile int16_t speed_max_1s;
    volatile int16_t speed_avg_1s;
    volatile int16_t filtered_speed_min_1s;
    volatile int16_t filtered_speed_max_1s;
    volatile int16_t filtered_speed_avg_1s;
    volatile int16_t current_min_1s;
    volatile int16_t current_max_1s;
    volatile uint32_t stats_windows;
} MotorControl;

/* Ozone 里添加 motor 即可看到两个电机的完整状态：motor[0]=大臂, motor[1]=小臂 */
extern volatile MotorControl motor[MOTOR_COUNT];

/* 初始化两个电机（并复位内部统计） */
void Motor_Init(void);
/* 设置上电自动目标：沿编码器递增方向第 turn_count 次到达 target_encoder。 */
bool Motor_SetPositionTarget(uint8_t index, uint16_t target_encoder, uint16_t turn_count);
/* 相对「该电机上电位置」的位置目标（可正可负） */
bool Motor_SetRelativeTarget(uint8_t index, int32_t offset_counts);
bool Motor_CanSetRelativeTarget(uint8_t index);
/* 持续单向旋转：rpm>0 一个方向，rpm<0 反方向，rpm==0 停在当前位置。 */
bool Motor_SetSpinSpeed(uint8_t index, int16_t rpm);
/* 就地在当前位置停住并保持（把目标改成当前编码器位置）。任务超时保护用。 */
void Motor_HoldCurrentPosition(uint8_t index);
/* 由 CAN 接收中断调用，按反馈 ID 分发到对应电机 */
void Motor_OnCanFeedback(uint32_t id, const uint8_t data[8]);
/* 每 1 ms 调用一次：跑两个电机的状态机，然后用一帧 0x200 同时下发两个电流 */
void Motor_ControlTick1ms(void);
/* 两个电机都清零并进入故障态 */
void Motor_Stop(void);
void Motor_OnCanError(uint32_t error_code);
/* 任一电机故障 / 任一电机链路已建立（供上层判断） */
bool Motor_AnyFault(void);
bool Motor_AnyLinkEstablished(void);

#endif
