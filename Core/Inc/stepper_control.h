#ifndef STEPPER_CONTROL_H
#define STEPPER_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

/*
 * 小臂 X42S 闭环步进控制（UART 位置命令方式）
 *
 * 用 X42S 自由协议的功能码 0xFD（梯形曲线加减速位置模式，X 固件，手册 5.3.10）
 * 下发位置命令，电机自己完成梯形加减速和闭环定位；位置/状态用 0x36、0x3A 查询。
 * 不再使用 STEP/DIR/EN 脉冲方式（脉冲计数易丢步，且 500Hz 上限太慢）。
 *
 * ===== 单位约定 =====
 * 本模块所有“位置”都是 **电机侧 0.1°**（手册 5.3.x / 5.5.13），
 * 例如 140 表示 14.0°。小臂输出轴角度要乘上减速比 14 再乘 10，
 * 换算宏见 Core/Inc/app_config.h 的 ARM_FOREARM_TENTHS_FROM_DEG()。
 */

typedef enum {
    STEPPER_IDLE = 0,
    STEPPER_MOVING,
    STEPPER_FAULT
} StepperState;

typedef struct {
    volatile StepperState state;

    /* --- 位置（单位：电机侧 0.1°）--- */
    volatile int32_t reported_position_tenths_deg;   /* 电机实时位置（0x36）*/
    volatile int32_t boot_position_tenths_deg;       /* 上电时的位置，姿态基准 */
    volatile int32_t relative_position_tenths_deg;   /* 相对上电位置 */
    volatile int32_t target_position_tenths_deg;     /* 本次目标位置 */
    volatile int32_t position_error_tenths;          /* 目标 - 当前 */

    /* --- 状态标志（0x3A，手册 5.5.15）--- */
    volatile uint8_t status_flags;
    volatile bool enabled;                 /* bit0 Ens_TF  使能 */
    volatile bool driver_position_reached; /* bit1 Prf_TF  到位 */
    volatile bool stalled;                 /* bit2 Cgi_TF  堵转 */
    volatile bool stall_protected;         /* bit3 Cgp_TF  堵转保护 */
    volatile bool power_off;               /* bit7 Oac_TF  掉电 */

    volatile bool position_reached;        /* 上位机视角的“到位” */
    volatile bool position_feedback_seen;
    volatile bool status_feedback_seen;
    volatile bool communication_ok;

    /* --- 统计/诊断（供 Ozone 观察）--- */
    volatile uint32_t last_reply_ms;
    volatile uint32_t last_position_reply_ms;
    volatile uint32_t last_status_reply_ms;
    volatile uint32_t reply_count;
    volatile uint32_t position_reply_count;
    volatile uint32_t status_reply_count;
    volatile uint32_t query_count;
    volatile uint32_t position_query_count;
    volatile uint32_t status_query_count;
    volatile uint32_t query_busy_count;
    volatile uint32_t query_error_count;
    volatile uint32_t first_query_ms;
    volatile uint32_t move_count;            /* 下发过的位置命令数 */
    volatile uint32_t move_timeout_count;    /* 运动超时次数 */
    volatile uint32_t move_rejected_count;    /* 因未就绪被拒绝的次数 */
} StepperControl;

extern volatile StepperControl stepper;

void Stepper_Init(void);
/* 相对「上电位置」移动，参数是电机侧 0.1°（已含减速比换算）。 */
bool Stepper_MoveToRelative(int32_t offset_tenths_deg);
bool Stepper_CanMove(void);
bool Stepper_BaselineReady(void);
void Stepper_ControlTick1ms(void);
void Stepper_Stop(void);
void Stepper_FaultStop(void);
/* X42 串口收到的字节（由 USART 接收中断回调喂进来）*/
void Stepper_OnUartByte(uint8_t byte);
/* 保留的空实现：改用 UART 位置命令后不再用 STEP 脉冲 */
void Stepper_OnPulse(void);

#endif
