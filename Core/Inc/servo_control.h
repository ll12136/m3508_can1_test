#ifndef SERVO_CONTROL_H
#define SERVO_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

#include "app_config.h"

/*
 * C 板 7 路 PWM 舵机接口驱动（标准航模舵机，50Hz，0.5~2.5ms 脉宽）。
 * 引脚对应关系见 app_config.h 的说明。
 *
 * 设计上分三层，互不耦合：
 *   1. servo_config[]   接线与行程标定（哪个舵机接在哪一路上、脉宽范围）
 *   2. servo_target_deg[] / servo_output_deg[]   运行状态，Ozone 可直接看/改
 *   3. servo_actions[][] 命令动作表，一行 = 一条串口命令
 * 换接线只改第 1 层，改动作角度只改第 3 层，驱动代码不用动。
 */

/* C 板 7 路 PWM 输出通道（下标即硬件顺序，别改顺序） */
typedef enum {
    SERVO_CH_TIM1_CH1 = 0,   /* PE9  */
    SERVO_CH_TIM1_CH2,       /* PE11 */
    SERVO_CH_TIM1_CH3,       /* PE13 */
    SERVO_CH_TIM1_CH4,       /* PE14 */
    SERVO_CH_TIM8_CH1,       /* PC6  */
    SERVO_CH_TIM8_CH2,       /* PI6  */
    SERVO_CH_TIM8_CH3,       /* PI7  */
    SERVO_CH_COUNT
} ServoChannel;

/* 一个舵机的接线与行程标定 */
typedef struct {
    uint8_t channel;         /* 接在哪一路 PWM 上：SERVO_CH_xxx */
    int16_t min_deg;         /* 机械行程下限（度） */
    int16_t max_deg;         /* 机械行程上限（度） */
    int16_t pulse_min_us;    /* min_deg 对应的脉宽（微秒） */
    int16_t pulse_max_us;    /* max_deg 对应的脉宽（微秒） */
} ServoConfig;

/* ⚠ 接线表：实际接了哪几路 PWM 就改这里（下标 0/1/2 = 第 1/2/3 个舵机）。
 * 每项 { 通道, 下限角度, 上限角度, 下限脉宽us, 上限脉宽us } */
extern volatile ServoConfig servo_config[APP_SERVO_COUNT];

/* 运行状态（单位：度），Ozone 可直接观察：
 *   servo_target_deg[] 是「指令角度」，改它 = 立刻改变目标（舵机会平滑过去）
 *   servo_output_deg[] 是平滑后的整度镜像（只读用，真正的内部状态是千分之一度） */
extern volatile int16_t servo_target_deg[APP_SERVO_COUNT];
extern volatile int16_t servo_output_deg[APP_SERVO_COUNT];

/*
 * ===== 上电初始角度 =====
 * 上电、还没收到任何串口命令之前，三个舵机各自就停在这三个角度上（单位：度）。
 * 三个独立的具名变量，Ozone 里按名字直接改，改完重新上电/复位生效。
 * 默认 90°（180° 舵机的中位，对应 1.5ms 脉宽）。
 *
 * 注意：起振时第一个脉宽就已经是初始角度，不会先跑到中位再拐过去。
 */
extern volatile int16_t servo_boot_deg_1;
extern volatile int16_t servo_boot_deg_2;
extern volatile int16_t servo_boot_deg_3;

/*
 * ===== 命令动作表 =====
 * 命令号 = SERVO_ACTION_FIRST_COMMAND + 序号。
 * 每条命令要「三个舵机各自转到多少度」，做成了三个独立的具名变量，
 * 定义在 servo_control.c 里：
 *
 *     servo_04_deg_1 / servo_04_deg_2 / servo_04_deg_3
 *
 * 好处是 Ozone 里按名字直接就能找到、直接改，不用去展开二维数组；
 * 命令解析那边只是**引用**这三个变量，所以变量一改，下一条命令生效。
 *
 * 想加一条命令（比如 0x05）：照抄三个变量改成 servo_05_deg_*，
 * 再把 SERVO_ACTION_COUNT 加 1，并在 servo_control.c 的引用表里加一行。
 */
#define SERVO_ACTION_FIRST_COMMAND 0x04U
#define SERVO_ACTION_COUNT 1U

/* 命令 0x04：三个舵机各自的目标角度（单位：度） */
extern volatile int16_t servo_04_deg_1;
extern volatile int16_t servo_04_deg_2;
extern volatile int16_t servo_04_deg_3;

/* 上电初始化：7 路全部起振并输出中位，然后套用 servo_target_deg[] 的初值 */
void Servo_Init(void);
/* 每 1ms 调用一次：把输出角度朝目标角度平滑靠拢，并刷新比较寄存器 */
void Servo_ControlTick1ms(void);
/* 设置某个舵机的目标角度（会按 servo_config 里的行程限幅） */
void Servo_SetTargetDeg(uint8_t index, int16_t deg);
/* 读取某个舵机的目标角度 */
int16_t Servo_GetTargetDeg(uint8_t index);
/* 直接给某个 PWM 通道输出指定脉宽（微秒），调试用 */
void Servo_SetChannelPulseUs(ServoChannel channel, uint16_t pulse_us);
/* 套用动作表里的一行（只改目标角度，不动 PWM，可在中断里安全调用） */
bool Servo_ApplyAction(uint8_t action_index);

#endif
