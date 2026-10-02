#ifndef SERVO_CONTROL_H
#define SERVO_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

#include "app_config.h"

/*
 * C 板 7 路 PWM 舵机接口驱动（标准航模舵机，50Hz，0.5~2.5ms 脉宽）。
 *
 * ⚠ 所有可调的东西都不在本文件，而在 Core/Inc/app_config.h：
 *     第 1 节  APP_SERVO_ENABLED / APP_SERVO_COUNT / 任务完成应答
 *     第 4 节  舵机 PWM 频率、中位脉宽、平滑速度
 *     第 5 节  ServoChannel / ServoConfig 类型
 *     第 7 节  servo_config[] / servo_boot_deg_* 等变量
 *   本文件只有驱动逻辑：起振、角度→脉宽换算、平滑输出。
 */

/* 上电初始化：7 路全部起振并输出各自的初始角度（没被占用的通道输出中位） */
void Servo_Init(void);

/* 每 1ms 调用一次：把输出角度朝目标角度平滑靠拢，并刷新比较寄存器 */
void Servo_ControlTick1ms(void);

/* 设置某个舵机的目标角度（会按 servo_config 里的行程限幅） */
void Servo_SetTargetDeg(uint8_t index, int16_t deg);

/* 读取某个舵机的目标角度 */
int16_t Servo_GetTargetDeg(uint8_t index);

/* 三个舵机是不是都已经转到目标角度了（用来判断「舵机动作完成」） */
bool Servo_AllSettled(void);

/* 直接给某个 PWM 通道输出指定脉宽（微秒），调试用 */
void Servo_SetChannelPulseUs(ServoChannel channel, uint16_t pulse_us);

#endif
