/**
 * @file    app_led.h
 * @brief   应用层：指示灯语义。
 *
 * 分层说明：
 *   bsp_led.c  只负责「让某个颜色亮」——纯硬件动作。
 *   app_led.c  负责「什么时候亮什么颜色」——本文件。
 *
 * 之所以分开：灯的含义会随开发阶段变（现在是跑马灯，以后是运行状态），
 * 换语义时只需要改这里，板级驱动一行都不用动。
 *
 * 设计：**非阻塞**。不自己延时，靠调用方按周期推进，
 *       这样能和其它后台任务（比如蜂鸣器）共用一个任务。
 */

#ifndef APP_LED_H
#define APP_LED_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/** 初始化：复位到第一步（红灯）。在任务启动后调用一次。 */
void App_Led_Init(void);

/**
 * @brief 指示灯状态机。由调用方按固定周期调用。
 *
 * 当前行为（点灯自检）：红 -> 绿 -> 蓝 -> 全灭 循环，每步 250ms。
 * 用来确认「时钟 + FreeRTOS 调度 + GPIO」三条链路是通的。
 *
 * @param tick_ms  本次调用距上次调用的毫秒数（按任务周期累加）
 */
void App_Led_TaskLoop(uint32_t tick_ms);

#ifdef __cplusplus
}
#endif

#endif /* APP_LED_H */
