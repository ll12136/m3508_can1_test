/**
 * @file    app_report.h
 * @brief   应用层：周期状态上报（走调试串口 -> 电脑，见 bsp_serial）。
 *
 * 现阶段只打心跳，用来验证串口链路。
 * 以后这里会加上关节角、电流、温度、状态机状态等。
 */

#ifndef APP_REPORT_H
#define APP_REPORT_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/** 上报周期（ms）。 */
#define APP_REPORT_PERIOD_MS 1000U

/**
 * @brief 单次上报处理。由调用方在循环里按固定周期调用。
 *
 * 内部会累加 tick_ms，只有攒够 APP_REPORT_PERIOD_MS 才真的打印，
 * 所以调用周期可以比上报周期小（例如每 5ms 调一次，内部每 1s 才输出一行）。
 *
 * ⚠️ 本函数**会正常返回**，不会阻塞循环 —— 阻塞发送发生在真正打印的那一次，
 *    所以请放在低优先级任务里，别放进 1kHz 控制任务。
 *
 * @param tick_ms  本次调用距上次调用的毫秒数（由调用方按任务周期累加）
 */
void App_Report_TaskLoop(uint32_t tick_ms);

#ifdef __cplusplus
}
#endif

#endif /* APP_REPORT_H */