/**
 * @file    app_buzzer.h
 * @brief   应用层：蜂鸣器音效（开机提示音等）。
 *
 * 分层：bsp_buzzer 只管「发某个频率的声音」，本模块管「什么时候发什么音」。
 *
 * 设计：**非阻塞状态机**。
 *   播放整段旋律要几百毫秒，如果用 osDelay 硬等，会把所在任务卡住。
 *   所以这里只按 tick 推进，每次调用处理一点点，立刻返回。
 *   → 放在哪个任务里都不会影响它的其它工作。
 */

#ifndef APP_BUZZER_H
#define APP_BUZZER_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/** 初始化：复位播放状态，并排队开机提示音。在任务启动后调用一次。 */
void App_Buzzer_Init(void);

/**
 * @brief 音效状态机。由调用方按固定周期调用。
 *
 * @param tick_ms  本次调用距上次调用的毫秒数（按任务周期累加）
 *
 * ⚠️ 必须**周期调用**才能出声：旋律靠这个 tick 推进。
 *    调用周期建议 5~20ms —— 太粗会让音符时长不准。
 */
void App_Buzzer_TaskLoop(uint32_t tick_ms);

/** 是否正在播放。 */
uint8_t App_Buzzer_IsPlaying(void);

/**
 * @brief 手动播一段开机提示音（可用于按键触发重放）。
 */
void App_Buzzer_PlayStartup(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_BUZZER_H */
