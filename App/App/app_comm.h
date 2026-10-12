/**
 * @file    app_comm.h
 * @brief   应用层：香橙派通信协议（USART6，6 字节指令帧）。
 *
 * 职责：
 *   - 驱动 BSP 层的帧解析（Bsp_Comm_Poll）
 *   - 查指令表（app_comm_data.c）决定命令 ID 对应什么动作
 *   - 执行动作（复用 prog / grip 的现成接口）
 *   - 回 4 字节回应帧，并在任务完成时主动回报
 *
 * 帧格式与职责边界见 bsp_comm.h。
 */

#ifndef APP_COMM_H
#define APP_COMM_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ==================================================================
 * 回应状态码（回应帧的第 2 字节）
 * ================================================================== */
#define COMM_ST_OK        0x00U   /* 收到并接受 */
#define COMM_ST_BUSY      0x01U   /* 正忙，拒绝（不打断当前任务）*/
#define COMM_ST_ERR_CMD   0x02U   /* 未知命令 ID */
#define COMM_ST_ERR_EXEC  0x03U   /* 执行失败（不可达/超时/未使能）*/
#define COMM_ST_DONE      0x04U   /* 任务完成（异步回报）*/

/** 初始化（不启动接收，接收由 App_Comm_StartRx 负责）。 */
void App_Comm_Init(void);

/** 启动 USART6 接收（在 Bsp_Comm_Init 之后调用一次）。 */
void App_Comm_StartRx(void);

/**
 * @brief 周期处理（5ms，放 armCommTask）。
 *
 * 内部：拉字节 -> 驱动帧解析 -> 取帧 -> 查表 -> 执行动作 -> 回应
 *       + 检查已下发的任务是否完成 -> 回 DONE / ERR_EXEC
 */
void App_Comm_TaskLoop(void);

/** 打印状态、统计、指令表（给 `comm` 命令用）。 */
void App_Comm_Dump(void);

/** 收到帧时是否在调试台打印（默认关）。 */
void App_Comm_SetEcho(uint8_t on);
uint8_t App_Comm_GetEcho(void);

/**
 * @brief 注入一个**完整的 6 字节原始帧**做端到端自测（不走串口）。
 *
 * 逐字节喂给 BSP 层的解析状态机 —— 走的是**和真实串口完全一样**的链路
 * （帧头校验 -> 载荷 -> 帧尾校验 -> 入队 -> 查表 -> 动作 -> 回应），
 * 所以不需要香橙派也能验证协议是否正确。
 *
 * @param raw6  6 字节原始帧（HEAD + CMD + ARG3 + TAIL）。NULL 则忽略。
 * @return 0 = 被识别为合法帧并已处理，1 = 校验失败（帧头/帧尾错）
 */
uint8_t App_Comm_TestFrame(const uint8_t *raw6);

/** 主动往香橙派发一个 6 字节指令帧（给 `comm send` 用）。 */
void App_Comm_SendFrame(uint8_t cmd_id, const uint8_t *arg3);

/** 统计：累计收到的合法帧 / 校验失败 / 已回应 / 执行的动作数。 */
void App_Comm_GetStats(uint32_t *rx_ok, uint32_t *rx_bad,
                       uint32_t *resp, uint32_t *exec);

#ifdef __cplusplus
}
#endif

#endif /* APP_COMM_H */
