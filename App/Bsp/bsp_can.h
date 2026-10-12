/**
 * @file    bsp_can.h
 * @brief   板级驱动：CAN 收发（中断接收 + 事件发送）。
 *
 * 移植自 D:\RM\RC\User\drv_can.c，按本工程情况做了精简：
 *   - RC 有两条总线（CAN1 电机 / CAN2 板间），本工程**只有 CAN1 一条**，
 *     所以去掉了逻辑总线号抽象，直接用 hcan1。
 *   - 去掉了板间协议（can_bus_proto）依赖。
 *
 * 硬件：
 *   引脚：PD0 = CAN1_RX，PD1 = CAN1_TX（AF9，无需重映射）
 *   速率：1 Mbps（APB1 42MHz / Prescaler 3 / BS1 10TQ / BS2 3TQ）
 *
 * ⚠️ C 板每路 CAN **已自带 120Ω 终端电阻**（R91，0402 焊接）。
 *    只接 C 板一端的短线时不要再外加终端电阻，否则并联成 ~60Ω 过载。
 */

#ifndef BSP_CAN_H
#define BSP_CAN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"

/** 所有报文定长 8 字节（本工程约定，也简化收发）。 */
#define BSP_CAN_FRAME_LEN 8U

/** 一次中断最多取空多少帧。CAN 硬件只有 3 个接收邮箱，取 4 足够清空。 */
#define BSP_CAN_RX_DRAIN_MAX 4U

/** 一帧接收结果。 */
typedef struct
{
    CAN_RxHeaderTypeDef Header;
    uint8_t Data[BSP_CAN_FRAME_LEN];
} Struct_CAN_Rx_Buffer;

/** 接收回调。**在中断上下文运行** —— 不许阻塞、不许 printf、不许拿互斥量。 */
typedef void (*BSP_CAN_Call_Back)(Struct_CAN_Rx_Buffer *);

/** 初始化：启动 CAN1、配滤波器（全收）、使能 RX FIFO0 中断、注册回调。
 *  ⚠️ 必须在 MX_CAN1_Init() 之后调用。 */
void Bsp_Can_Init(BSP_CAN_Call_Back callback);

/** 配置一组滤波器。
 *  @param bank  滤波器组号（0~13 归 CAN1）
 *  @param id/mask  均为 11 位标准 ID；mask=0 表示不过滤（全收） */
void Bsp_Can_FilterConfig(CAN_HandleTypeDef *hcan, uint8_t bank,
                          uint32_t fifo, uint32_t id, uint32_t mask);

/**
 * @brief 发送一帧。
 * @param hcan    CAN 句柄
 * @param id      11 位标准 ID
 * @param data    数据指针，**必须至少 8 字节**（HAL 会无条件读 8 字节）
 * @return HAL_StatusTypeDef（HAL_OK=0；邮箱满返回 HAL_ERROR）
 */
uint8_t Bsp_Can_Send(CAN_HandleTypeDef *hcan, uint16_t id,
                     const uint8_t *data, uint16_t length);

/** 读错误状态寄存器（ESR）用于诊断：
 *  bit2 = BOFF（1 = 已总线关闭，此时收不到也发不出）
 *  bit16~23 = TEC 发送错误计数，bit24~31 = REC 接收错误计数 */
uint32_t Bsp_Can_GetErrorState(void);

/**
 * @brief 轮询并回收发送邮箱。
 *
 * 为什么需要：HAL_CAN_AddTxMessage 返回 HAL_OK 只表示"提交进了邮箱"，
 * 不表示真的发出去了。邮箱只有 3 个，只提交不回收很快会满。
 * 本函数靠 TSR 的 RQCP/TXOK 位回收并统计真实发送结果。
 *
 * 由 1kHz 控制周期调用（不在中断里）。
 */
void Bsp_Can_PollTx(void);

/* ---- 发送统计（诊断"电机在线但不出力"） ---- */
uint32_t Bsp_Can_GetTxSubmitted(void);       /* 成功提交到邮箱的帧数 */
uint32_t Bsp_Can_GetTxCompleted(void);       /* 实际发送成功（TXOK）的帧数 */
uint32_t Bsp_Can_GetTxFailCount(void);       /* 邮箱满导致没发出去的帧数 */
uint32_t Bsp_Can_GetTxFailRun(void);         /* 当前连续失败拍数 */
uint32_t Bsp_Can_GetTxFailRunMax(void);      /* 历史最长连续失败拍数 */
uint32_t Bsp_Can_GetTxLost(void);            /* 完成但未成功（TERR/ALST）的帧数 */

/** 读 CAN_TSR 寄存器原值（诊断发送问题）。
 *  bit0/8/16 = RQCP0/1/2 请求完成，bit1/9/17 = TXOK0/1/2 发送成功，
 *  bit2/10/18 = ALST 仲裁丢失，bit3/11/19 = TERR 发送错误，
 *  bit26~28 = TME 空邮箱位，bit29~31 = LOW 最低优先级邮箱号。 */
uint32_t Bsp_Can_GetTxStatus(void);

/** 当前还挂在邮箱里等结果的位图（bit0/1/2 对应三个邮箱）。 */
uint32_t Bsp_Can_GetTxPendingMask(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_CAN_H */
