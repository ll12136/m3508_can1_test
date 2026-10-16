/**
 * @file    bsp_swuart.h
 * @brief   软件串口（位操作实现）：PF0 = TX，PF1 = RX，固定 9600 8N1
 *
 * 为什么需要它：
 *   USART6 的 RX(PG9) 被外部低阻按住、一个字节都收不到，而板上**只有两路
 *   UART 对外**（4pin=USART1、3pin=USART6）。为把 USART1 让给香橙派协议，
 *   这里用 GPIO 位操作在 **PF0/PF1** 上顶出原来的"调试台"角色。
 *
 * 引脚（板上 8-pin 可配置 I/O 排针，线序见手册）：
 *   pin8 = I2C2_SDA = PF0  -> 本模块 TX（接对端 RX）
 *   pin6 = I2C2_SCL = PF1  -> 本模块 RX（接对端 TX）
 *   pin2 = GND、pin4 = 3.3V（备用）
 *   板上这两个网络已各带 **2.2 kΩ 上拉到 3.3 V**（I2C2 用），正好让 UART 空闲为高。
 *
 * 实现要点：
 *   - TX：**DWT 周期计数忙等**做位定时（168MHz/9600 = 17500 周期/位，整除无误差）。
 *     好处是不依赖任何定时器；代价是发送期间阻塞调用者（9600 下约 1.04ms/字节，
 *     一整行 50 字节约 52ms —— **别在高频任务里打长日志**）。
 *   - RX：**TIM6 以 8 倍波特率（76.8kHz，13µs）中断唤醒 + `DWT->CYCCNT` 时间戳采样**
 *     （v2，2026-10-16 重写）。采样点取真正的位中心（bit_i = (i+1.5) 位、停止位 9.5 位），
 *     漏采即整帧作废并计入帧错误；**中断优先级 4（高于 CAN/USART 的 5）**，
 *     且相位按真实时间计算 ⇒ 被更高优先级中断延迟也不会累积采样漂移。
 *     收到整字节后回调 `Bsp_Serial_SwUartPushByte()` 塞进 BSP 的环形缓冲。
 *     TIM6 是基本定时器、**没有引脚**，且本工程未使用（HAL 时基用的是 TIM7）。
 *
 * ⚠️ PF0/PF1 同时是 I2C2 引脚；本工程未使用 I2C2，故可安全借用作软件串口。
 *    若将来要用 I2C2，必须换脚或去掉本模块。
 */
#ifndef BSP_SWUART_H
#define BSP_SWUART_H

#include <stdint.h>

/** 初始化（GPIO + DWT）。在 `Bsp_Serial_Init()` 里被调用。 */
void Bsp_SwUart_Init(void);

/** 发送一段数据（阻塞；9600 下每字节约 1.04ms，别在 1kHz 任务里发长串）。 */
void Bsp_SwUart_WriteBytes(const uint8_t *buf, uint16_t len);

/** 打开接收（启动 TIM6 过采样中断）。 */
void Bsp_SwUart_StartRx(void);

/** 关闭接收（停 TIM6）。 */
void Bsp_SwUart_StopRx(void);

/** 接收是否已启动：1 = 已启动。 */
uint8_t Bsp_SwUart_IsStarted(void);

/** 诊断：累计收到的字节数 / 帧错误数（停止位为低视为错误并丢弃）。 */
uint32_t Bsp_SwUart_RxTotal(void);
uint32_t Bsp_SwUart_RxErrors(void);

#endif /* BSP_SWUART_H */
