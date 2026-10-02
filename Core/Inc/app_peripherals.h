#ifndef APP_PERIPHERALS_H
#define APP_PERIPHERALS_H

#include "main.h"
#include "app_config.h"

extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart6;
extern TIM_HandleTypeDef htim1;   /* 舵机 PWM：TIM1_CH1~CH4 = PE9/PE11/PE13/PE14 */
extern TIM_HandleTypeDef htim8;   /* 舵机 PWM：TIM8_CH1~CH3 = PC6/PI6/PI7 */

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *timer);
void AppPeripherals_Init(void);
void AppPeripherals_StartReception(void);

/*
 * 往「命令串口」（由 APP_COMMAND_UART 选定的那个）回一个字节。
 * 用于「任务完成应答」这类主机需要知道的反馈。
 * 阻塞发送：115200 下 1 个字节约 87us，只在命令完成时调用一次，不影响 1ms 节拍。
 */
void AppPeripherals_SendCommandByte(uint8_t byte);

/*
 * X42 小臂用的串口：命令输入占了哪个串口，小臂就自动用另一个。
 * 当前 APP_COMMAND_UART = 6（命令在 USART6），所以小臂走 USART1：
 *   C 板 PA9 (USART1_TX) → X42 RX
 *   C 板 PB7 (USART1_RX) ← X42 TX
 *   共地
 */
#if APP_COMMAND_UART == 6
  #define X42_UART_HANDLE (&huart1)
#else
  #define X42_UART_HANDLE (&huart6)
#endif

#endif
