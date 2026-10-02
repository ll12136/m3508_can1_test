#include "app_peripherals.h"
#include "app_config.h"
#include "arm_system.h"
#include "servo_control.h"
#include "stepper_control.h"

UART_HandleTypeDef huart1, huart6;
TIM_HandleTypeDef htim1, htim8;

/* 命令输入串口的接收缓冲 */
static uint8_t command_rx;
/* X42 小臂串口的接收缓冲（只在启用小臂时用到） */
#if APP_STEPPER_ENABLED
static uint8_t x42_rx;
#endif

static void uart_init(UART_HandleTypeDef *uart, USART_TypeDef *instance)
{
    uart->Instance = instance;
    uart->Init.BaudRate = 115200;
    uart->Init.WordLength = UART_WORDLENGTH_8B;
    uart->Init.StopBits = UART_STOPBITS_1;
    uart->Init.Parity = UART_PARITY_NONE;
    uart->Init.Mode = UART_MODE_TX_RX;
    uart->Init.HwFlowCtl = UART_HWCONTROL_NONE;
    uart->Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(uart) != HAL_OK) {
        Error_Handler();
    }
}

/*
 * 舵机 PWM：TIM1(4 路) + TIM8(3 路)，共 7 路，对应 C 板 7 路 PWM 接口。
 * 时钟 168MHz，预分频到 1MHz（1 个计数 = 1us），周期按 50Hz 设成 20000us，
 * 这样比较值直接就是脉宽微秒数，标定时最直观。
 *
 * 注意：X42 步进方案里 TIM1_CH1 曾经按 200Hz 输出脉冲，现在 TIM1 整块
 * 改成舵机用了；APP_STEPPER_ENABLED 目前是 0，两套不能同时开。
 */
static void servo_pwm_init(TIM_HandleTypeDef *timer, TIM_TypeDef *instance,
                           uint32_t channel_mask_count)
{
    timer->Instance = instance;
    timer->Init.Prescaler = 167U;                       /* 168MHz / 168 = 1MHz */
    timer->Init.CounterMode = TIM_COUNTERMODE_UP;
    timer->Init.Period = (1000000U / APP_SERVO_PWM_FREQ_HZ) - 1U;   /* 50Hz → 19999 */
    timer->Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    timer->Init.RepetitionCounter = 0U;
    if (HAL_TIM_PWM_Init(timer) != HAL_OK) {
        Error_Handler();
    }

    TIM_OC_InitTypeDef channel = {0};
    channel.OCMode = TIM_OCMODE_PWM1;
    channel.Pulse = APP_SERVO_PULSE_NEUTRAL_US;
    channel.OCPolarity = TIM_OCPOLARITY_HIGH;
    channel.OCFastMode = TIM_OCFAST_DISABLE;

    for (uint32_t i = 0U; i < channel_mask_count; i++) {
        const uint32_t oc_channel = (i == 0U) ? TIM_CHANNEL_1 :
                                    (i == 1U) ? TIM_CHANNEL_2 :
                                    (i == 2U) ? TIM_CHANNEL_3 : TIM_CHANNEL_4;
        if (HAL_TIM_PWM_ConfigChannel(timer, &channel, oc_channel) != HAL_OK) {
            Error_Handler();
        }
    }
    HAL_TIM_MspPostInit(timer);
}

void AppPeripherals_Init(void)
{
    uart_init(&huart1, USART1);
    uart_init(&huart6, USART6);

#if APP_SERVO_ENABLED
    /* 7 路 PWM 全部初始化：TIM1 出 4 路（PE9/PE11/PE13/PE14），TIM8 出 3 路（PC6/PI6/PI7） */
    servo_pwm_init(&htim1, TIM1, 4U);
    servo_pwm_init(&htim8, TIM8, 3U);
    /* 立刻把 7 路都拉到中位并起振，保证上电瞬间舵机不会乱甩 */
    Servo_Init();
#endif
}

void AppPeripherals_SendCommandByte(uint8_t byte)
{
    /*
     * 用阻塞发送，超时给 5ms 兜底（正常 115200 下 1 个字节约 87us 就发完了）。
     * 只在「一条命令执行完成」时调用一次，不会拖慢 1ms 控制节拍。
     */
#if APP_COMMAND_UART == 6
    (void)HAL_UART_Transmit(&huart6, &byte, 1U, 5U);
#else
    (void)HAL_UART_Transmit(&huart1, &byte, 1U, 5U);
#endif
}

void AppPeripherals_StartReception(void)
{
#if APP_COMMAND_UART == 6
    if (HAL_UART_Receive_IT(&huart6, &command_rx, 1U) != HAL_OK) {
        Error_Handler();
    }
#else
    if (HAL_UART_Receive_IT(&huart1, &command_rx, 1U) != HAL_OK) {
        Error_Handler();
    }
#endif

#if APP_STEPPER_ENABLED
  #if APP_COMMAND_UART == 6
    if (HAL_UART_Receive_IT(&huart1, &x42_rx, 1U) != HAL_OK) {
        Error_Handler();
    }
  #else
    if (HAL_UART_Receive_IT(&huart6, &x42_rx, 1U) != HAL_OK) {
        Error_Handler();
    }
  #endif
#endif
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    /* 命令输入：单字节 0x01/0x02/0x03 */
#if APP_COMMAND_UART == 6
    if (uart->Instance == USART6) {
        ArmSystem_OnCommandByte(command_rx);
        (void)HAL_UART_Receive_IT(&huart6, &command_rx, 1U);
        return;
    }
#else
    if (uart->Instance == USART1) {
        ArmSystem_OnCommandByte(command_rx);
        (void)HAL_UART_Receive_IT(&huart1, &command_rx, 1U);
        return;
    }
#endif

    /* X42 小臂反馈（只在启用小臂时处理） */
#if APP_STEPPER_ENABLED
  #if APP_COMMAND_UART == 6
    if (uart->Instance == USART1) {
        Stepper_OnUartByte(x42_rx);
        (void)HAL_UART_Receive_IT(&huart1, &x42_rx, 1U);
    }
  #else
    if (uart->Instance == USART6) {
        Stepper_OnUartByte(x42_rx);
        (void)HAL_UART_Receive_IT(&huart6, &x42_rx, 1U);
    }
  #endif
#else
    (void)uart;
#endif
}

void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *timer)
{
    if (timer->Instance == TIM1 && timer->Channel == HAL_TIM_ACTIVE_CHANNEL_1) {
        Stepper_OnPulse();
    }
}
