/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file         stm32f4xx_hal_msp.c
  * @brief        This file provides code for the MSP Initialization
  *               and de-Initialization codes.
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2021 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN TD */

/* USER CODE END TD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN Define */

/* USER CODE END Define */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN Macro */

/* USER CODE END Macro */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* External functions --------------------------------------------------------*/
/* USER CODE BEGIN ExternalFunctions */

/* USER CODE END ExternalFunctions */

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */
/**
  * Initializes the Global MSP.
  */
void HAL_MspInit(void)
{
  /* USER CODE BEGIN MspInit 0 */

  /* USER CODE END MspInit 0 */

  __HAL_RCC_SYSCFG_CLK_ENABLE();
  __HAL_RCC_PWR_CLK_ENABLE();

  /* System interrupt init*/

  /* USER CODE BEGIN MspInit 1 */

  /* USER CODE END MspInit 1 */
}

void HAL_UART_MspInit(UART_HandleTypeDef *uart)
{
  GPIO_InitTypeDef gpio = {0};
  if (uart->Instance == USART1) {
    __HAL_RCC_USART1_CLK_ENABLE(); __HAL_RCC_GPIOA_CLK_ENABLE(); __HAL_RCC_GPIOB_CLK_ENABLE();
    gpio.Mode = GPIO_MODE_AF_PP; gpio.Pull = GPIO_NOPULL; gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH; gpio.Alternate = GPIO_AF7_USART1;
    gpio.Pin = GPIO_PIN_9; HAL_GPIO_Init(GPIOA, &gpio);
    gpio.Pin = GPIO_PIN_7; HAL_GPIO_Init(GPIOB, &gpio);
    HAL_NVIC_SetPriority(USART1_IRQn, 1U, 0U); HAL_NVIC_EnableIRQ(USART1_IRQn);
  } else if (uart->Instance == USART6) {
    __HAL_RCC_USART6_CLK_ENABLE(); __HAL_RCC_GPIOG_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_14 | GPIO_PIN_9; gpio.Mode = GPIO_MODE_AF_PP; gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH; gpio.Alternate = GPIO_AF8_USART6;
    HAL_GPIO_Init(GPIOG, &gpio);
    HAL_NVIC_SetPriority(USART6_IRQn, 1U, 0U); HAL_NVIC_EnableIRQ(USART6_IRQn);
  }
}

void HAL_TIM_PWM_MspInit(TIM_HandleTypeDef *timer)
{
  if (timer->Instance == TIM1) {
    __HAL_RCC_TIM1_CLK_ENABLE();
    HAL_NVIC_SetPriority(TIM1_CC_IRQn, 1U, 1U); HAL_NVIC_EnableIRQ(TIM1_CC_IRQn);
  } else if (timer->Instance == TIM8) {
    __HAL_RCC_TIM8_CLK_ENABLE();
  }
}

/*
 * 舵机 PWM 的引脚复用（C 板 7 路 PWM 接口，见用户手册第 18 页）：
 *   TIM1_CH1~CH4 = PE9 / PE11 / PE13 / PE14   → AF1 (TIM1)
 *   TIM8_CH1~CH3 = PC6 / PI6  / PI7           → AF3 (TIM8)
 * ⚠ TIM8_CH2/CH3 是 PI6/PI7 这组复用，不是 PC7/PC8。
 */
void HAL_TIM_MspPostInit(TIM_HandleTypeDef *timer)
{
  GPIO_InitTypeDef gpio = {0};

  if (timer->Instance == TIM1) {
    __HAL_RCC_GPIOE_CLK_ENABLE();
    gpio.Mode = GPIO_MODE_AF_PP; gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH; gpio.Alternate = GPIO_AF1_TIM1;
    gpio.Pin = GPIO_PIN_9 | GPIO_PIN_11 | GPIO_PIN_13 | GPIO_PIN_14;
    HAL_GPIO_Init(GPIOE, &gpio);
  } else if (timer->Instance == TIM8) {
    __HAL_RCC_GPIOC_CLK_ENABLE(); __HAL_RCC_GPIOI_CLK_ENABLE();
    gpio.Mode = GPIO_MODE_AF_PP; gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH; gpio.Alternate = GPIO_AF3_TIM8;
    gpio.Pin = GPIO_PIN_6;                 /* TIM8_CH1 = PC6 */
    HAL_GPIO_Init(GPIOC, &gpio);
    gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;    /* TIM8_CH2 = PI6，TIM8_CH3 = PI7 */
    HAL_GPIO_Init(GPIOI, &gpio);
  }
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
