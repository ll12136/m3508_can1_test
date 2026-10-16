/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "app_system.h"
#include "app_led.h"
#include "app_report.h"
#include "app_console.h"
#include "app_buzzer.h"
#include "app_wrist.h"
#include "app_grip.h"
#include "app_kin.h"
#include "app_prog.h"
#include "app_comm.h"
#include "app_do.h"
#include "app_motor.h"
#include "app_track.h"   /* ★ 视觉跟随：1kHz 里推进目标 */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for armCtrlTask */
osThreadId_t armCtrlTaskHandle;
const osThreadAttr_t armCtrlTask_attributes = {
  .name = "armCtrlTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for armCommTask */
osThreadId_t armCommTaskHandle;
const osThreadAttr_t armCommTask_attributes = {
  .name = "armCommTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for armHouseTask */
osThreadId_t armHouseTaskHandle;
const osThreadAttr_t armHouseTask_attributes = {
  .name = "armHouseTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityLow,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void StartArmCtrlTask(void *argument);
void StartArmCommTask(void *argument);
void StartArmHouseTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* Hook prototypes */
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName);

/* USER CODE BEGIN 4 */
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName)
{
   /* Run time stack overflow checking is performed if
   configCHECK_FOR_STACK_OVERFLOW is defined to 1 or 2. This hook function is
   called if a stack overflow is detected. */

   /* 实现放在应用层，生成文件里只留这一行调用。 */
   (void)xTask;
   App_System_OnStackOverflow((const char *)pcTaskName);
}
/* USER CODE END 4 */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of armCtrlTask */
  armCtrlTaskHandle = osThreadNew(StartArmCtrlTask, NULL, &armCtrlTask_attributes);

  /* creation of armCommTask */
  armCommTaskHandle = osThreadNew(StartArmCommTask, NULL, &armCommTask_attributes);

  /* creation of armHouseTask */
  armHouseTaskHandle = osThreadNew(StartArmHouseTask, NULL, &armHouseTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_StartArmCtrlTask */
/**
* @brief Function implementing the armCtrlTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartArmCtrlTask */
void StartArmCtrlTask(void *argument)
{
  /* USER CODE BEGIN StartArmCtrlTask */
  /* 薄桩：1kHz 控制环。业务逻辑在 App/Control/ 里。 */
  const TickType_t xPeriod = pdMS_TO_TICKS(1);
  TickType_t xLastWakeTime = xTaskGetTickCount();

  for (;;)
  {
    App_Motor_Task1kHz();   /* 电机控制环：反馈解算 + PID + 发 0x200 电流帧 */
    App_Track_Tick();       /* ★ 视觉跟随：限速逼近目标 → 逆解 → 下发关节设定点 */

    vTaskDelayUntil(&xLastWakeTime, xPeriod);
  }
  /* USER CODE END StartArmCtrlTask */
}

/* USER CODE BEGIN Header_StartArmCommTask */
/**
* @brief Function implementing the armCommTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartArmCommTask */
void StartArmCommTask(void *argument)
{
  /* USER CODE BEGIN StartArmCommTask */
  /* 薄桩：串口通信 / 命令行 / 轨迹规划。业务逻辑在 App/ 里。 */
  const uint32_t TASK_PERIOD_MS = 5U;
  /* ★ 跟随链路观测节流（2026-10-16 排查"不跟随"新增）：
   *   必须在**本任务（5ms）**里打印，绝不能在 1kHz 的 StartArmCtrlTask 里 ——
   *   调试台是软件串口 PF0/PF1 @9600（≈1.04ms/字节），一行 ~45 字符 ≈ 47ms；
   *   放在 1kHz 任务里会直接吹掉 1ms 周期并让电机控制环失步。
   *   App_Track_DumpStats() 每次只打 1 行（3 行轮转），500ms 调一次 ⇒ 阻塞占比 <10%。 */
  uint32_t track_dump_next = 0U;

  for (;;)
  {
    App_Console_Poll();                  /* 命令行：取字节、组行、执行 */
    App_Report_TaskLoop(TASK_PERIOD_MS); /* 周期心跳 */

    App_Comm_TaskLoop();  /* 香橙派协议：拉字节 -> 解析帧 -> 执行 -> 回应 */

    if ((int32_t)(HAL_GetTick() - track_dump_next) >= 0)
    {
      track_dump_next = HAL_GetTick() + 500U;
      App_Track_DumpStats();             /* s_dbg==0 时内部直接返回（零开销）*/
    }

    osDelay(TASK_PERIOD_MS);
  }
  /* USER CODE END StartArmCommTask */
}

/* USER CODE BEGIN Header_StartArmHouseTask */
/**
* @brief Function implementing the armHouseTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartArmHouseTask */
void StartArmHouseTask(void *argument)
{
  /* USER CODE BEGIN StartArmHouseTask */
  /* 薄桩：后台任务（指示灯 / 蜂鸣器 / 腕关节联动）。业务逻辑在 App/App/ 里。
   *
   * 三个状态机都是非阻塞的，靠下面这个 tick 推进：
   *   App_Led_TaskLoop    —— 点灯自检：红->绿->蓝->全灭，各 250ms
   *   App_Buzzer_TaskLoop —— 开机提示音，播完自动停
   *   App_Wrist_TaskLoop  —— 腕关节联动（读两个关节角 -> 设舵机 CH1 脉宽）
   *
   * 任务周期 10ms：蜂鸣器音符时长靠它计时，不宜再粗；
   * 舵机是 50Hz（20ms 周期），10ms 更新一次足够。 */
  const uint32_t HOUSE_PERIOD_MS = 10U;

  App_Led_Init();
  App_Buzzer_Init();
  App_Wrist_Init();

  /* 上电即把舵机摆到**初始位置** —— 现在是 app_do 的 'boot' 动作。
   * 不动机械臂、不抓取。 */
  (void)App_Do_RunSimple(DO_ACT_BOOT);

  for (;;)
  {
    App_Led_TaskLoop(HOUSE_PERIOD_MS);
    App_Buzzer_TaskLoop(HOUSE_PERIOD_MS);
    App_Wrist_TaskLoop();
    App_Grip_TaskLoop();   /* 拍打时序（非阻塞，没在拍时零开销）*/

    /* ★ 动作编排（app_do）：走位 -> 等停稳 -> 舵机步骤 -> 补偿收尾。
     *   0x00~0x03 全部由它推进。 */
    App_Do_TaskLoop();

    App_Kin_TaskLoop();   /* 轨迹插补：推进路点 */
    App_Prog_TaskLoop();  /* 夹取任务层：状态机推进 */

    osDelay(HOUSE_PERIOD_MS);
  }
  /* USER CODE END StartArmHouseTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

