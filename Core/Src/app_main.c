#include "main.h"
#include "can.h"
#include "gpio.h"
#include "can_port.h"
#include "motor_control.h"
#include "app_config.h"
#include "app_peripherals.h"
#include "servo_control.h"
#include "stepper_control.h"
#include "arm_system.h"

/*
 * ===== 运动模式（四选一）=====
 *   MOTOR_MODE_ARM  (3)：串口命令驱动三个姿态（当前使用）
 *                        0x01 待机 / 0x02 竖直(大臂80°) / 0x03 夹取(大臂120°)
 *                        两轴动作时序见 arm_system.c
 *   MOTOR_MODE_SPIN (1)：持续单向旋转，一直转不停
 *   MOTOR_MODE_STEP (2)：以当前位置为基准，朝「正方向」转指定角度后保持
 *   MOTOR_MODE_POS  (0)：转到指定编码器值的绝对定位
 */
#define MOTOR_MODE_SPIN 1
#define MOTOR_MODE_STEP 2
#define MOTOR_MODE_POS  0
#define MOTOR_MODE_ARM  3
#define MOTOR_MODE      MOTOR_MODE_ARM

/*
 * 方向标定 MOTOR_DIRECTION_SIGN 和
 * 转子计数↔输出轴角度换算 MOTOR_COUNTS_PER_OUTPUT_DEG
 * 已统一放到 Core/Inc/app_config.h
 * （arm_system.c 的姿态表也要用同一套标定，不能各写一份）。
 */

#if MOTOR_MODE == MOTOR_MODE_SPIN
/*
 * 持续旋转的目标转子转速(rpm)：正数 = 正方向，负数 = 反方向，0 = 停。
 * M3508 减速比约 19.2:1，输出轴转速 ≈ 该值 / 19.2。
 */
volatile int16_t motor_spin_rpm = MOTOR_DIRECTION_SIGN * 3000;
#elif MOTOR_MODE == MOTOR_MODE_STEP
/*
 * 相对当前位置、朝「正方向」转过的输出轴角度（单位：度）。
 * 正数 = 正方向（已按 MOTOR_DIRECTION_SIGN 修正），负数 = 反方向。
 * 例：90 表示从当前位置正转 90 度，然后停住并保持。
 */
volatile int32_t motor_step_degrees = 90;
#elif MOTOR_MODE == MOTOR_MODE_POS
/*
 * 单电机自动定位仅需修改下面两个变量：
 * - motor_target_encoder: 目标单圈编码器值，范围 0~8191。
 * - motor_turn_count: 沿编码器递增方向第几次到达该值，范围 1~65535。
 */
volatile uint16_t motor_target_encoder = 8100U;
volatile uint16_t motor_turn_count = 10U;
#else
/* MOTOR_MODE_ARM：三个姿态由 USART1 单字节命令决定，姿态表见
 * Core/Src/arm_system.c 的 arm_poses[]，这里不需要启动目标。 */
#endif

static void SystemClock_Config(void);
static void StatusLed_Update(uint32_t now_ms);

int main(void)
{
    /* HAL、系统时钟、板载 LED 和 CAN1 必须按此顺序初始化。 */
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    AppPeripherals_Init();   /* USART6(命令输入) / USART1 / TIM1 */
    MX_CAN1_Init();

    Motor_Init();            /* 两个 M3508：motor[0]=大臂(ID1)，motor[1]=小臂(ID2) */
#if APP_STEPPER_ENABLED
    Stepper_Init();
#endif
#if MOTOR_MODE == MOTOR_MODE_SPIN
    if (!Motor_SetSpinSpeed(MOTOR_INDEX_ARM, motor_spin_rpm)) {
        Motor_Stop();
    }
#elif MOTOR_MODE == MOTOR_MODE_POS
    if (!Motor_SetPositionTarget(MOTOR_INDEX_ARM, motor_target_encoder, motor_turn_count)) {
        Motor_Stop();
    }
#elif MOTOR_MODE == MOTOR_MODE_ARM
    ArmSystem_Init();        /* 内部先排队一条 0x01：上电先回待机姿态 */
#endif
    if (!CAN_PortStart()) {
        Motor_Stop();
    }
    AppPeripherals_StartReception();   /* 打开 USART1 / USART6 接收中断 */

    /* 控制器严格按 1 ms 节拍运行，主循环的其他工作不能改变控制周期。 */
    uint32_t last_control_ms = HAL_GetTick();
#if MOTOR_MODE == MOTOR_MODE_STEP
    bool step_issued = false;
#endif
    while (1) {
        const uint32_t now_ms = HAL_GetTick();
        while ((uint32_t)(now_ms - last_control_ms) >= 1U) {
            last_control_ms++;
            Motor_ControlTick1ms();
#if APP_SERVO_ENABLED
            Servo_ControlTick1ms();   /* 舵机角度平滑（50Hz PWM 由硬件自己输出） */
#endif
#if MOTOR_MODE == MOTOR_MODE_ARM
  #if APP_STEPPER_ENABLED
            Stepper_ControlTick1ms();
  #endif
            ArmSystem_ControlTick1ms();
#endif
        }
#if MOTOR_MODE == MOTOR_MODE_STEP
        /*
         * 等电调反馈就绪、并度过 5 秒启动延时（状态进入 READY）后，
         * 只提交一次角度目标：朝正方向转 motor_step_degrees 度，然后保持。
         */
        if (!step_issued && Motor_CanSetRelativeTarget(MOTOR_INDEX_ARM)) {
            step_issued = true;
            (void)Motor_SetRelativeTarget(MOTOR_INDEX_ARM,
                MOTOR_DIRECTION_SIGN * motor_step_degrees * MOTOR_COUNTS_PER_OUTPUT_DEG);
        }
#endif
        StatusLed_Update(now_ms);
    }
}

static void StatusLed_Update(uint32_t now_ms)
{
    static uint32_t last_toggle_ms;
    static MotorState last_state = MOTOR_STATE_BOOT;
    uint32_t period_ms = 500U;

    /* LED 跟随大臂状态（motor[0]）；小臂状态看 motor[1] */
    const MotorState arm_state = motor[MOTOR_INDEX_ARM].state;

    /* 状态变化时重置闪烁相位，便于从 LED 直接判断当前状态。 */
    if (arm_state != last_state) {
        last_state = arm_state;
        last_toggle_ms = now_ms;
        HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);
    }
    /* 等待启动期间常亮；故障快闪，运动中等速闪，保持状态慢闪。 */
    if (arm_state == MOTOR_STATE_WAIT_DELAY) {
        HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
        return;
    }
    if (arm_state == MOTOR_STATE_FAULT) {
        period_ms = 100U;
    } else if (arm_state == MOTOR_STATE_MOVING || arm_state == MOTOR_STATE_SPIN) {
        period_ms = 250U;
    } else if (arm_state == MOTOR_STATE_HOLDING) {
        period_ms = 1000U;
    }
    if ((uint32_t)(now_ms - last_toggle_ms) >= period_ms) {
        HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
        last_toggle_ms = now_ms;
    }
}

static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef oscillator = {0};
    RCC_ClkInitTypeDef clocks = {0};

    /* HSI 经 PLL 倍频到 168 MHz；APB1 为 42 MHz，供 CAN1 计算 1 Mbps 时序。 */
    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
    oscillator.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    oscillator.HSIState = RCC_HSI_ON;
    oscillator.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    oscillator.PLL.PLLState = RCC_PLL_ON;
    oscillator.PLL.PLLSource = RCC_PLLSOURCE_HSI;
    oscillator.PLL.PLLM = 8;
    oscillator.PLL.PLLN = 168;
    oscillator.PLL.PLLP = RCC_PLLP_DIV2;
    oscillator.PLL.PLLQ = 4;
    if (HAL_RCC_OscConfig(&oscillator) != HAL_OK) {
        Error_Handler();
    }

    clocks.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                       RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clocks.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clocks.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clocks.APB1CLKDivider = RCC_HCLK_DIV4;
    clocks.APB2CLKDivider = RCC_HCLK_DIV2;
    if (HAL_RCC_ClockConfig(&clocks, FLASH_LATENCY_5) != HAL_OK) {
        Error_Handler();
    }
}

void Error_Handler(void)
{
    __disable_irq();
    while (1) {
    }
}
