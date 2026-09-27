#include "main.h"
#include "can.h"
#include "app_peripherals.h"

/*
 * 严重异常处理：把异常现场（压栈的 PC/LR）保存到全局变量，可用 Ozone 直接查看；
 * 同时让 LED 以约 100ms 周期持续快闪，便于区分「故障死机」和「正常运行」。
 */
volatile uint32_t fault_pc;
volatile uint32_t fault_lr;
volatile uint32_t fault_hits;

static void Fault_Trap(uint32_t stacked_pc, uint32_t stacked_lr)
{
    fault_pc = stacked_pc;
    fault_lr = stacked_lr;
    fault_hits++;
    for (;;) {
        HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
        for (volatile uint32_t i = 0U; i < 200000U; i++) {
        }
    }
}

void NMI_Handler(void)
{
    Fault_Trap(0U, 0U);
}

void HardFault_Handler(void)
{
    /* EXC_RETURN 的 bit2 决定异常压栈帧在 MSP(0) 还是 PSP(1) 上。 */
    uint32_t exc_return;
    __asm volatile ("mov %0, lr" : "=r" (exc_return));
    const uint32_t *frame = (const uint32_t *)((exc_return & 0x4U) != 0U ?
        __get_PSP() : __get_MSP());
    Fault_Trap(frame[6], frame[5]);
}

void MemManage_Handler(void) { Fault_Trap(0U, 0U); }
void BusFault_Handler(void) { Fault_Trap(0U, 0U); }
void UsageFault_Handler(void) { Fault_Trap(0U, 0U); }
void SVC_Handler(void) {}
void DebugMon_Handler(void) {}
void PendSV_Handler(void) {}

void SysTick_Handler(void)
{
    /* HAL_GetTick() 是 1 ms 控制节拍、启动延时和 CAN 超时的统一时间基准。 */
    HAL_IncTick();
}

void CAN1_TX_IRQHandler(void)
{
    /* 中断入口统一交给 HAL，再由 HAL 分发到用户回调。 */
    HAL_CAN_IRQHandler(&hcan1);
}

void CAN1_RX0_IRQHandler(void)
{
    HAL_CAN_IRQHandler(&hcan1);
}

void CAN1_SCE_IRQHandler(void)
{
    HAL_CAN_IRQHandler(&hcan1);
}

void USART1_IRQHandler(void) { HAL_UART_IRQHandler(&huart1); }
void USART6_IRQHandler(void) { HAL_UART_IRQHandler(&huart6); }
void TIM1_CC_IRQHandler(void) { HAL_TIM_IRQHandler(&htim1); }
