#include <stdint.h>

extern int main(void);
extern void SystemInit(void);
extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss, _estack;

void Reset_Handler(void);
void Default_Handler(void);

#define WEAK_DEFAULT(name) void name(void) __attribute__((weak, alias("Default_Handler")))
WEAK_DEFAULT(NMI_Handler); WEAK_DEFAULT(HardFault_Handler);
WEAK_DEFAULT(MemManage_Handler); WEAK_DEFAULT(BusFault_Handler);
WEAK_DEFAULT(UsageFault_Handler); WEAK_DEFAULT(SVC_Handler);
WEAK_DEFAULT(DebugMon_Handler); WEAK_DEFAULT(PendSV_Handler); WEAK_DEFAULT(SysTick_Handler);
WEAK_DEFAULT(WWDG_IRQHandler); WEAK_DEFAULT(PVD_IRQHandler); WEAK_DEFAULT(TAMP_STAMP_IRQHandler);
WEAK_DEFAULT(RTC_WKUP_IRQHandler); WEAK_DEFAULT(FLASH_IRQHandler); WEAK_DEFAULT(RCC_IRQHandler);
WEAK_DEFAULT(EXTI0_IRQHandler); WEAK_DEFAULT(EXTI1_IRQHandler); WEAK_DEFAULT(EXTI2_IRQHandler);
WEAK_DEFAULT(EXTI3_IRQHandler); WEAK_DEFAULT(EXTI4_IRQHandler); WEAK_DEFAULT(DMA1_Stream0_IRQHandler);
WEAK_DEFAULT(DMA1_Stream1_IRQHandler); WEAK_DEFAULT(DMA1_Stream2_IRQHandler); WEAK_DEFAULT(DMA1_Stream3_IRQHandler);
WEAK_DEFAULT(DMA1_Stream4_IRQHandler); WEAK_DEFAULT(DMA1_Stream5_IRQHandler); WEAK_DEFAULT(DMA1_Stream6_IRQHandler);
WEAK_DEFAULT(ADC_IRQHandler); WEAK_DEFAULT(CAN1_TX_IRQHandler); WEAK_DEFAULT(CAN1_RX0_IRQHandler);
WEAK_DEFAULT(CAN1_RX1_IRQHandler); WEAK_DEFAULT(CAN1_SCE_IRQHandler); WEAK_DEFAULT(EXTI9_5_IRQHandler);
WEAK_DEFAULT(TIM1_BRK_TIM9_IRQHandler); WEAK_DEFAULT(TIM1_UP_TIM10_IRQHandler);
WEAK_DEFAULT(TIM1_TRG_COM_TIM11_IRQHandler); WEAK_DEFAULT(TIM1_CC_IRQHandler);
WEAK_DEFAULT(TIM2_IRQHandler); WEAK_DEFAULT(TIM3_IRQHandler); WEAK_DEFAULT(TIM4_IRQHandler);
WEAK_DEFAULT(I2C1_EV_IRQHandler); WEAK_DEFAULT(I2C1_ER_IRQHandler); WEAK_DEFAULT(I2C2_EV_IRQHandler);
WEAK_DEFAULT(I2C2_ER_IRQHandler); WEAK_DEFAULT(SPI1_IRQHandler); WEAK_DEFAULT(SPI2_IRQHandler);
WEAK_DEFAULT(USART1_IRQHandler); WEAK_DEFAULT(USART2_IRQHandler); WEAK_DEFAULT(USART3_IRQHandler);
WEAK_DEFAULT(EXTI15_10_IRQHandler); WEAK_DEFAULT(RTC_Alarm_IRQHandler); WEAK_DEFAULT(OTG_FS_WKUP_IRQHandler);
WEAK_DEFAULT(TIM8_BRK_TIM12_IRQHandler); WEAK_DEFAULT(TIM8_UP_TIM13_IRQHandler);
WEAK_DEFAULT(TIM8_TRG_COM_TIM14_IRQHandler); WEAK_DEFAULT(TIM8_CC_IRQHandler);
WEAK_DEFAULT(DMA1_Stream7_IRQHandler); WEAK_DEFAULT(FMC_IRQHandler); WEAK_DEFAULT(SDIO_IRQHandler);
WEAK_DEFAULT(TIM5_IRQHandler); WEAK_DEFAULT(SPI3_IRQHandler); WEAK_DEFAULT(UART4_IRQHandler);
WEAK_DEFAULT(UART5_IRQHandler); WEAK_DEFAULT(TIM6_DAC_IRQHandler); WEAK_DEFAULT(TIM7_IRQHandler);
WEAK_DEFAULT(DMA2_Stream0_IRQHandler); WEAK_DEFAULT(DMA2_Stream1_IRQHandler); WEAK_DEFAULT(DMA2_Stream2_IRQHandler);
WEAK_DEFAULT(DMA2_Stream3_IRQHandler); WEAK_DEFAULT(DMA2_Stream4_IRQHandler); WEAK_DEFAULT(ETH_IRQHandler);
WEAK_DEFAULT(ETH_WKUP_IRQHandler); WEAK_DEFAULT(CAN2_TX_IRQHandler); WEAK_DEFAULT(CAN2_RX0_IRQHandler);
WEAK_DEFAULT(CAN2_RX1_IRQHandler); WEAK_DEFAULT(CAN2_SCE_IRQHandler); WEAK_DEFAULT(OTG_FS_IRQHandler);
WEAK_DEFAULT(DMA2_Stream5_IRQHandler); WEAK_DEFAULT(DMA2_Stream6_IRQHandler); WEAK_DEFAULT(DMA2_Stream7_IRQHandler);
WEAK_DEFAULT(USART6_IRQHandler); WEAK_DEFAULT(I2C3_EV_IRQHandler); WEAK_DEFAULT(I2C3_ER_IRQHandler);
WEAK_DEFAULT(OTG_HS_EP1_OUT_IRQHandler); WEAK_DEFAULT(OTG_HS_EP1_IN_IRQHandler);
WEAK_DEFAULT(OTG_HS_WKUP_IRQHandler); WEAK_DEFAULT(OTG_HS_IRQHandler); WEAK_DEFAULT(DCMI_IRQHandler);
WEAK_DEFAULT(FPU_IRQHandler); WEAK_DEFAULT(SPI4_IRQHandler);

typedef void (*isr_t)(void);
__attribute__((section(".isr_vector"), used))
const isr_t vector_table[] = {
    (isr_t)&_estack, Reset_Handler, NMI_Handler, HardFault_Handler,
    MemManage_Handler, BusFault_Handler, UsageFault_Handler, 0, 0, 0, 0,
    SVC_Handler, DebugMon_Handler, 0, PendSV_Handler, SysTick_Handler,
    WWDG_IRQHandler, PVD_IRQHandler, TAMP_STAMP_IRQHandler, RTC_WKUP_IRQHandler,
    FLASH_IRQHandler, RCC_IRQHandler, EXTI0_IRQHandler, EXTI1_IRQHandler,
    EXTI2_IRQHandler, EXTI3_IRQHandler, EXTI4_IRQHandler,
    DMA1_Stream0_IRQHandler, DMA1_Stream1_IRQHandler, DMA1_Stream2_IRQHandler,
    DMA1_Stream3_IRQHandler, DMA1_Stream4_IRQHandler, DMA1_Stream5_IRQHandler,
    DMA1_Stream6_IRQHandler, ADC_IRQHandler, CAN1_TX_IRQHandler, CAN1_RX0_IRQHandler,
    CAN1_RX1_IRQHandler, CAN1_SCE_IRQHandler, EXTI9_5_IRQHandler,
    TIM1_BRK_TIM9_IRQHandler, TIM1_UP_TIM10_IRQHandler, TIM1_TRG_COM_TIM11_IRQHandler,
    TIM1_CC_IRQHandler, TIM2_IRQHandler, TIM3_IRQHandler, TIM4_IRQHandler,
    I2C1_EV_IRQHandler, I2C1_ER_IRQHandler, I2C2_EV_IRQHandler, I2C2_ER_IRQHandler,
    SPI1_IRQHandler, SPI2_IRQHandler, USART1_IRQHandler, USART2_IRQHandler,
    USART3_IRQHandler, EXTI15_10_IRQHandler, RTC_Alarm_IRQHandler, OTG_FS_WKUP_IRQHandler,
    TIM8_BRK_TIM12_IRQHandler, TIM8_UP_TIM13_IRQHandler, TIM8_TRG_COM_TIM14_IRQHandler,
    TIM8_CC_IRQHandler, DMA1_Stream7_IRQHandler, FMC_IRQHandler, SDIO_IRQHandler,
    TIM5_IRQHandler, SPI3_IRQHandler, UART4_IRQHandler, UART5_IRQHandler,
    TIM6_DAC_IRQHandler, TIM7_IRQHandler, DMA2_Stream0_IRQHandler,
    DMA2_Stream1_IRQHandler, DMA2_Stream2_IRQHandler, DMA2_Stream3_IRQHandler,
    DMA2_Stream4_IRQHandler, ETH_IRQHandler, ETH_WKUP_IRQHandler,
    CAN2_TX_IRQHandler, CAN2_RX0_IRQHandler, CAN2_RX1_IRQHandler, CAN2_SCE_IRQHandler,
    OTG_FS_IRQHandler, DMA2_Stream5_IRQHandler, DMA2_Stream6_IRQHandler,
    DMA2_Stream7_IRQHandler, USART6_IRQHandler, I2C3_EV_IRQHandler, I2C3_ER_IRQHandler,
    OTG_HS_EP1_OUT_IRQHandler, OTG_HS_EP1_IN_IRQHandler, OTG_HS_WKUP_IRQHandler,
    OTG_HS_IRQHandler, DCMI_IRQHandler, 0, 0, FPU_IRQHandler, 0, 0, SPI4_IRQHandler
};

void Reset_Handler(void)
{
    uint32_t *src = &_sidata;
    for (uint32_t *dst = &_sdata; dst < &_edata;) {
        *dst++ = *src++;
    }
    for (uint32_t *dst = &_sbss; dst < &_ebss;) {
        *dst++ = 0;
    }
    SystemInit();
    (void)main();
    while (1) {
    }
}

void Default_Handler(void)
{
    while (1) {
    }
}
