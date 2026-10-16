cmake_minimum_required(VERSION 3.22)
set(CMAKE_TOOLCHAIN_FILE "${CMAKE_CURRENT_LIST_DIR}/cmake/arm-none-eabi-gcc.cmake")
project(m3508_can1_test C ASM)

set(CMAKE_C_STANDARD 11)
set(CPU_FLAGS -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard)
set(COMMON_FLAGS ${CPU_FLAGS} -ffunction-sections -fdata-sections -Wall -Wextra -Werror)

set(SOURCES
    Core/Src/main.c
    Core/Src/can.c
    Core/Src/usart.c
    Core/Src/gpio.c
    Core/Src/stm32f4xx_it.c
    Core/Src/stm32f4xx_hal_msp.c
    Core/Src/system_stm32f4xx.c
    Core/Src/startup_stm32f407xx_gcc.c
    Core/Src/syscalls.c
    Core/Src/tim.c
    Core/Src/freertos.c
    Core/Src/stm32f4xx_hal_timebase_tim.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_can.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_cortex.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma_ex.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_exti.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash_ex.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash_ramfunc.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_gpio.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr_ex.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc_ex.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_uart.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim_ex.c
    Middlewares/Third_Party/FreeRTOS/Source/croutine.c
    Middlewares/Third_Party/FreeRTOS/Source/event_groups.c
    Middlewares/Third_Party/FreeRTOS/Source/list.c
    Middlewares/Third_Party/FreeRTOS/Source/queue.c
    Middlewares/Third_Party/FreeRTOS/Source/stream_buffer.c
    Middlewares/Third_Party/FreeRTOS/Source/tasks.c
    Middlewares/Third_Party/FreeRTOS/Source/timers.c
    Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2/cmsis_os2.c
    Middlewares/Third_Party/FreeRTOS/Source/portable/MemMang/heap_4.c
    Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F/port.c
    App/Bsp/bsp_can.c
    App/Bsp/bsp_led.c
    App/Bsp/bsp_serial.c
    App/Bsp/bsp_swuart.c
    App/Bsp/bsp_buzzer.c
    App/Bsp/bsp_servo.c
    App/Bsp/bsp_comm.c
    App/Devices/dvc_m3508.c
    App/Control/alg_math.c
    App/Control/alg_pid.c
    App/Control/alg_kinematics.c
    App/App/app_system.c
    App/App/app_track.c
    App/App/app_motor.c
    App/App/app_console.c
    App/App/app_led.c
    App/App/app_buzzer.c
    App/App/app_report.c
    App/App/app_wrist.c
    App/App/app_kin.c
    App/App/app_grip.c
    App/App/app_prog.c
    App/App/app_prog_data.c
    App/App/app_comm.c
    App/App/app_do.c
    App/App/app_comm_data.c
    App/App/app_params_apply.c
    App/Params/app_params.c
        App/App/app_comm.c
)

# 当前入口是 RA 的 Core/Src/main.c + FreeRTOS（HAL_Init -> SystemClock_Config -> MX_*_Init -> osKernelInitialize -> MX_FREERTOS_Init -> osKernelStart）

add_executable(${PROJECT_NAME}.elf ${SOURCES})
target_include_directories(${PROJECT_NAME}.elf PRIVATE
    Core/Inc
    Drivers/STM32F4xx_HAL_Driver/Inc
    Drivers/STM32F4xx_HAL_Driver/Inc/Legacy
    Drivers/CMSIS/Device/ST/STM32F4xx/Include
    Drivers/CMSIS/Include
    App/Bsp
    App/Devices
    App/Control
    App/App
    App/Params
    Middlewares/Third_Party/FreeRTOS/Source/include
    Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2
    Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F
)
target_compile_definitions(${PROJECT_NAME}.elf PRIVATE USE_HAL_DRIVER STM32F407xx)
target_compile_options(${PROJECT_NAME}.elf PRIVATE ${CPU_FLAGS} -ffunction-sections -fdata-sections -Og -g3)

set(APP_SOURCES
    Core/Src/startup_stm32f407xx_gcc.c
    Core/Src/syscalls.c
    Core/Src/main.c
)
set_source_files_properties(${APP_SOURCES} PROPERTIES
    COMPILE_OPTIONS "-Wall;-Wextra;-Werror"
)

set(HAL_SOURCES ${SOURCES})
list(FILTER HAL_SOURCES EXCLUDE REGEX "^Core/Src/(startup_stm32f407xx_gcc|syscalls|main)\\.c$")
set_source_files_properties(${HAL_SOURCES} PROPERTIES
    COMPILE_OPTIONS "-Wall;-Wextra;-Wno-unused-parameter"
)
target_link_options(${PROJECT_NAME}.elf PRIVATE
    ${CPU_FLAGS}
    -T${CMAKE_CURRENT_LIST_DIR}/STM32F407IGHX_FLASH.ld
    -Wl,-Map=${PROJECT_NAME}.map,--cref
    -Wl,--gc-sections
    -Wl,--no-warn-rwx-segments
    --specs=nano.specs
    --specs=nosys.specs
)

add_custom_command(TARGET ${PROJECT_NAME}.elf POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${PROJECT_NAME}.elf> ${PROJECT_NAME}.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${PROJECT_NAME}.elf> ${PROJECT_NAME}.bin
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${PROJECT_NAME}.elf>
)