cmake_minimum_required(VERSION 3.22)
set(CMAKE_TOOLCHAIN_FILE "${CMAKE_CURRENT_LIST_DIR}/cmake/arm-none-eabi-gcc.cmake")
project(m3508_can1_test C ASM)

set(CMAKE_C_STANDARD 11)
set(CPU_FLAGS -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard)
set(COMMON_FLAGS ${CPU_FLAGS} -ffunction-sections -fdata-sections -Wall -Wextra -Werror)

set(SOURCES
    Core/Src/app_main.c
    Core/Src/app_config.c
    Core/Src/can_port.c
    Core/Src/motor_control.c
    Core/Src/arm_system.c
    Core/Src/servo_control.c
    Core/Src/stepper_control.c
    Core/Src/app_peripherals.c
    Core/Src/gpio.c
    Core/Src/app_interrupts.c
    Core/Src/stm32f4xx_hal_msp.c
    Core/Src/system_stm32f4xx.c
    Core/Src/startup_stm32f407xx_gcc.c
    Core/Src/syscalls.c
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
        Core/Inc/pid.h
)

# ⚠ 不要往上面加 Core/Src/main.c！
#   那是最早 CubeMX 生成的旧入口，里面也有 main() / Error_Handler() /
#   SystemClock_Config()，和现在的入口 Core/Src/app_main.c 完全重复，
#   一旦一起编译就会报 "multiple definition of `main'"。
#   （Core/Src 下的 bsp_can.c / usart.c / pid.c / can.c / stm32f4xx_it.c
#     同理，都是旧方案的文件，不参与本工程的 CMake 构建。）

add_executable(${PROJECT_NAME}.elf ${SOURCES})
target_include_directories(${PROJECT_NAME}.elf PRIVATE
    Core/Inc
    Drivers/STM32F4xx_HAL_Driver/Inc
    Drivers/STM32F4xx_HAL_Driver/Inc/Legacy
    Drivers/CMSIS/Device/ST/STM32F4xx/Include
    Drivers/CMSIS/Include
)
target_compile_definitions(${PROJECT_NAME}.elf PRIVATE USE_HAL_DRIVER STM32F407xx)
target_compile_options(${PROJECT_NAME}.elf PRIVATE ${CPU_FLAGS} -ffunction-sections -fdata-sections -Og -g3)

set(APP_SOURCES
    Core/Src/app_main.c
    Core/Src/app_config.c
    Core/Src/can_port.c
    Core/Src/motor_control.c
    Core/Src/arm_system.c
    Core/Src/servo_control.c
    Core/Src/stepper_control.c
    Core/Src/app_peripherals.c
    Core/Src/app_interrupts.c
    Core/Src/startup_stm32f407xx_gcc.c
    Core/Src/syscalls.c
)
set_source_files_properties(${APP_SOURCES} PROPERTIES
    COMPILE_OPTIONS "-Wall;-Wextra;-Werror"
)

set(HAL_SOURCES ${SOURCES})
list(FILTER HAL_SOURCES EXCLUDE REGEX "^Core/Src/(app_main|can_port|motor_control|arm_system|stepper_control|app_peripherals|app_interrupts|startup_stm32f407xx_gcc)\\.c$")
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
