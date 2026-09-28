<#
    无 ninja / 无 cmake 的手工编译脚本。

    本机上 ninja 会被环境限制卡住，所以这里直接用 arm-none-eabi-gcc
    逐个编译再链接，产出可直接烧录的三个文件：

        build/agent-firmware/app.elf
        build/agent-firmware/app.hex   <- Ozone / ST-Link Utility 烧这个
        build/agent-firmware/app.bin

    源文件列表、宏定义、编译选项与 CMakeLists.txt 保持一致
    （应用层源码带 -Werror，HAL 层带 -Wno-unused-parameter）。

    用法：  pwsh -File tools\Build-AgentFirmware.ps1
#>
$ErrorActionPreference = 'Stop'

$root    = Split-Path -Parent $PSScriptRoot          # m3508_can1_test
$bin     = 'D:\CLT\STM32CubeCLT_1.18.0\GNU-tools-for-STM32\bin'
$gcc     = Join-Path $bin 'arm-none-eabi-gcc.exe'
$objcopy = Join-Path $bin 'arm-none-eabi-objcopy.exe'
$size    = Join-Path $bin 'arm-none-eabi-size.exe'

$out    = Join-Path $root 'build\agent-firmware'
$objdir = Join-Path $out 'obj'
New-Item -ItemType Directory -Force -Path $objdir | Out-Null

# 应用层源码：严格要求零警告
$appSources = @(
    'Core/Src/app_main.c'
    'Core/Src/app_config.c'
    'Core/Src/can_port.c'
    'Core/Src/motor_control.c'
    'Core/Src/arm_system.c'
    'Core/Src/servo_control.c'
    'Core/Src/stepper_control.c'
    'Core/Src/app_peripherals.c'
    'Core/Src/app_interrupts.c'
    'Core/Src/startup_stm32f407xx_gcc.c'
    'Core/Src/syscalls.c'
)
# HAL / 板级源码
$halSources = @(
    'Core/Src/gpio.c'
    'Core/Src/stm32f4xx_hal_msp.c'
    'Core/Src/system_stm32f4xx.c'
    'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal.c'
    'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_can.c'
    'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_cortex.c'
    'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma.c'
    'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma_ex.c'
    'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_exti.c'
    'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash.c'
    'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash_ex.c'
    'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash_ramfunc.c'
    'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_gpio.c'
    'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr.c'
    'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr_ex.c'
    'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc.c'
    'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc_ex.c'
    'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_uart.c'
    'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim.c'
    'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim_ex.c'
)

$includeFlags = @(
    (Join-Path $root 'Core\Inc')
    (Join-Path $root 'Drivers\STM32F4xx_HAL_Driver\Inc')
    (Join-Path $root 'Drivers\STM32F4xx_HAL_Driver\Inc\Legacy')
    (Join-Path $root 'Drivers\CMSIS\Device\ST\STM32F4xx\Include')
    (Join-Path $root 'Drivers\CMSIS\Include')
) | ForEach-Object { "-I$_" }

$commonFlags = @(
    '-mcpu=cortex-m4', '-mthumb', '-mfpu=fpv4-sp-d16', '-mfloat-abi=hard'
    '-ffunction-sections', '-fdata-sections', '-Og', '-g3'
    '-DUSE_HAL_DRIVER', '-DSTM32F407xx'
) + $includeFlags

$objects = @()
foreach ($src in ($appSources + $halSources)) {
    $strict = $appSources -contains $src
    $obj = Join-Path $objdir ((Split-Path $src -Leaf) + '.o')
    $flags = $commonFlags + @('-Wall', '-Wextra')
    $flags += ($strict ? '-Werror' : '-Wno-unused-parameter')
    Write-Host "CC  $src"
    & $gcc @flags -c (Join-Path $root $src) -o $obj
    if ($LASTEXITCODE -ne 0) { throw "compile failed: $src" }
    $objects += $obj
}

$elf = Join-Path $out 'app.elf'
$mapFile = Join-Path $out 'app.map'
$linkerScript = Join-Path $root 'STM32F407IGHX_FLASH.ld'
Write-Host 'LD  app.elf'
& $gcc @commonFlags @objects `
    "-T$linkerScript" `
    '-Wl,--gc-sections' '-Wl,--no-warn-rwx-segments' `
    '--specs=nano.specs' '--specs=nosys.specs' `
    "-Wl,-Map=$mapFile" -o $elf
if ($LASTEXITCODE -ne 0) { throw 'link failed' }

& $objcopy -O ihex   $elf (Join-Path $out 'app.hex')
& $objcopy -O binary $elf (Join-Path $out 'app.bin')
& $size $elf
Write-Host "OK  -> $out"
