@{
    BuildPreset      = 'debug'
    Probe            = 'cmsis-dap'
    AdapterSpeedKhz  = 1000
    GdbPort          = 3333
    TclPort          = 6666
    TelnetPort       = 4444
    ConfigurationName = 'STM32 OpenOCD'
    WatchExpressions = @('motor', 'motor_target_encoder', 'motor_turn_count')

    OpenOcdExe       = 'D:\DevEnv\DevEnv\openocd-v0.12.0-i686-w64-mingw32\bin\openocd.exe'
    OpenOcdScriptsDir = $null
    OzoneExe         = 'C:\Program Files\SEGGER\Ozone\Ozone.exe'
    ClionExe         = 'D:\Clion\CLion 2025.2.4\bin\clion64.exe'
    ClionConfigDir   = 'C:\Users\LL\AppData\Roaming\JetBrains\CLion2025.2'
}
