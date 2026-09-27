@echo off
setlocal
cd /d "%~dp0"
pwsh.exe -NoLogo -NoProfile -ExecutionPolicy Bypass -File "%~dp0tools\Setup-ClionOpenOcd.ps1" -ProjectDir "%~dp0" -Probe cmsis-dap -ConfigurationName "STM32 OpenOCD" -OpenClion
if errorlevel 1 (
  echo.
  echo Configuration failed. Review the error above.
  pause
  exit /b 1
)
echo.
echo CLion OpenOCD configuration completed.
pause
