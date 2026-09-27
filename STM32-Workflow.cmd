@echo off
setlocal
set "MODE=%~1"
if "%MODE%"=="" set "MODE=Prepare"
pwsh.exe -NoLogo -NoProfile -ExecutionPolicy Bypass -File "%~dp0tools\Invoke-Stm32Workflow.ps1" -ProjectDir "%~dp0" -Mode "%MODE%"
if errorlevel 1 pause
