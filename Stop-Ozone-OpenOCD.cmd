@echo off
setlocal
set "PROJECT_DIR=%~dp0"
if not "%~1"=="" set "PROJECT_DIR=%~f1"
pwsh.exe -NoLogo -NoProfile -ExecutionPolicy Bypass -File "%~dp0tools\Stop-OzoneOpenOcd.ps1" -ProjectDir "%PROJECT_DIR%"
if errorlevel 1 pause
