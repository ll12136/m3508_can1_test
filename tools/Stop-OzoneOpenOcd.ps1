[CmdletBinding()]
param([string]$ProjectDir = (Split-Path $PSScriptRoot -Parent))

$ErrorActionPreference = 'Stop'
$pidPath = Join-Path $ProjectDir 'ozone\runtime\openocd.pid'
if (-not (Test-Path -LiteralPath $pidPath -PathType Leaf)) {
    Write-Host 'No launcher-owned OpenOCD PID file was found.'
    return
}

$openOcdPid = 0
if (-not [int]::TryParse((Get-Content -LiteralPath $pidPath -Raw).Trim(), [ref]$openOcdPid)) {
    throw "Invalid PID file: $pidPath"
}
$process = Get-Process -Id $openOcdPid -ErrorAction SilentlyContinue
if ($process -and $process.ProcessName -eq 'openocd') {
    Stop-Process -Id $openOcdPid
    Write-Host "Stopped OpenOCD PID $openOcdPid."
} else {
    Write-Host "OpenOCD PID $openOcdPid is no longer running."
}
Remove-Item -LiteralPath $pidPath -Force -ErrorAction SilentlyContinue

