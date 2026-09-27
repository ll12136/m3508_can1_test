[CmdletBinding()]
param(
    [ValidateSet('Prepare','Ozone','OzoneDownload','OzoneRun','Clion')][string]$Mode = 'Prepare',
    [string]$ProjectDir = (Get-Location).Path,
    [switch]$SkipBuild,
    [string[]]$Watch,
    [switch]$OpenClion
)
$ErrorActionPreference = 'Stop'
Import-Module (Join-Path $PSScriptRoot 'Stm32-ProjectTools.psm1') -Force
$project = (Resolve-Path -LiteralPath $ProjectDir).Path
$config = Get-Stm32WorkflowConfig -ProjectDir $project
if (-not $Watch -or $Watch.Count -eq 0) { $Watch = @($config.WatchExpressions) }
if ($Mode -eq 'Prepare' -or $Mode -eq 'Clion') {
    Assert-Stm32WorkflowEnvironment -Config $config -RequireClion
} else {
    Assert-Stm32WorkflowEnvironment -Config $config -RequireClion -RequireOzone
}
$common = @{ ProjectDir=$project }

if ($Mode -eq 'Prepare') {
    Write-Host '[1/5] Environment check passed.'
    & cmake --preset $config.BuildPreset -S $project
    if ($LASTEXITCODE -ne 0) { throw "CMake configure failed with exit code $LASTEXITCODE." }
    Write-Host '[2/5] CMake configuration generated.'
    & cmake --build --preset $config.BuildPreset
    if ($LASTEXITCODE -ne 0) { throw "CMake build failed with exit code $LASTEXITCODE." }
    Write-Host '[3/5] Firmware build completed.'
    & (Join-Path $PSScriptRoot 'Setup-ClionOpenOcd.ps1') @common
    if ($LASTEXITCODE -ne 0) { throw "CLion configuration failed with exit code $LASTEXITCODE." }
    Write-Host '[4/5] CLion configuration generated.'
    & (Join-Path $PSScriptRoot 'Test-Stm32Workflow.ps1') @common
    if ($LASTEXITCODE -ne 0) { throw "Workflow verification failed with exit code $LASTEXITCODE." }
    Write-Host '[5/5] Whole-project configuration verified. No debugger was started.'
    return
}

if ($Mode -eq 'Clion') {
    & (Join-Path $PSScriptRoot 'Setup-ClionOpenOcd.ps1') @common -OpenClion:$OpenClion
    exit $LASTEXITCODE
}
$download = $Mode -in @('OzoneDownload','OzoneRun')
$run = $Mode -eq 'OzoneRun'
& (Join-Path $PSScriptRoot 'Open-Ozone.ps1') @common -SkipBuild:$SkipBuild -Watch $Watch -ConnectMode $(if ($download) {'DownloadReset'} else {'AttachHalt'}) -RunAfterConnect:$run
exit $LASTEXITCODE
