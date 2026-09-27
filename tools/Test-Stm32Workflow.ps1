[CmdletBinding()]
param(
    [string]$ProjectDir = (Split-Path $PSScriptRoot -Parent),
    [switch]$IncludeOzone
)
$ErrorActionPreference = 'Stop'
Import-Module (Join-Path $PSScriptRoot 'Stm32-ProjectTools.psm1') -Force
$project = (Resolve-Path -LiteralPath $ProjectDir).Path
$info = Get-Stm32ProjectInfo -ProjectDir $project
$config = Get-Stm32WorkflowConfig -ProjectDir $project
$buildDir = Join-Path $project "build\$($config.BuildPreset)"
$safeConfigurationName = ($config.ConfigurationName -replace '[^A-Za-z0-9_.-]', '_')
$runConfig = Join-Path $project ".run\$safeConfigurationName.run.xml"
$artifacts = @(
    (Join-Path $buildDir "$($info.ProjectName).elf"),
    (Join-Path $buildDir "$($info.ProjectName).bin"),
    (Join-Path $buildDir "$($info.ProjectName).map")
)
foreach ($artifact in $artifacts) {
    if (-not (Test-Path -LiteralPath $artifact -PathType Leaf)) { throw "Missing build artifact: $artifact" }
    if ((Get-Item -LiteralPath $artifact).Length -eq 0) { throw "Empty build artifact: $artifact" }
}
if (-not (Test-Path -LiteralPath $runConfig -PathType Leaf)) { throw "Missing CLion run configuration: $runConfig" }
[xml]$runXml = Get-Content -LiteralPath $runConfig -Raw
$openOcdNode = $runXml.component.configuration.openocd
if ([int]$openOcdNode.'gdb-port' -ne [int]$config.GdbPort -or
    [int]$openOcdNode.'telnet-port' -ne [int]$config.TelnetPort) {
    throw 'CLion OpenOCD ports do not match the shared workflow configuration.'
}
if ($IncludeOzone) {
    $jdebug = Join-Path $project "ozone\$($info.ProjectName).jdebug"
    $required = @(
        @{ Path=$jdebug; Text="Project.SetHostIF (`"GDB_Server`", `"localhost:$($config.GdbPort)`")" },
        @{ Path=$jdebug; Text='Debug.SetConnectMode (CM_ATTACH_HALT)' },
        @{ Path=$jdebug; Text='OZONE_TARGET_CONNECTED' }
    )
    foreach ($expression in $config.WatchExpressions) {
        $required += @{ Path=$jdebug; Text="OZONE_WATCH_ADDED:$expression" }
    }
    foreach ($item in $required) {
        if (-not (Test-Path -LiteralPath $item.Path -PathType Leaf)) { throw "Missing generated file: $($item.Path)" }
        if (-not (Select-String -LiteralPath $item.Path -SimpleMatch $item.Text -Quiet)) {
            throw "Missing expected marker '$($item.Text)' in $($item.Path)"
        }
    }
    if (Select-String -LiteralPath $jdebug -SimpleMatch 'Debug.Continue' -Quiet) {
        throw 'Prepare generated an unsafe Ozone configuration containing Debug.Continue().'
    }
}
Write-Host $(if ($IncludeOzone) { 'STM32 workflow static verification passed (CLion + Ozone).' } else { 'STM32 workflow static verification passed (CLion + OpenOCD).' })
