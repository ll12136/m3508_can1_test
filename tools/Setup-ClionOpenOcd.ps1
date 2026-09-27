[CmdletBinding()]
param(
    [string]$ProjectDir = (Get-Location).Path,

    [ValidateSet('cmsis-dap', 'stlink', 'jlink')]
    [string]$Probe = 'cmsis-dap',

    [string]$Stm32Family,

    [string]$CMakeTarget,

    [string]$CMakeProfile,
    [string]$ConfigurationName,
    [Nullable[int]]$AdapterSpeedKhz,
    [Nullable[int]]$GdbPort,
    [Nullable[int]]$TelnetPort,
    [string]$OpenOcdExe,
    [string]$OpenOcdScriptsDir,
    [string]$ClionExe,
    [string]$ClionConfigDir,
    [switch]$OpenClion
)

$ErrorActionPreference = 'Stop'
Import-Module (Join-Path $PSScriptRoot 'Stm32-ProjectTools.psm1') -Force
$workflowConfig = Get-Stm32WorkflowConfig -ProjectDir $ProjectDir
if (-not $PSBoundParameters.ContainsKey('Probe')) { $Probe = $workflowConfig.Probe }
if (-not $CMakeProfile) { $CMakeProfile = $workflowConfig.BuildPreset }
if (-not $ConfigurationName) { $ConfigurationName = $workflowConfig.ConfigurationName }
if ($null -eq $AdapterSpeedKhz) { $AdapterSpeedKhz = $workflowConfig.AdapterSpeedKhz }
if ($null -eq $GdbPort) { $GdbPort = $workflowConfig.GdbPort }
if ($null -eq $TelnetPort) { $TelnetPort = $workflowConfig.TelnetPort }
if (-not $OpenOcdExe) { $OpenOcdExe = $workflowConfig.OpenOcdExe }
if (-not $OpenOcdScriptsDir) { $OpenOcdScriptsDir = $workflowConfig.OpenOcdScriptsDir }
if (-not $ClionExe) { $ClionExe = $workflowConfig.ClionExe }
if (-not $ClionConfigDir) { $ClionConfigDir = $workflowConfig.ClionConfigDir }
Assert-Stm32WorkflowEnvironment -Config $workflowConfig -RequireClion

$runningClion = Get-Process -Name 'clion64' -ErrorAction SilentlyContinue
if ($runningClion) {
    throw 'CLion is running. Close CLion before configuring OpenOCD so the IDE cannot overwrite its global settings on exit.'
}

function Assert-File([string]$Path, [string]$Description) {
    if (-not (Test-Path -LiteralPath $Path -PathType Leaf)) {
        throw "$Description not found: $Path"
    }
}

$projectInfo = Get-Stm32ProjectInfo -ProjectDir $ProjectDir -Stm32Family $Stm32Family -CMakeTarget $CMakeTarget -BuildPreset $CMakeProfile
$project = $projectInfo.ProjectDir
$Stm32Family = $projectInfo.Stm32Family
$CMakeTarget = $projectInfo.CMakeTarget
$openOcdInfo = Get-OpenOcdInfo -OpenOcdExe $OpenOcdExe -OpenOcdScriptsDir $OpenOcdScriptsDir -Stm32Family $Stm32Family -Probe $Probe
$probeConfig = $openOcdInfo.ProbeConfig
$targetConfig = $openOcdInfo.TargetConfig

$openOcdDir = Join-Path $project 'openocd'
$runDir = Join-Path $project '.run'
New-Item -ItemType Directory -Force -Path $openOcdDir, $runDir | Out-Null

$boardConfig = Join-Path $openOcdDir "$Probe-$Stm32Family.cfg"
$boardLines = @(
    "source [find $probeConfig]"
    'transport select swd'
    "adapter speed $AdapterSpeedKhz"
    'reset_config none'
    "source [find $targetConfig]"
)
[System.IO.File]::WriteAllLines($boardConfig, $boardLines, [System.Text.UTF8Encoding]::new($false))

$escapedName = [System.Security.SecurityElement]::Escape($ConfigurationName)
$escapedProject = [System.Security.SecurityElement]::Escape((Split-Path $project -Leaf))
$escapedTarget = [System.Security.SecurityElement]::Escape($CMakeTarget)
$escapedProfile = [System.Security.SecurityElement]::Escape($CMakeProfile)
$escapedBoard = [System.Security.SecurityElement]::Escape($boardConfig)
$runXml = @"
<component name="ProjectRunConfigurationManager">
  <configuration default="false" name="$escapedName" type="com.jetbrains.cidr.embedded.openocd.conf.type" factoryName="com.jetbrains.cidr.embedded.openocd.conf.factory" REDIRECT_INPUT="false" ELEVATE="false" USE_EXTERNAL_CONSOLE="false" EMULATE_TERMINAL="false" PASS_PARENT_ENVS_2="true" PROJECT_NAME="$escapedProject" TARGET_NAME="$escapedTarget" CONFIG_NAME="$escapedProfile" version="1" RUN_TARGET_PROJECT_NAME="$escapedProject" RUN_TARGET_NAME="$escapedTarget">
    <openocd version="1" gdb-port="$GdbPort" telnet-port="$TelnetPort" board-config="$escapedBoard" reset-type="INIT" download-type="UPDATED_ONLY">
      <debugger kind="GDB" isBundled="true" />
    </openocd>
    <method v="2">
      <option name="CLION.COMPOUND.BUILD" enabled="true" />
    </method>
  </configuration>
</component>
"@
$safeFileName = ($ConfigurationName -replace '[^A-Za-z0-9_.-]', '_')
$runFile = Join-Path $runDir "$safeFileName.run.xml"
[System.IO.File]::WriteAllText($runFile, $runXml, [System.Text.UTF8Encoding]::new($false))

$workspaceFile = Join-Path $project '.idea\workspace.xml'
if (Test-Path -LiteralPath $workspaceFile) {
    [xml]$workspace = Get-Content -LiteralPath $workspaceFile -Raw
    $runManager = $workspace.project.component | Where-Object name -EQ 'RunManager'
    if ($runManager) {
        $runManager.SetAttribute('selected', "OpenOCD 下载并运行.$ConfigurationName")
        $workspaceSettings = [System.Xml.XmlWriterSettings]::new()
        $workspaceSettings.Indent = $true
        $workspaceSettings.Encoding = [System.Text.UTF8Encoding]::new($false)
        $workspaceWriter = [System.Xml.XmlWriter]::Create($workspaceFile, $workspaceSettings)
        try { $workspace.Save($workspaceWriter) } finally { $workspaceWriter.Dispose() }
    }
}

$settingsDir = Join-Path $ClionConfigDir 'options\windows'
$settingsFile = Join-Path $settingsDir 'embedded-support.xml'
New-Item -ItemType Directory -Force -Path $settingsDir | Out-Null
if (Test-Path -LiteralPath $settingsFile) {
    [xml]$settings = Get-Content -LiteralPath $settingsFile -Raw
} else {
    [xml]$settings = '<application><component name="EmbeddedDevelopment" /></application>'
}
$component = $settings.application.component | Where-Object name -EQ 'EmbeddedDevelopment'
if (-not $component) {
    $component = $settings.CreateElement('component')
    $component.SetAttribute('name', 'EmbeddedDevelopment')
    [void]$settings.application.AppendChild($component)
}
$option = $component.option | Where-Object name -EQ 'openOcdLocation'
if (-not $option) {
    $option = $settings.CreateElement('option')
    $option.SetAttribute('name', 'openOcdLocation')
    [void]$component.AppendChild($option)
}
$option.SetAttribute('value', $OpenOcdExe)
$xmlSettings = [System.Xml.XmlWriterSettings]::new()
$xmlSettings.Indent = $true
$xmlSettings.Encoding = [System.Text.UTF8Encoding]::new($false)
$writer = [System.Xml.XmlWriter]::Create($settingsFile, $xmlSettings)
try { $settings.Save($writer) } finally { $writer.Dispose() }

Write-Host "Configured CLion OpenOCD:"
Write-Host "  Project : $project"
Write-Host "  Probe   : $Probe"
Write-Host "  Target  : $Stm32Family"
Write-Host "  CMake   : $CMakeProfile / $CMakeTarget"
Write-Host "  Run cfg : $runFile"
Write-Host 'Restart CLion if it was already running.'

if ($OpenClion) {
    Assert-File $ClionExe 'CLion executable'
    Start-Process -FilePath $ClionExe -ArgumentList $project
}
