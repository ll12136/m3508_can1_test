Set-StrictMode -Version Latest

function Get-Stm32WorkflowConfig {
    [CmdletBinding()]
    param([Parameter(Mandatory)][string]$ProjectDir)

    $project = (Resolve-Path -LiteralPath $ProjectDir).Path
    $configPath = Join-Path $project 'tools\Stm32-WorkflowConfig.psd1'
    Assert-Stm32File $configPath 'STM32 workflow configuration'
    $config = Import-PowerShellDataFile -LiteralPath $configPath

    $requiredKeys = @(
        'BuildPreset', 'Probe', 'AdapterSpeedKhz', 'GdbPort', 'TclPort',
        'TelnetPort', 'ConfigurationName', 'WatchExpressions', 'OpenOcdExe',
        'OzoneExe', 'ClionExe', 'ClionConfigDir'
    )
    foreach ($key in $requiredKeys) {
        if (-not $config.ContainsKey($key) -or $null -eq $config[$key] -or
            ($key -notin @('OzoneExe') -and $config[$key] -is [string] -and [string]::IsNullOrWhiteSpace($config[$key]))) {
            throw "Missing required workflow setting '$key' in $configPath."
        }
    }
    return $config
}

function Assert-Stm32WorkflowEnvironment {
    [CmdletBinding()]
    param(
        [Parameter(Mandatory)][hashtable]$Config,
        [switch]$RequireClion,
        [switch]$RequireOzone
    )

    if ($PSVersionTable.PSVersion.Major -lt 7) {
        throw "PowerShell 7 or newer is required; found $($PSVersionTable.PSVersion)."
    }
    foreach ($command in @('cmake', 'ninja', 'arm-none-eabi-gcc')) {
        if (-not (Get-Command $command -ErrorAction SilentlyContinue)) {
            throw "Required command is not available on PATH: $command"
        }
    }
    Assert-Stm32File $Config.OpenOcdExe 'OpenOCD executable'
    if ($RequireOzone) { Assert-Stm32File $Config.OzoneExe 'Ozone executable' }
    if ($RequireClion) { Assert-Stm32File $Config.ClionExe 'CLion executable' }
}

function Assert-Stm32File {
    param([string]$Path, [string]$Description)
    if (-not (Test-Path -LiteralPath $Path -PathType Leaf)) {
        throw "$Description not found: $Path"
    }
}

function Get-Stm32ProjectInfo {
    [CmdletBinding()]
    param(
        [Parameter(Mandatory)][string]$ProjectDir,
        [string]$Device,
        [string]$Stm32Family,
        [string]$CMakeTarget,
        [string]$BuildPreset = 'debug',
        [string]$ElfPath
    )

    $project = (Resolve-Path -LiteralPath $ProjectDir).Path
    Assert-Stm32File (Join-Path $project 'CMakeLists.txt') 'CMake project'
    $iocFiles = @(Get-ChildItem -LiteralPath $project -File -Filter '*.ioc')
    if ((-not $Device -or -not $Stm32Family) -and $iocFiles.Count -ne 1) {
        throw "Auto-detection requires exactly one .ioc file; found $($iocFiles.Count)."
    }

    if (-not $Stm32Family) {
        $line = Get-Content -LiteralPath $iocFiles[0].FullName |
            Where-Object { $_ -match '^Mcu\.Family=STM32(.+)$' } | Select-Object -First 1
        if (-not $line) { throw "Cannot read Mcu.Family from $($iocFiles[0].FullName)." }
        $code = ([regex]::Match($line, '^Mcu\.Family=STM32(.+)$')).Groups[1].Value.ToLowerInvariant()

        # CubeMX family names and OpenOCD target filenames are not perfectly
        # uniform. Keep this translation table broad; Get-OpenOcdInfo performs
        # the final existence check against the installed OpenOCD package.
        $families = @{
            f0='stm32f0x'; f1='stm32f1x'; f2='stm32f2x'; f3='stm32f3x'; f4='stm32f4x'; f7='stm32f7x'
            g0='stm32g0x'; g4='stm32g4x'; h5='stm32h5x'; h7='stm32h7x'; l0='stm32l0'; l1='stm32l1'
            l4='stm32l4x'; l5='stm32l5x'; u0='stm32u0x'; u5='stm32u5x'; wb='stm32wbx'; wl='stm32wlx'
            mp1='stm32mp15x'; mp13='stm32mp13x'; wba='stm32wba'; w108='stm32w108xx'; x5='stm32x5x'
        }
        if ($families.ContainsKey($code)) {
            $Stm32Family = $families[$code]
        } else {
            $config = Get-Stm32WorkflowConfig -ProjectDir $project
            $scripts = if ($config.OpenOcdScriptsDir) { $config.OpenOcdScriptsDir } else {
                Join-Path (Split-Path (Split-Path $config.OpenOcdExe -Parent) -Parent) 'share\openocd\scripts'
            }
            $candidate = Get-ChildItem -LiteralPath (Join-Path $scripts 'target') -Filter "stm32$code*.cfg" -File -ErrorAction SilentlyContinue |
                Where-Object { $_.BaseName -notmatch 'common|dual_bank' } | Select-Object -First 1
            if ($candidate) { $Stm32Family = $candidate.BaseName }
            else { throw "No automatic OpenOCD target mapping for CubeMX family 'STM32$code'. Pass -Stm32Family explicitly after checking target/*.cfg." }
        }
    }

    if (-not $Device) {
        $line = Get-Content -LiteralPath $iocFiles[0].FullName |
            Where-Object { $_ -match '^Mcu\.UserName=(.+)$' } | Select-Object -First 1
        if (-not $line) { throw "Cannot read Mcu.UserName from $($iocFiles[0].FullName)." }
        $Device = ([regex]::Match($line, '^Mcu\.UserName=(.+)$')).Groups[1].Value
        $Device = $Device -replace '[Hh][Xx]$', '' -replace '[TtUuYy][Xx]$', '' -replace '[Xx]$', ''
    }

    $projectLine = Get-Content -LiteralPath (Join-Path $project 'CMakeLists.txt') |
        Where-Object { $_ -match '^\s*project\(([^ )]+)' } | Select-Object -First 1
    if (-not $projectLine) { throw 'Cannot auto-detect the CMake project name.' }
    $projectName = ([regex]::Match($projectLine, '^\s*project\(([^ )]+)')).Groups[1].Value
    if (-not $CMakeTarget) { $CMakeTarget = "$projectName.elf" }

    if (-not $ElfPath) {
        $named = @(Get-ChildItem -LiteralPath (Join-Path $project 'build') -Recurse -File -Filter $CMakeTarget -ErrorAction SilentlyContinue |
            Sort-Object LastWriteTime -Descending)
        if ($named.Count -gt 0) { $ElfPath = $named[0].FullName }
    }

    [pscustomobject]@{
        ProjectDir = $project; ProjectName = $projectName; Device = $Device
        Stm32Family = $Stm32Family; CMakeTarget = $CMakeTarget
        BuildPreset = $BuildPreset; ElfPath = $ElfPath
    }
}

function Get-OpenOcdInfo {
    [CmdletBinding()]
    param(
        [Parameter(Mandatory)][string]$OpenOcdExe,
        [string]$OpenOcdScriptsDir,
        [Parameter(Mandatory)][string]$Stm32Family,
        [ValidateSet('cmsis-dap','stlink','jlink')][string]$Probe = 'cmsis-dap'
    )
    Assert-Stm32File $OpenOcdExe 'OpenOCD executable'
    if (-not $OpenOcdScriptsDir) {
        $root = Split-Path (Split-Path $OpenOcdExe -Parent) -Parent
        $OpenOcdScriptsDir = Join-Path $root 'share\openocd\scripts'
    }
    $scripts = (Resolve-Path -LiteralPath $OpenOcdScriptsDir).Path
    $probeConfig = "interface/$Probe.cfg"
    Assert-Stm32File (Join-Path $scripts ($probeConfig -replace '/', '\')) 'OpenOCD probe config'
    Assert-Stm32File (Join-Path $scripts "target\$Stm32Family.cfg") 'OpenOCD target config'
    [pscustomobject]@{ Exe=$OpenOcdExe; ScriptsDir=$scripts; ProbeConfig=$probeConfig; TargetConfig="target/$Stm32Family.cfg" }
}

Export-ModuleMember -Function Assert-Stm32File,Get-Stm32WorkflowConfig,Assert-Stm32WorkflowEnvironment,Get-Stm32ProjectInfo,Get-OpenOcdInfo
