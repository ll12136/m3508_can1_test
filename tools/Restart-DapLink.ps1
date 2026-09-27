[CmdletBinding()]
param(
    [string]$InstanceId = 'USB\VID_FAED&PID_4873\D8EC1AF8',
    [string]$ResultFile = "$env:TEMP\restart-daplink-result.txt",
    [switch]$Reenumerate
)

$ErrorActionPreference = 'Stop'
$output = [System.Collections.Generic.List[string]]::new()

if ($Reenumerate) {
    $output.AddRange([string[]]@(& pnputil.exe /disable-device $InstanceId 2>&1))
    if ($LASTEXITCODE -ne 0) {
        [System.IO.File]::WriteAllLines($ResultFile, @($output) + "DisableExitCode=$LASTEXITCODE")
        exit $LASTEXITCODE
    }
    Start-Sleep -Seconds 2
    $output.AddRange([string[]]@(& pnputil.exe /enable-device $InstanceId 2>&1))
    $exitCode = $LASTEXITCODE
} else {
    $output.AddRange([string[]]@(& pnputil.exe /restart-device $InstanceId 2>&1))
    $exitCode = $LASTEXITCODE
}

[System.IO.File]::WriteAllLines($ResultFile, @($output) + "ExitCode=$exitCode")
exit $exitCode
