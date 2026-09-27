[CmdletBinding()]
param(
    [ValidateSet('Enable', 'Disable')]
    [string]$Action,
    [string]$InstanceId = 'USB\VID_FAED&PID_4873&MI_00\8&3A24895D&0&0000',
    [string]$ResultFile = "$env:TEMP\daplink-v2-interface-result.txt"
)

$ErrorActionPreference = 'Stop'
$output = if ($Action -eq 'Disable') {
    & pnputil.exe /disable-device $InstanceId 2>&1
} else {
    & pnputil.exe /enable-device $InstanceId 2>&1
}
$exitCode = $LASTEXITCODE
[System.IO.File]::WriteAllLines($ResultFile, @($output) + "ExitCode=$exitCode")
exit $exitCode
