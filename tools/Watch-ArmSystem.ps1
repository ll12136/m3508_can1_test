<#
    盯着 arm_system 的「已接受命令 / 忽略字节」计数和两个轴的实时状态，
    用来判断串口命令到底有没有进到单片机。

    典型用法：先把 OpenOCD 跑起来，再执行本脚本（后台也行），
    然后去串口助手发命令，看 acc/ign 有没有变化：
        acc 涨  -> 命令收到了，是有效的 0x01/0x02/0x03
        ign 涨  -> 字节收到了但不在 0x01~0x03（多半发成了 ASCII "01"）
        都不动  -> 一个字节都没进来，问题在接线/端口/波特率

    用法： pwsh -File tools\Watch-ArmSystem.ps1 -Samples 200 -IntervalMs 500
#>
param(
    [int]$Samples = 200,
    [int]$IntervalMs = 500,
    [int]$Port = 4444
)

$MOTOR_SIZE  = 112

# 变量地址每次从 ELF 里查，避免改了代码以后地址变了还在读旧地址。
$nm  = 'D:\CLT\STM32CubeCLT_1.18.0\GNU-tools-for-STM32\bin\arm-none-eabi-nm.exe'
$elf = 'D:\RCup\m3508_can1_test\build\agent-firmware\app.elf'
$sym = @{}
if (Test-Path $elf) {
    & $nm $elf | ForEach-Object {
        if ($_ -match '^([0-9a-fA-F]{8})\s+(\S)\s+(\S+)$') { $sym[$Matches[3]] = [uint32]('0x' + $Matches[1]) }
    }
}
foreach ($needed in 'motor', 'arm_system', 'arm_first_axis_mode') {
    if (-not $sym.ContainsKey($needed)) { throw "ELF 里找不到符号 $needed（先跑 tools\Build-AgentFirmware.ps1）" }
}
$MOTOR_BASE  = $sym['motor']
$SYSTEM_BASE = $sym['arm_system']
$MODE_BASE   = $sym['arm_first_axis_mode']

function Send-Cmd {
    param($Stream, [string]$Command)
    $b = [System.Text.Encoding]::ASCII.GetBytes($Command + "`n")
    $Stream.Write($b, 0, $b.Length); $Stream.Flush()
}

function Read-Resp {
    param($Stream, [int]$SettleMs = 350, [int]$MaxMs = 2500)
    $buf = New-Object byte[] 65536
    $sb = New-Object System.Text.StringBuilder
    Start-Sleep -Milliseconds $SettleMs
    $deadline = (Get-Date).AddMilliseconds($MaxMs)
    while ((Get-Date) -lt $deadline) {
        while ($Stream.DataAvailable) {
            $n = $Stream.Read($buf, 0, $buf.Length)
            if ($n -le 0) { break }
            [void]$sb.Append([System.Text.Encoding]::ASCII.GetString($buf, 0, $n))
        }
        if ($sb.ToString() -match '> \s*$') { break }
        Start-Sleep -Milliseconds 25
    }
    return $sb.ToString()
}

function Get-Bytes {
    param([string]$Text, [int]$ByteCount)
    $bytes = New-Object byte[] $ByteCount
    $filled = 0
    foreach ($m in [regex]::Matches($Text, '(?<![\w])([0-9a-fA-F]{8})(?![\w])')) {
        if ($filled + 4 -gt $ByteCount) { break }
        $w = [uint32]('0x' + $m.Groups[1].Value)
        $bytes[$filled++] = [byte]($w -band 0xFF)
        $bytes[$filled++] = [byte](($w -shr 8) -band 0xFF)
        $bytes[$filled++] = [byte](($w -shr 16) -band 0xFF)
        $bytes[$filled++] = [byte](($w -shr 24) -band 0xFF)
    }
    return ,$bytes
}

$client = New-Object System.Net.Sockets.TcpClient('127.0.0.1', $Port)
$stream = $client.GetStream()
Start-Sleep -Milliseconds 300
[void](Read-Resp $stream 200 800)
Send-Cmd $stream 'echo off'
[void](Read-Resp $stream 300 800)

$lastAcc = -1
try {
    for ($s = 0; $s -lt $Samples; $s++) {
        Send-Cmd $stream ('mdw 0x{0:x8} {1}' -f $MOTOR_BASE, ($MOTOR_SIZE * 2 / 4))
        $m = Get-Bytes (Read-Resp $stream) ($MOTOR_SIZE * 2)
        Send-Cmd $stream ('mdw 0x{0:x8} 6' -f $SYSTEM_BASE)
        $a = Get-Bytes (Read-Resp $stream) 24
        Send-Cmd $stream ('mdw 0x{0:x8} 1' -f $MODE_BASE)
        $mode = (Get-Bytes (Read-Resp $stream) 4)[0]

        $acc = [BitConverter]::ToInt32($a, 8)
        $ign = [BitConverter]::ToInt32($a, 12)
        $seq = $a[1]; $pend = $a[3]; $pose = $a[4]

        $tag = ''
        if ($acc -ne $lastAcc) { $tag = '   <<<<< 收到新命令!'; $lastAcc = $acc }

        $line = '{0}  acc={1,-3} ign={2,-3} seq={3} pend={4} pose={5} mode={6}' -f `
            (Get-Date).ToString('HH:mm:ss'), $acc, $ign, $seq, $pend, $pose, $mode
        foreach ($i in 0, 1) {
            $o = $i * $MOTOR_SIZE
            $line += ' | {0} err={1,-6} spd={2,-5} cur={3,-6} curM={4,-6} st={5}' -f `
                $(if ($i -eq 0) { '大臂' } else { '小臂' }), `
                [BitConverter]::ToInt32($m, $o + 68), `
                [BitConverter]::ToInt16($m, $o + 18), `
                [BitConverter]::ToInt16($m, $o + 28), `
                [BitConverter]::ToInt16($m, $o + 24), `
                $m[$o]
        }
        if ($acc -ne $lastAcc -and $lastAcc -ge 0) { }
        Write-Host ($line + $tag) -ForegroundColor $(if ($tag) { 'Green' } elseif ($ign -gt 0) { 'Yellow' } else { 'Gray' })
        Start-Sleep -Milliseconds $IntervalMs
    }
} finally {
    $client.Close()
}
