<#
    烧录固件 + 运行态**非侵入**读取「视觉跟随链路」计数器（2026-10-16 新增）。

    为什么需要：跟随链路有 4 条【静默 return】路径（没进跟随就收目标 / X-Y 两帧超窗 /
    200ms 过期 / 死区或逆可达），而 0x22/0x23 是 need_resp=0 的高频帧**不回帧**——
    任一条发生时从外部看与"程序坏了"完全一样。本脚本把每条路径的计数读出来，
    直接判出断点在哪一环。计数器语义见 App/App/app_track.h 的「观测/日志」注释段。

    前提：另开一个终端跑 OpenOCD（本脚本不会自己启动它）：
        D:\DevEnv\DevEnv\openocd-v0.12.0-i686-w64-mingw32\bin\openocd.exe -f openocd\cmsis-dap-stm32f4.cfg

    用法：
        pwsh -File tools\Flash-And-ReadTrackStats.ps1              # 烧录 + 间隔读两遍
        pwsh -File tools\Flash-And-ReadTrackStats.ps1 -NoFlash     # 只读，不烧录

    判读速查：
        tk 不涨                  -> 1kHz 任务没在跑（最严重）
        rx=(0,0)                 -> 从没收到过跟随帧 => 断点在**臂之前**（视觉侧不产出/不下发/接线）
        in 涨而 ok 不涨          -> 收到了目标但**没在跟随**（先 motor on / 0x0D A1=1 或 0x02）
        dr 涨                    -> X/Y 两帧超过 APP_TRACK_PAIR_MS(20ms) => 上位机拆成两次发送了
        st 涨而 tx 不涨          -> 目标过期(>track_stale_ms) => 发送频率太低
        dd / ik 涨而 tx 不涨     -> 目标在死区内 / 逆解不可达
        tx 涨而臂不动            -> 断点在执行段（电机/驱动）
#>
param(
    [string]$Elf = '',
    [int]$Port = 4444,
    [int]$RunMs = 3000,
    [switch]$NoFlash
)
$ErrorActionPreference = 'Stop'

if (-not $Elf) {
    $Elf = Join-Path (Split-Path -Parent $PSScriptRoot) 'build\debug\m3508_can1_test.elf'
}
if (-not (Test-Path $Elf)) { throw "找不到 ELF: $Elf" }
$ElfForTcl = $Elf -replace '\\', '/'

# ---- 符号地址每次从 ELF 现取（改了代码地址就变，绝不写死） ----
$nm = 'D:\CLT\STM32CubeCLT_1.18.0\GNU-tools-for-STM32\bin\arm-none-eabi-nm.exe'
if (-not (Test-Path $nm)) { throw "找不到 arm-none-eabi-nm: $nm" }
$sym = @{}
foreach ($line in (& $nm $Elf)) {
    if ($line -match '^([0-9a-fA-F]{8})\s+\S\s+(\S+)$') { $sym[$Matches[2]] = [uint32]('0x' + $Matches[1]) }
}
$need = @('s_c_tick', 's_c_start_fail', 's_c_start_ok', 's_c_tx', 's_c_ikfail',
          's_c_dead', 's_c_stale', 's_c_inactive', 's_c_pair_drop', 's_c_pair_ok',
          's_c_rx23', 's_c_rx22', 's_dbg')
foreach ($k in $need) { if (-not $sym.ContainsKey($k)) { throw "ELF 里找不到符号 $k（先编译）" } }
$base = $sym['s_c_tick']
$count = [int](($sym['s_dbg'] - $base) / 4) + 1

$c = New-Object System.Net.Sockets.TcpClient('127.0.0.1', $Port)
$s = $c.GetStream()
$s.ReadTimeout = 500

function Send-Cmd([string]$cmd) {
    $b = [System.Text.Encoding]::ASCII.GetBytes($cmd + "`n")
    $s.Write($b, 0, $b.Length); $s.Flush()
}
function Read-All([int]$ms) {
    $sb = New-Object System.Text.StringBuilder
    $end = (Get-Date).AddMilliseconds($ms)
    $buf = New-Object byte[] 4096
    while ((Get-Date) -lt $end) {
        try { $n = $s.Read($buf, 0, $buf.Length); if ($n -gt 0) { [void]$sb.Append([System.Text.Encoding]::ASCII.GetString($buf, 0, $n)) } } catch { }
    }
    return $sb.ToString()
}
function Show-Counters([string]$title) {
    # ★ 注意：本函数的返回值必须**只有 tick 值**（供调用方做增量判断），
    #   所以打印语句一律用 Write-Host（走显示流），不能用 Write-Output（会混进返回值）。
    Write-Host "----- $title -----"
    Send-Cmd ('mdw 0x{0:x8} {1}' -f $base, $count)
    $txt = Read-All 2000

    # ★ 只取"数据行"冒号后面的字。**不做行首锚定** —— OpenOCD 的提示符 "> " 会
    #   和第一行数据挤在同一行，锚定 ^0x 会漏掉那一行（踩过）。
    $words = New-Object System.Collections.Generic.List[uint32]
    foreach ($ln in ($txt -split "`n")) {
        if ($ln -notmatch '0x') { continue }
        $i = $ln.IndexOf(':')
        if ($i -lt 0) { continue }
        foreach ($m in [regex]::Matches($ln.Substring($i + 1), '([0-9a-fA-F]{8})')) {
            $words.Add([uint32]('0x' + $m.Groups[1].Value))
        }
    }
    if ($words.Count -lt $count) { Write-Host "  (读数不足: $($words.Count)/$count)"; return $null }
    $vals = @{}
    for ($i = 0; $i -lt $need.Count; $i++) { $vals[$need[$i]] = $words[$i] }
    $fmt = '  => tk={0} start(ok/fail)={1}/{2} rx22={3} rx23={4} ok={5} dr={6} in={7} stale={8} dead={9} ikfail={10} tx={11} dbg={12}'
    Write-Host ($fmt -f $vals['s_c_tick'], $vals['s_c_start_ok'], $vals['s_c_start_fail'],
        $vals['s_c_rx22'], $vals['s_c_rx23'], $vals['s_c_pair_ok'], $vals['s_c_pair_drop'],
        $vals['s_c_inactive'], $vals['s_c_stale'], $vals['s_c_dead'], $vals['s_c_ikfail'],
        $vals['s_c_tx'], $vals['s_dbg'])
    return $vals['s_c_tick']
}

[void](Read-All 400)
if (-not $NoFlash) {
    Write-Output "===== reset halt ====="
    Send-Cmd 'reset halt'; Write-Output (Read-All 1500)
    Write-Output "===== flash write_image erase ====="
    Send-Cmd ('flash write_image erase ' + $ElfForTcl); Write-Output (Read-All 25000)
    Write-Output "===== reset run ====="
    Send-Cmd 'reset run'; Write-Output (Read-All 1200)
    Start-Sleep -Milliseconds $RunMs
} else {
    # ★ 上一次 GDB/调试会话可能把 CPU 留在 halt 状态（tk 会不涨）⇒ 先明确恢复运行
    Write-Output "===== resume（若已被 halt 则恢复运行）====="
    Send-Cmd 'resume'; Write-Output (Read-All 800)
    Start-Sleep -Milliseconds 500
}

$tk1 = Show-Counters '第一次读'
Start-Sleep -Milliseconds 1000
$tk2 = Show-Counters '1 秒后第二次读（tk 应增长约 1000）'

$d = if (($null -ne $tk1) -and ($null -ne $tk2)) { [int64]$tk2 - [int64]$tk1 } else { -1 }
Write-Output "tk 增量 = $d / 1s"

if ($d -lt 300) {
    # ★★ 自动恢复（2026-10-16 实测踩到）：GDB/call 会话结束后，CPU 可能仍在
    #    硬件层被 halt（DHCSR.C_HALT）。此时**新起的 OpenOCD 自身状态是"未 halt"**，
    #    单发 `resume` 会被它自己挡掉（打印 "target not halted"）——必须先 `halt`
    #    让状态一致，再 `resume` 才真正清 C_HALT。
    Write-Output "   tk 不涨 -> 尝试 halt+resume 强制恢复…"
    Send-Cmd 'halt';    [void](Read-All 800)
    Send-Cmd 'resume';  [void](Read-All 800)
    Start-Sleep -Milliseconds 700
    $tk3 = Show-Counters '恢复后第一次读'
    Start-Sleep -Milliseconds 1000
    $tk4 = Show-Counters '恢复后第二次读'
    if (($null -ne $tk3) -and ($null -ne $tk4)) {
        $d2 = [int64]$tk4 - [int64]$tk3
        Write-Output "恢复后 tk 增量 = $d2 / 1s"
        if ($d2 -ge 300) { Write-Output "  OK：1kHz 任务在跑，其余计数可信" }
        else { Write-Output "  !! 仍不涨：1kHz 任务没跑（或 CPU 被其它调试器占用）" }
    }
} else {
    Write-Output "  OK：1kHz 任务在跑，其余计数可信"
}

$c.Close()
