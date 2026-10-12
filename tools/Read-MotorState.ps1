<#
    通过 OpenOCD 的 telnet 端口(4444)，在「目标不停机」的情况下读取
    两个 M3508 的实时状态，并把原始内存解码成可读的字段。

    前提：
      1) 另开一个终端跑 OpenOCD（本脚本不会自己启动它）：
             D:\DevEnv\DevEnv\openocd-v0.12.0-i686-w64-mingw32\bin\openocd.exe -f openocd\cmsis-dap-stm32f4.cfg
      2) 板子已上电。

    用法：
        pwsh -File tools\Read-MotorState.ps1                 # 采 6 次，间隔 800ms
        pwsh -File tools\Read-MotorState.ps1 -Samples 1      # 只看一次

    注意：用 mdw 非侵入读取，不会 halt CPU，所以不会触发 C620 的失控保护。
          如果改用 Ozone/GDB 打断点把 CPU 停下来，电调会因为收不到 0x200 而停机。
#>
param(
    [int]$Samples = 6,
    [int]$IntervalMs = 800,
    [int]$Port = 4444,
    # 要按哪个 ELF 解析符号地址。留空 = 自动选最近编译的那份。
    # ⚠ 必须和板子里实际烧的那份是同一个构建，否则 .bss/.data 地址对不上，
    #   读出来就是乱的（注意：TIM 外设寄存器是绝对地址，不受影响）。
    [string]$Elf = ''
)

$MOTOR_SIZE  = 112          # sizeof(MotorControl)
$SYSTEM_SIZE = 32           # sizeof(ArmSystem)（末尾追加字段不影响前面偏移）

# 变量地址每次都从 ELF 里查，避免改了代码以后地址变了还在读旧地址。
$nm  = 'D:\CLT\STM32CubeCLT_1.18.0\GNU-tools-for-STM32\bin\arm-none-eabi-nm.exe'
$elf = $Elf
if (-not $elf) {
    # 自动挑选：agent-firmware/app.elf 和 CLion 的 build/debug/*.elf 里，
    # 取修改时间最新的那份（默认就是你最后编译出来的那个）。
    $root = Split-Path -Parent $PSScriptRoot
    $candidates = @(
        (Join-Path $root 'build\agent-firmware\app.elf'),
        (Join-Path $root 'build\debug\m3508_can1_test.elf')
    ) | Where-Object { Test-Path $_ } | Sort-Object { (Get-Item $_).LastWriteTime } -Descending
    if ($candidates.Count -eq 0) { throw "找不到 ELF，请先编译（tools\Build-AgentFirmware.ps1）或指定 -Elf" }
    $elf = $candidates[0]
}
Write-Host "符号来源 ELF: $elf" -ForegroundColor DarkGray
Write-Host "             ($((Get-Item $elf).LastWriteTime))" -ForegroundColor DarkGray
$sym = @{}
if (Test-Path $elf) {
    & $nm $elf | ForEach-Object {
        if ($_ -match '^([0-9a-fA-F]{8})\s+(\S)\s+(\S+)$') {
            $sym[$Matches[3]] = [uint32]('0x' + $Matches[1])
        }
    }
}
foreach ($needed in 'motor', 'arm_system', 'arm_first_axis_mode', 'arm_poses',
                   'servo_boot_deg_1', 'servo_boot_deg_2', 'servo_boot_deg_3',
                   'servo_target_deg', 'servo_output_deg', 'servo_clamped_count',
                   'servo_pulse_us', 'arm_reset_by_timeout') {
    if (-not $sym.ContainsKey($needed)) { throw "ELF 里找不到符号 $needed（先跑 tools\Build-AgentFirmware.ps1）" }
}
$MOTOR_BASE  = $sym['motor']
$SYSTEM_BASE = $sym['arm_system']
$MODE_BASE   = $sym['arm_first_axis_mode']
$RESET_BASE  = $sym['arm_reset_by_timeout']
$POSES_BASE  = $sym['arm_poses']
$POSE_COUNT  = 11           # ARM_POSE_COUNT：0x01~0x0B
$POSE_SIZE   = 12           # sizeof(ArmPose) = int16+int16+u8(先动)+u8(后动)+int16[3]

# 舵机相关的几个符号（各自独立命名，见 servo_control.c）。
# 它们可能被链接器排得前后不一，所以不假设顺序：取最小/最大地址，
# 一次性 mdw 把整段读回来，再按各自相对偏移取值。
$SERVO_FIELDS = @(
    @{ name = 'servo_boot_deg_1';  addr = $sym['servo_boot_deg_1'];  size = 2; el = 'int16' }
    @{ name = 'servo_boot_deg_2';  addr = $sym['servo_boot_deg_2'];  size = 2; el = 'int16' }
    @{ name = 'servo_boot_deg_3';  addr = $sym['servo_boot_deg_3'];  size = 2; el = 'int16' }
    @{ name = 'servo_target_deg';  addr = $sym['servo_target_deg'];  size = 6; el = 'int16x3' }
    @{ name = 'servo_output_deg';  addr = $sym['servo_output_deg'];  size = 6; el = 'int16x3' }
    @{ name = 'servo_clamped_count'; addr = $sym['servo_clamped_count']; size = 6; el = 'uint16x3' }
    @{ name = 'servo_pulse_us';    addr = $sym['servo_pulse_us'];    size = 6; el = 'uint16x3' }
)
$SERVO_LOW  = [uint32](($SERVO_FIELDS | ForEach-Object { $_.addr } | Measure-Object -Minimum).Minimum)
$SERVO_HIGH = [uint32](($SERVO_FIELDS | ForEach-Object { $_.addr + $_.size } | Measure-Object -Maximum).Maximum)

$MOTOR_STATE_NAMES = @(
    'BOOT', 'WAIT_FEEDBACK', 'WAIT_DELAY', 'READY',
    'SPIN', 'MOVING', 'HOLDING', 'FAULT'
)
$ARM_STATE_NAMES = @('BOOT', 'WAIT_FEEDBACK', 'MOVING', 'HOLDING', 'FAULT')
$SEQ_NAMES       = @('IDLE', 'FIRST_MOVING', 'SECOND_MOVING', 'SETTLING(等舵机)')

function Invoke-Ocd {
    param([System.Net.Sockets.TcpClient]$Client, [string]$Command)
    $stream = $Client.GetStream()
    $buf = New-Object byte[] 65536
    $bytes = [System.Text.Encoding]::ASCII.GetBytes($Command + "`n")
    $stream.Write($bytes, 0, $bytes.Length)
    $stream.Flush()
    $sb = New-Object System.Text.StringBuilder
    # mdw 的回包会分成多个 TCP 段，必须以 OpenOCD 的提示符 "> " 作为结束标志，
    # 不能一收到数据就返回，否则会像我第一次那样只拿到半截内存。
    Start-Sleep -Milliseconds 1200
    $deadline = (Get-Date).AddMilliseconds(1500)
    while ((Get-Date) -lt $deadline) {
        while ($stream.DataAvailable) {
            $n = $stream.Read($buf, 0, $buf.Length)
            if ($n -le 0) { break }
            [void]$sb.Append([System.Text.Encoding]::ASCII.GetString($buf, 0, $n))
        }
        if ($sb.ToString() -match '> \s*$') { break }
        Start-Sleep -Milliseconds 50
    }
    return $sb.ToString()
}

# 把 mdw 输出解析成字节数组。
# 直接抓「前后都不是字母数字的 8 位十六进制数」，这样连地址 0x20000090 里的
# 20000090 也不会被误当成数据；比按行切分再切 token 稳得多。
function ConvertFrom-Mdw {
    param([string]$Text, [int]$ByteCount)
    $bytes = New-Object byte[] $ByteCount
    $filled = 0
    foreach ($m in [regex]::Matches($Text, '(?<![\w])([0-9a-fA-F]{8})(?![\w])')) {
        if ($filled + 4 -gt $ByteCount) { break }
        $word = [uint32]('0x' + $m.Groups[1].Value)
        $bytes[$filled++] = [byte]($word -band 0xFF)
        $bytes[$filled++] = [byte](($word -shr 8) -band 0xFF)
        $bytes[$filled++] = [byte](($word -shr 16) -band 0xFF)
        $bytes[$filled++] = [byte](($word -shr 24) -band 0xFF)
    }
    if ($filled -lt $ByteCount) {
        Write-Host '--- 原始回包 ---'
        Write-Host $Text
        throw "只读到 $filled / $ByteCount 字节"
    }
    return ,$bytes
}

function U8  ($b, $o) { [int]$b[$o] }
function U16 ($b, $o) { [BitConverter]::ToUInt16($b, $o) }
function I16 ($b, $o) { [BitConverter]::ToInt16($b, $o) }
function I32 ($b, $o) { [BitConverter]::ToInt32($b, $o) }
function F32 ($b, $o) { [BitConverter]::ToSingle($b, $o) }

# 轴编号 → 名字（0=大臂 ID1，1=小臂 ID2，255=无）
function Axis-Name([int]$v) {
    switch ($v) {
        0       { return '大臂 ID1' }
        1       { return '小臂 ID2' }
        255     { return '（无）' }
        default { return "非法值$v" }
    }
}

$client = New-Object System.Net.Sockets.TcpClient('127.0.0.1', $Port)
[void](Invoke-Ocd $client 'echo off')

try {
    for ($s = 0; $s -lt $Samples; $s++) {
        $mraw = Invoke-Ocd $client ('mdw 0x{0:x8} {1}' -f $MOTOR_BASE, ($MOTOR_SIZE * 2 / 4))
        $araw = Invoke-Ocd $client ('mdw 0x{0:x8} {1}' -f $SYSTEM_BASE, ($SYSTEM_SIZE / 4))
        $draw = Invoke-Ocd $client ('mdw 0x{0:x8} 1' -f $MODE_BASE)
        $rraw = Invoke-Ocd $client ('mdw 0x{0:x8} 1' -f $RESET_BASE)
        $praw = Invoke-Ocd $client ('mdw 0x{0:x8} {1}' -f $POSES_BASE, [int][math]::Ceiling($POSE_COUNT * $POSE_SIZE / 4.0))
        $spanWords = [int][math]::Ceiling(($SERVO_HIGH - $SERVO_LOW) / 4.0)
        $sraw = Invoke-Ocd $client ('mdw 0x{0:x8} {1}' -f $SERVO_LOW, $spanWords)
        $all = ConvertFrom-Mdw $mraw ($MOTOR_SIZE * 2)
        $arm = ConvertFrom-Mdw $araw $SYSTEM_SIZE
        $mode = (ConvertFrom-Mdw $draw 4)[0]
        $resetByTimeout = (ConvertFrom-Mdw $rraw 4)[0]
        $poses = ConvertFrom-Mdw $praw ($POSE_COUNT * $POSE_SIZE)
        $servoBytes = ConvertFrom-Mdw $sraw ($spanWords * 4)

        $stamp = (Get-Date).ToString('HH:mm:ss.fff')
        Write-Host ""
        Write-Host "===== [$stamp] 第 $($s+1)/$Samples 次 =====" -ForegroundColor Cyan

        foreach ($i in 0, 1) {
            $b = $i * $MOTOR_SIZE
            $name = if ($i -eq 0) { '大臂 ID1' } else { '小臂 ID2' }
            $state = U8 $all ($b + 0)
            $stateName = if ($state -lt $MOTOR_STATE_NAMES.Count) { $MOTOR_STATE_NAMES[$state] } else { "?$state" }
            Write-Host ("  {0}: state={1} fb={2} link={3} txerr={4} 反馈帧={5} 温度={6}C" -f `
                $name, $stateName, (U8 $all ($b+1)), (U8 $all ($b+2)), (U8 $all ($b+3)), `
                (I32 $all ($b+84)), (U8 $all ($b+26)))
            Write-Host ("       编码器={0} 总计数={1} 上电计数={2} 目标计数={3} 位置误差={4}" -f `
                (U16 $all ($b+16)), (I32 $all ($b+52)), (I32 $all ($b+60)), `
                (I32 $all ($b+56)), (I32 $all ($b+68)))
            Write-Host ("       转速={0}rpm 滤波={1:N2}rpm 目标转速={2:N2}rpm" -f `
                (I16 $all ($b+18)), (F32 $all ($b+20)), (F32 $all ($b+32)))
            Write-Host ("       电流命令={0} 实测电流={1} 速度环积分={2:N1} 位置环积分={3:N1} 已到位={4}" -f `
                (I16 $all ($b+28)), (I16 $all ($b+24)), (F32 $all ($b+36)), `
                (F32 $all ($b+40)), (U8 $all ($b+73)))
        }

        $astate = U8 $arm 0
        $astep  = U8 $arm 1
        Write-Host ("  arm_system: state={0} seq={1} 当前命令={2} 待执行={3} target_pose={4} 先动={5} 后动={6}" -f `
            $(if ($astate -lt $ARM_STATE_NAMES.Count) { $ARM_STATE_NAMES[$astate] } else { "?$astate" }), `
            $(if ($astep -lt $SEQ_NAMES.Count) { $SEQ_NAMES[$astep] } else { "?$astep" }), `
            (U8 $arm 2), (U8 $arm 3), (U8 $arm 4), `
            $(Axis-Name (U8 $arm 5)), $(Axis-Name (U8 $arm 25)))
        Write-Host ("              已接受命令={0} 忽略字节={1} 命令待处理={2} 自检通过={3} fault={4}" -f `
            (I32 $arm 8), (I32 $arm 12), (U8 $arm 16), (U8 $arm 17), (I32 $arm 20)) `
            -ForegroundColor $(if ((I32 $arm 8) -eq 0) { 'Yellow' } else { 'Gray' })
        Write-Host ("              本次不动舵机={0}  本次不回应答={1}" -f (U8 $arm 24), (U8 $arm 26))
        # task_start_ms 是 HAL_GetTick 的毫秒值，不能和电脑时间比，只能看它有没有在变
        $taskStart = [BitConverter]::ToUInt32($arm, 28)
        Write-Host ("              本次计时起点(HAL_GetTick)={0}" -f $taskStart)
        Write-Host ("  先动轴开关 arm_first_axis_mode={0} ({1})" -f $mode, `
            $(switch ($mode) { 1 { '强制大臂先动' } 2 { '强制小臂先动' } default { 'AUTO：按命令表里的先动/后动' } }))
        if ($resetByTimeout -eq 1) {
            Write-Host '  ⚠ 上一次是「任务超时」软复位（arm_reset_by_timeout=1）：刚才有任务 30 秒没做完' -ForegroundColor Red
        } else {
            Write-Host '  上一次复位：正常上电/其它原因（arm_reset_by_timeout=0）' -ForegroundColor DarkGray
        }

        Write-Host '  ★ 命令总表 arm_poses[]（角度单位：度，相对该轴的上电位置）:'
        Write-Host '     命令    大臂°     小臂°     先动         后动         舵机 1/2/3°'
        for ($p = 0; $p -lt $POSE_COUNT; $p++) {
            $o = $p * $POSE_SIZE
            $armDeg  = I16 $poses $o
            $foreDeg = I16 $poses ($o + 2)
            $fa = U8 $poses ($o + 4)
            $sa = U8 $poses ($o + 5)
            $sv = (0..2 | ForEach-Object { I16 $poses ($o + 6 + $_ * 2) }) -join '/'
            $armTxt  = if ($armDeg  -eq -32768) { '   不动' } else { '{0,7}' -f $armDeg }
            $foreTxt = if ($foreDeg -eq -32768) { '   不动' } else { '{0,7}' -f $foreDeg }
            $faTxt   = if ($armDeg  -eq -32768) { '（只动舵机）' } else { Axis-Name $fa }
            Write-Host ("     0x{0:x2}   {1}  {2}    {3,-12} {4,-12} {5}" -f `
                ($p + 1), $armTxt, $foreTxt, $faTxt, (Axis-Name $sa), $sv)
        }

        Write-Host '  上电初始角度 / 当前舵机状态（单位：度）:'
        for ($k = 0; $k -lt 3; $k++) {
            $f = $SERVO_FIELDS[$k]
            Write-Host ("     {0} = {1,4}°" -f $f.name, (I16 $servoBytes ([int]($f.addr - $SERVO_LOW))))
        }
        foreach ($f in ($SERVO_FIELDS | Select-Object -Skip 3)) {
            $o = [int]($f.addr - $SERVO_LOW)
            $vals = (0..2 | ForEach-Object { I16 $servoBytes ($o + $_ * 2) }) -join ', '
            Write-Host ("     {0,-18} = [{1}]" -f $f.name, $vals)
        }
        $clamped = (0..2 | ForEach-Object {
            $o = [int]($sym['servo_clamped_count'] - $SERVO_LOW) + $_ * 2
            [BitConverter]::ToUInt16($servoBytes, $o)
        })
        if (($clamped | Measure-Object -Sum).Sum -gt 0) {
            Write-Host ("     ⚠ 有角度超出机械范围被削过！servo_clamped_count = [{0}]" -f ($clamped -join ', ')) -ForegroundColor Red
            Write-Host '       → 去 app_config.c【三】把 servo_config[].min_deg/max_deg 改成机构实际能到的极限' -ForegroundColor Red
        }

        if ($s -lt $Samples - 1) { Start-Sleep -Milliseconds $IntervalMs }
    }
} finally {
    $client.Close()
}
