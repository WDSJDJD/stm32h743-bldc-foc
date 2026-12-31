# 逐扇区角度闭环自校正
#
# 原理：各扇区的 id 均值不同，说明该扇区的角度有残差。用 atan2(id, iq)
#       估算残差角度，每次只补偿一小步（增益 k），迭代到 id 均值趋近 0。
#
# 为什么不能用 k=1.0：id 不是直接的角度误差 —— 电流环有 id 的 PI，
#   会把 id 往 0 拉。实测按 k=1.0 补偿会过冲 3 倍（iq 起伏 3.9% → 19.4%）。
#   k 取 0.15（每轮走 15%）。实测灵敏度约 -200 mA/度，比早期估的 90 大，
#   所以增益要更保守。符号：offset 增大 → id 减小，故为正号。
#
# 用法：  .\tune-angle.ps1 [-Port COM6] [-Rpm 1200] [-Iter 10] [-K 0.3]

param(
    [string]$Port = "COM6",
    [int]$Rpm = 1200,
    [int]$Iter = 10,
    [double]$K = 0.15,
    [int]$TargetMa = 100
)

$ErrorActionPreference = "Stop"

# ---- 打开串口 ----
$sp = New-Object System.IO.Ports.SerialPort($Port, 115200, [System.IO.Ports.Parity]::None, 8, [System.IO.Ports.StopBits]::One)
$sp.ReadTimeout = 900
$sp.Open()
Start-Sleep -Milliseconds 400
$sp.DiscardInBuffer()

$ESC = [char]33
$NL = "`r`n"

function Send([string]$c, [int]$waitMs) {
    $sp.Write($ESC + $c + $NL)
    Start-Sleep -Milliseconds $waitMs
    $r = $sp.ReadExisting()
    $sp.DiscardInBuffer()
    return $r
}

function GetLine([string]$resp, [string]$tag) {
    return (($resp -split "`r?`n") | Where-Object { $_ -match "^#OK,$tag" }) -join ""
}

# ---- 初始化 ----
Write-Host "初始化..." -ForegroundColor Cyan
$null = Send "QUIET" 300
$null = Send "DIS" 500
$null = Send "AOC" 200          # 清零历史偏移
$null = Send "CALZERO" 1900

$r = Send ("START," + $Rpm) 600
Write-Host ("  启动 {0} rpm: {1}" -f $Rpm, (GetLine $r "START_SPEED").Trim())
Start-Sleep -Milliseconds 3000

# ---- 迭代 ----
$off = @(0, 0, 0, 0, 0, 0)      # 当前偏移（单位 0.1 度），索引 0..5 对应 step 1..6

Write-Host ""
Write-Host ("迭代 {0} 轮，增益 k={1}, 目标 |id| < {2} mA" -f $Iter, $K, $TargetMa) -ForegroundColor Cyan
Write-Host ""
Write-Host "轮次 | step1  step2  step3  step4  step5  step6 |  iq起伏 | 最大|id|"
Write-Host "-----+----------------------------------------------+---------+--------"

$converged = $false
$finalIq = @()
$finalId = @()

for ($it = 1; $it -le $Iter; $it++) {

    # 采集
    $null = Send "TBQ" 200
    Start-Sleep -Milliseconds 1100
    $resp = Send "TBQR" 400
    $txt = GetLine $resp "TBQR"

    if (-not $txt) {
        Write-Host ("{0,4} | 采集失败" -f $it) -ForegroundColor Red
        break
    }

    $m = [regex]::Matches($txt, ',(-?\d+),(-?\d+),(\d+)')
    if ($m.Count -lt 6) {
        Write-Host ("{0,4} | 解析失败: {1}" -f $it, $txt) -ForegroundColor Red
        break
    }

    $iq = @(); $idv = @(); $cnt = @()
    for ($i = 0; $i -lt 6; $i++) {
        $iq  += [int]$m[$i].Groups[1].Value
        $idv += [int]$m[$i].Groups[2].Value
        $cnt += [int]$m[$i].Groups[3].Value
    }

    # 统计
    $maxAbsId = 0
    foreach ($v in $idv) { if ([Math]::Abs($v) -gt $maxAbsId) { $maxAbsId = [Math]::Abs($v) } }
    $iqAvg = ($iq | Measure-Object -Average).Average
    $iqRipple = [Math]::Round((($iq | Measure-Object -Maximum).Maximum - ($iq | Measure-Object -Minimum).Minimum) / [Math]::Abs($iqAvg) * 100, 1)

    $bar = ""
    foreach ($v in $idv) { $bar += ("{0,7}" -f $v) }
    Write-Host ("{0,4} |{1} | {2,6:N1}% | {3,7}" -f $it, $bar, $iqRipple, $maxAbsId) -ForegroundColor Gray

    $finalIq = $iq
    $finalId = $idv

    if ($maxAbsId -lt $TargetMa) {
        Write-Host ""
        Write-Host ("  已收敛（最大 |id| = {0} mA < {1}）" -f $maxAbsId, $TargetMa) -ForegroundColor Green
        $converged = $true
        break
    }

    # 计算新偏移：delta = -k * atan2(id, iq)
    # 注意方向：实测 offset 减小时 id 减小，所以要让 id 变小就减小 offset
    for ($i = 0; $i -lt 6; $i++) {
        $den = [Math]::Max([Math]::Abs($iq[$i]), 1)
        $deltaDeg = [Math]::Atan2([double]$idv[$i], [double]$den) * 180.0 / [Math]::PI
        # 符号说明：实测 offset 增大 → id 减小（灵敏度约 -200 mA/度），
        # 所以要让 id 趋近 0，offset 应该**增加**（正号），不是减小。
        $deltaOff = $K * $deltaDeg * 10.0             # 转成 0.1 度单位
        $newOff = [int][Math]::Round($off[$i] + $deltaOff)
        if ($newOff -gt  300) { $newOff =  300 }
        if ($newOff -lt -300) { $newOff = -300 }
        $off[$i] = $newOff
    }

    # 下发
    for ($i = 0; $i -lt 6; $i++) {
        $null = Send ("AOF," + ($i + 1) + "," + $off[$i]) 60
    }

    Start-Sleep -Milliseconds 1800
}

# ---- 结果 ----
Write-Host ""
Write-Host "=== 最终角度偏移（0.1 度单位）===" -ForegroundColor Cyan
$g = GetLine (Send "AOG" 300) "AOG"
Write-Host ("  {0}" -f $g.Trim())

$vals = ($g -split ",") | Select-Object -Skip 2
if ($vals.Count -ge 6) {
    Write-Host ""
    Write-Host "  抄进 bldc_svc.c 的 s_sector_start_deg（原值 + 偏移/10）："
    $base = @(229.8, 192.9, 148.3, 52.2, 11.4, 332.5)
    for ($i = 0; $i -lt 6; $i++) {
        $o = [double]$vals[$i] / 10.0
        $nv = $base[$i] + $o
        if ($nv -ge 360) { $nv -= 360 }
        if ($nv -lt 0)   { $nv += 360 }
        Write-Host ("    step {0}: {1,7:N1} + {2,5:N1} = {3,7:N1}" -f ($i + 1), $base[$i], $o, $nv)
    }
}

Write-Host ""
Write-Host "=== 验证（offset 生效后）===" -ForegroundColor Cyan
Write-Host ("  iq 起伏: {0:N1}%（校正前基准 3.9%）" -f $iqRipple)
Write-Host ("  id 均值: {0}" -f (($finalId | ForEach-Object { "{0,6}" -f $_ }) -join ""))

# ---- 停电机 ----
$null = Send "DIS" 400
$sp.Close()
Write-Host ""
Write-Host "电机已停止" -ForegroundColor Yellow
