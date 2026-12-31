# 转矩脉动前馈：标定 + 验证
#
# 流程：
#   1. 启动到指定转速，用 !TQP 采集 iq(θ) 曲线（60 桶 × 6°）
#   2. 算补偿表 comp[i] = iq[θ] - mean(iq)，用 !TCS 逐点下发
#   3. 打开补偿（!TCE,1），重新采集，看 6 次谐波是否下降
#
# 用法：  .\tune-ripple.ps1 [-Port COM6] [-Rpm 1200] [-Gain 1.0] [-Sec 8]

param(
    [string]$Port = "COM6",
    [int]$Rpm = 1200,
    [double]$Gain = 1.0,
    [int]$Sec = 8
)

$ErrorActionPreference = "Stop"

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

function GrabCurve() {
    $null = Send "TQP" 200
    Start-Sleep -Milliseconds ($Sec * 1000)
    $null = Send "TQS" 250

    $buckets = @{}
    for ($blk = 0; $blk -lt 3; $blk++) {
        $r = Send ("TQG," + $blk) 280
        $txt = (($r -split "`r?`n") | Where-Object { $_ -match '^#OK,TQG' }) -join ""
        foreach ($m in [regex]::Matches($txt, '(\d+):(-?\d+):(\d+)')) {
            $buckets[[int]$m.Groups[1].Value] = @{
                avg = [int]$m.Groups[2].Value
                cnt = [int]$m.Groups[3].Value
            }
        }
    }
    return $buckets
}

function Harmonics($avgs) {
    $mean = ($avgs | Measure-Object -Average).Average
    $out = @{}
    for ($k = 1; $k -le 12; $k++) {
        $re = 0.0; $im = 0.0
        for ($i = 0; $i -lt 60; $i++) {
            $ang = 2 * [Math]::PI * $k * $i / 60
            $re += ($avgs[$i] - $mean) * [Math]::Cos($ang)
            $im += ($avgs[$i] - $mean) * [Math]::Sin($ang)
        }
        $out[$k] = [Math]::Sqrt($re * $re + $im * $im) * 2 / 60
    }
    return @{ mean = $mean; h = $out }
}

# ---- 初始化 ----
Write-Host "初始化..." -ForegroundColor Cyan
$null = Send "QUIET" 300
$null = Send "DIS" 500
$null = Send "TCC" 250                    # 清补偿表并关闭
$null = Send "CALZERO" 1900

$r = Send ("START," + $Rpm) 600
$respLine = (($r -split "`r?`n") | Where-Object { $_ -match '^#' }) -join ""
Write-Host ("  启动 {0} rpm: {1}" -f $Rpm, $respLine.Trim())
Start-Sleep -Milliseconds 3000

# ---- 1. 标定 ----
Write-Host ""
Write-Host ("=== 1) 采集基线曲线（{0} 秒）===" -f $Sec) -ForegroundColor Cyan
$base = GrabCurve
if ($base.Count -lt 60) {
    Write-Host "  采集失败，只收到 $($base.Count) 个桶" -ForegroundColor Red
    $null = Send "DIS" 400
    $sp.Close()
    exit
}

$avgs = @()
foreach ($i in 0..59) { $avgs += $base[$i].avg }
$bh = Harmonics $avgs
$pp = ($avgs | Measure-Object -Maximum).Maximum - ($avgs | Measure-Object -Minimum).Minimum
Write-Host ("  均值 {0:N0} mA，峰峰 {1:N0} mA，起伏 {2:N1}%" -f $bh.mean, $pp, ($pp / [Math]::Abs($bh.mean) * 100))
Write-Host ("  谐波: 1次={0:N1}  2次={1:N1}  6次={2:N1}  12次={3:N1} mA" -f $bh.h[1], $bh.h[2], $bh.h[6], $bh.h[12])

# ---- 2. 下发补偿表 ----
Write-Host ""
Write-Host "=== 2) 下发补偿表 ===" -ForegroundColor Cyan
$sent = 0
for ($i = 0; $i -lt 60; $i++) {
    $comp = $avgs[$i] - $bh.mean
    # 小于 3mA 的当 0，减少无效命令
    $v = if ([Math]::Abs($comp) -lt 3) { 0 } else { [int][Math]::Round($comp) }
    $null = Send ("TCS," + $i + "," + $v) 45
    $sent++
}
Write-Host ("  已下发 {0} 个点" -f $sent)

$g10 = [int][Math]::Round($Gain * 10)
$null = Send ("TCG," + $g10) 150
$null = Send "TCE,1" 150
$q = Send "TCQ" 200
$qLine = (($q -split "`r?`n") | Where-Object { $_ -match '^#OK' }) -join ""
Write-Host ("  " + $qLine.Trim())
Start-Sleep -Milliseconds 1500

# ---- 3. 验证 ----
Write-Host ""
Write-Host ("=== 3) 补偿后重采（{0} 秒）===" -f $Sec) -ForegroundColor Cyan
$after = GrabCurve
if ($after.Count -ge 60) {
    $avgs2 = @()
    foreach ($i in 0..59) { $avgs2 += $after[$i].avg }
    $ah = Harmonics $avgs2
    $pp2 = ($avgs2 | Measure-Object -Maximum).Maximum - ($avgs2 | Measure-Object -Minimum).Minimum

    Write-Host ("  均值 {0:N0} mA，峰峰 {1:N0} mA，起伏 {2:N1}%" -f $ah.mean, $pp2, ($pp2 / [Math]::Abs($ah.mean) * 100))
    Write-Host ("  谐波: 1次={0:N1}  2次={1:N1}  6次={2:N1}  12次={3:N1} mA" -f $ah.h[1], $ah.h[2], $ah.h[6], $ah.h[12])
    Write-Host ""
    Write-Host "=== 对比 ===" -ForegroundColor Cyan
    Write-Host ("  峰峰:   {0,6:N0} -> {1,6:N0} mA   ({2,5:N0}%)" -f $pp, $pp2, (($pp2 - $pp) / $pp * 100))
    Write-Host ("  6次谐波: {0,5:N1} -> {1,5:N1} mA   ({2,5:N0}%)" -f $bh.h[6], $ah.h[6], (($ah.h[6] - $bh.h[6]) / $bh.h[6] * 100))
    Write-Host ("  1次谐波: {0,5:N1} -> {1,5:N1} mA" -f $bh.h[1], $ah.h[1])
}

# ---- 保存补偿表 ----
$outFile = Join-Path $PSScriptRoot "ripple-comp.txt"
$lines = @()
$lines += "# 转矩脉动前馈补偿表（$Rpm rpm 标定，gain=$Gain）"
$lines += "# comp[i] = iq(theta_i) - mean(iq)，theta_i = i*6 度"
$lines += "# 对应 !TCS,<i>,<mA> 命令"
for ($i = 0; $i -lt 60; $i++) {
    $lines += ("{0},{1}" -f $i, [int][Math]::Round($avgs[$i] - $bh.mean))
}
Set-Content -Path $outFile -Value $lines -Encoding UTF8
Write-Host ""
Write-Host ("补偿表已存: {0}" -f $outFile) -ForegroundColor Gray

$null = Send "DIS" 400
$sp.Close()
Write-Host "电机已停止（补偿表仍保存在 RAM，掉电丢失）" -ForegroundColor Yellow
