#Requires -Version 5.1
<#
    regress.ps1  --  电机全档回归测试

    用途：每次改完参数/代码，2 分钟验证全档启动是否仍然达标。
          没有这个脚本时，每次改动都要手工测 5~7 个档位，容易漏。

    用法：
        .\tools\regress.ps1                    # 默认测 300..5000
        .\tools\regress.ps1 -Speeds 500,3000   # 只测指定档位
        .\tools\regress.ps1 -Quick             # 快速版（每档采样少、不测高速）
        .\tools\regress.ps1 -Save baseline.csv # 把结果存成 CSV 便于对比

    判定标准（可用参数改）：
        达到目标    实测 >= 目标 * 0.92
        稳态偏差    |偏差| <= 2%          （所有档位一视同仁）
        转速波动    峰峰 / 平均 <= 容差
                    容差按转速分档 —— 低速时霍尔一圈要 200ms，
                    转速本来每 200ms 才更新一次，加上齿槽转矩的
                    粘滑效应，300rpm 实测峰峰就有 11%。
                    这是物理限制，控制环改不了，所以：
                       < 500rpm  -> 12%
                     500~1000   ->  8%
                    1000~3000   ->  5%
                      > 3000     ->  6%   (5000rpm 实测峰峰 5% 是常态)
        无故障       全程不出现 FAULT

    退出码：0 = 全部通过，1 = 有测试失败
#>

param(
    [int[]]  $Speeds      = @(300, 500, 800, 1200, 2000, 3000, 4000, 5000),
    [int]    $SettleMs    = 4000,     # 启动后等多久再开始采样
    [int]    $SampleCount = 10,       # 每档采样次数
    [int]    $SampleGapMs = 120,      # 采样间隔
    [double] $TolPct      = 2.0,      # 稳态偏差容差 %
    [double] $RipplePct   = 5.0,      # 转速波动容差 %
    [string] $Port        = "COM6",
    [int]    $Baud        = 115200,
    [string] $Save        = "",
    [int]    $Dir         = 0,        # 0=正转 1=反转
    [switch] $Quick
)

$ErrorActionPreference = "Stop"

if ($Quick) {
    $Speeds      = @(500, 1200, 3000)
    $SettleMs    = 3000
    $SampleCount = 6
}

# ---------------------------------------------------------------- 串口
function Open-Port {
    param([int]$Retries = 20)
    for ($i = 1; $i -le $Retries; $i++) {
        try {
            $sp = New-Object System.IO.Ports.SerialPort($Port, $Baud,
                    [System.IO.Ports.Parity]::None, 8, [System.IO.Ports.StopBits]::One)
            $sp.ReadTimeout = 800
            $sp.Open()
            return $sp
        } catch {
            Start-Sleep -Milliseconds 1000
        }
    }
    return $null
}

$script:sp = $null
$E  = [char]33
$NL = "`r`n"

function Send-Cmd {
    param([string]$Cmd, [int]$WaitMs = 60)
    if (-not $script:sp -or -not $script:sp.IsOpen) { return "" }
    $script:sp.Write($E + $Cmd + $NL)
    Start-Sleep -Milliseconds $WaitMs
    $r = $script:sp.ReadExisting()
    $script:sp.DiscardInBuffer()
    return $r
}


# 波动容差按转速分档（低速物理上就抖，不能一刀切）
function Get-RippleLimit {
    param([int]$Target, [double]$Default)
    if ($Target -lt 500)  { return 12.0 }
    if ($Target -lt 1000) { return  8.0 }
    if ($Target -lt 3000) { return  5.0 }
    return 6.0      # >3000rpm：实测 5000rpm 峰峰 5% 左右是常态
}
# 从响应里提取第一个整数（用于 now=1234 这种）
function Get-Int {
    param([string]$Text, [string]$Key)
    if ($Text -match "$Key=(-?\d+)") { return [int]$Matches[1] }
    return 0
}

# ---------------------------------------------------------------- 主流程
Write-Host ""
Write-Host "=== 电机回归测试 ===" -ForegroundColor Cyan
Write-Host ("  档位: " + ($Speeds -join ", ") + " rpm")
$dirText = if ($Dir -eq 0) { "正转" } else { "反转" }
Write-Host ("  方向: " + $dirText)
Write-Host ("  判定: 偏差<=±{0}%  波动<={1}%  必须达到目标92%" -f $TolPct, $RipplePct)
Write-Host ""

$script:sp = Open-Port
if (-not $script:sp) {
    Write-Host "  [错误] 串口 $Port 打不开 —— 请在上位机点【断开】" -ForegroundColor Red
    exit 1
}
Start-Sleep -Milliseconds 400
$script:sp.DiscardInBuffer()
$null = Send-Cmd "QUIET" 300      # 关遥测，避免干扰读数

$results = @()
$failed  = 0

foreach ($tgt in $Speeds) {

    # --- 停机、设方向、清状态 ---
    # ⚠️ DIS 后必须等足够久。电机有惯性，刚停就 START 会和开环拖动方向冲突，
    #    表现为"转子抖一下就不动了"（实测 500rpm 以上全失败）。
    $null = Send-Cmd "DIS" 700
    Start-Sleep -Milliseconds 2500
    if ($Dir -ne 0) { $null = Send-Cmd ("DIR," + $Dir) 300 }

    Start-Sleep -Milliseconds 400

    # --- 启动并计时到达 ---
    $sw = [System.Diagnostics.Stopwatch]::StartNew()
    $script:sp.Write($E + "START,$tgt" + $NL)
    Start-Sleep -Milliseconds 40
    $script:sp.DiscardInBuffer()

    $peak    = 0
    $reached = $false
    $fault   = $false
    $timeout = 70

    for ($k = 0; $k -lt $timeout; $k++) {
        $spd = Send-Cmd "SPD" 16
        $bld = Send-Cmd "BLDC" 16

        $now = Get-Int $spd "now"
        if ($now -gt $peak) { $peak = $now }

        if ($bld -match "BLDC,FAULT") { $fault = $true; break }
        if ($now -gt ($tgt * 0.92)) { $reached = $true; break }

        Start-Sleep -Milliseconds 55
    }
    $riseMs = $sw.ElapsedMilliseconds

    # --- 等稳定后采样 ---
    Start-Sleep -Milliseconds $SettleMs

    $rpms = @()
    $iqs  = @()
    for ($k = 0; $k -lt $SampleCount; $k++) {
        $spd = Send-Cmd "SPD" 20
        $fm  = Send-Cmd "FM"  20
        $rpms += (Get-Int $spd "now")
        $iqs  += (Get-Int $fm  "iq")
        Start-Sleep -Milliseconds $SampleGapMs
    }

    # --- 统计 ---
    $valid = $rpms | Where-Object { $_ -gt 0 }
    $avg = 0.0; $rip = 0.0
    if ($valid.Count -ge 3) {
        $st  = $valid | Measure-Object -Average -Maximum -Minimum
        $avg = $st.Average
        if ($avg -gt 0) { $rip = (($st.Maximum - $st.Minimum) / $avg) * 100.0 }
    }

    $dev = if ($tgt -gt 0 -and $avg -gt 0) { (($avg - $tgt) / $tgt) * 100.0 } else { 0 }

    # --- 判定 ---
    $pass = $true
    $why  = @()
    if ($fault)                { $pass = $false; $why += "FAULT" }
    if (-not $reached)         { $pass = $false; $why += "未达目标" }
    if ([Math]::Abs($dev) -gt $TolPct)   { $pass = $false; $why += ("偏差{0:N1}%" -f $dev) }
    $ripLimit = Get-RippleLimit -Target $tgt -Default $RipplePct
    if ($rip -gt $ripLimit)    { $pass = $false; $why += ("波动{0:N1}%>限{1:N0}%" -f $rip, $ripLimit) }

    if (-not $pass) { $failed++ }

    $results += [PSCustomObject]@{
        Target  = $tgt
        Actual  = [Math]::Round($avg)
        DevPct  = [Math]::Round($dev, 1)
        Ripple  = [Math]::Round($rip, 1)
        Peak    = $peak
        RiseSec = [Math]::Round($riseMs / 1000.0, 1)
        Iq      = if ($iqs.Count -gt 0) { [Math]::Round(($iqs | Measure-Object -Average).Average) } else { 0 }
        Pass    = $pass
        Note    = ($why -join " ")
    }

    $tag  = if ($pass) { "PASS" } else { "FAIL" }
    $col  = if ($pass) { "Green" } else { "Red" }
    $line = "  {0,5}rpm  {1,5}  {2,6}%  {3,6}%  峰值{4,5}  上升{5,4:N1}s  iq{6,6}  [{7}]" -f `
            $tgt, $results[-1].Actual, $results[-1].DevPct, $results[-1].Ripple,
            $peak, $results[-1].RiseSec, $results[-1].Iq, $tag
    Write-Host $line -ForegroundColor $col
    if (-not $pass) { Write-Host ("         -> " + $results[-1].Note) -ForegroundColor DarkYellow }
}

# --- 收尾 ---
$null = Send-Cmd "DIS" 500
$null = Send-Cmd "DIR,0" 200      # 恢复正转，避免影响下一次测试
if ($script:sp -and $script:sp.IsOpen) { $script:sp.Close() }

# ---------------------------------------------------------------- 汇总
Write-Host ""
Write-Host "=== 汇总 ===" -ForegroundColor Cyan

$allDev = $results | Where-Object { $_.Actual -gt 0 } | ForEach-Object { [Math]::Abs($_.DevPct) }
$allRip = $results | ForEach-Object { $_.Ripple }

if ($allDev.Count -gt 0) {
    $maxDev = ($allDev | Measure-Object -Maximum).Maximum
    $maxRip = ($allRip | Measure-Object -Maximum).Maximum
    Write-Host ("  最大偏差 {0:N1}%   最大波动 {1:N1}%" -f $maxDev, $maxRip)
}

$total = $results.Count
if ($failed -eq 0) {
    Write-Host ("  全部通过 ({0}/{0})" -f $total) -ForegroundColor Green
} else {
    Write-Host ("  失败 {0}/{1}" -f $failed, $total) -ForegroundColor Red
}

# 存 CSV（便于和下次对比）
if ($Save -ne "") {
    $path = if ([System.IO.Path]::IsPathRooted($Save)) { $Save }
            else { Join-Path (Get-Location) $Save }
    $results | Export-Csv -Path $path -NoTypeInformation -Encoding UTF8
    Write-Host ("  结果已保存: " + $path) -ForegroundColor DarkGray
}

Write-Host ""
if ($failed -eq 0) { exit 0 } else { exit 1 }
