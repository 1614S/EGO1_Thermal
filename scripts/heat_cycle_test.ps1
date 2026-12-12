<#
heat_cycle_test.ps1 —— 加热到平台 → 断开 → 记录衰减，一条命令完成 τ 辨识所需实验

为什么要有这个脚本：
    测 τ 必须从"断电那一刻"开始拟合。如果先断电再开始采集，曲线的快速段已经丢了，
    剩下的平台段拟合不出 τ（上一次就是这么测废的）。

用法（建议后台跑）：
    pwsh -File scripts\heat_cycle_test.ps1 -Port COM4 -HeatSeconds 600 -CoolSeconds 600

产物：
    results\<Csv>            每行一帧，含 phase 列（heat / cool）
    results\<Csv>.meta.json  切换时刻、室温、设定值、帧数统计
#>
param(
    [string]$Port = "COM4",
    [int]$Baud = 115200,
    [double]$HeatSE = 60.0,          # 加热设定值：设到板上达不到的值 → 加热器恒 100 %
    [int]$HeatSeconds = 600,         # 加热阶段时长（等平台，τ 大时要够长）
    [int]$CoolSeconds = 600,         # 冷却阶段时长
    [string]$Csv = "results\heat_cycle.csv"
)

$ErrorActionPreference = "Stop"

function Get-Crc16([byte[]]$d, [int]$len) {
    $crc = 0xFFFF
    for ($i = 0; $i -lt $len; $i++) {
        $crc = $crc -bxor ([int]$d[$i] -shl 8)
        for ($b = 0; $b -lt 8; $b++) {
            if ($crc -band 0x8000) { $crc = (($crc -shl 1) -bxor 0x1021) -band 0xFFFF }
            else { $crc = ($crc -shl 1) -band 0xFFFF }
        }
    }
    return $crc
}
function Q8([int]$lo, [int]$hi) {
    $v = $lo -bor ($hi -shl 8); if ($v -ge 32768) { $v -= 65536 }; return $v / 256.0
}

$dir = Split-Path -Parent $Csv
if ($dir -and -not (Test-Path $dir)) { New-Item -ItemType Directory -Path $dir -Force | Out-Null }
$csvPath = if (Test-Path $Csv) { $Csv } else { Join-Path (Get-Location) $Csv }

$sp = New-Object System.IO.Ports.SerialPort $Port, $Baud, "None", 8, "One"
$sp.ReadTimeout = 300
$sp.Open()

$buf  = New-Object System.Collections.Generic.List[byte]
$rows = New-Object System.Collections.Generic.List[string]
$rows.Add("t_s,phase,tj_c,text_c,rh_pct,tset_c,duty,gear,state,f_mhz,p_mw,hduty")
$sw = [System.Diagnostics.Stopwatch]::StartNew()
$tSwitch = -1.0
$frameCount = 0
$heatEndTj = $null
$coolEndTj = $null

function Pump([int]$ms) {
    $t0 = [System.Diagnostics.Stopwatch]::StartNew()
    while ($t0.Elapsed.TotalMilliseconds -lt $ms) {
        $chunk = New-Object byte[] 256
        $n = 0
        try { $n = $sp.Read($chunk, 0, 256) } catch { $n = 0 }
        if ($n -le 0) { continue }
        for ($i = 0; $i -lt $n; $i++) { $script:buf.Add($chunk[$i]) }
        while ($true) {
            $sync = -1
            for ($i = 0; $i -lt $script:buf.Count - 1; $i++) {
                if ($script:buf[$i] -eq 0xA5 -and $script:buf[$i + 1] -eq 0x5A) { $sync = $i; break }
            }
            if ($sync -lt 0) { break }
            if ($sync -gt 0) { $script:buf.RemoveRange(0, $sync) }
            if ($script:buf.Count -lt 32) { break }
            $f = $script:buf.GetRange(0, 32).ToArray()
            if (([int]$f[30] -bor ([int]$f[31] -shl 8)) -ne (Get-Crc16 ($f[2..29]) 28)) {
                $script:buf.RemoveRange(0, 1); continue
            }
            $script:buf.RemoveRange(0, 32)
            $script:frameCount++
            $phase = if ($script:tSwitch -lt 0) { "heat" } else { "cool" }
            $t = $script:sw.Elapsed.TotalSeconds
            $script:rows.Add(("{0:F2},{1},{2:F2},{3:F2},{4:F1},{5:F2},{6},{7},{8},{9:F1},{10},{11}" -f `
                $t, $phase, (Q8 $f[10] $f[11]), (Q8 $f[12] $f[13]),
                (([int]$f[14] -bor ([int]$f[15] -shl 8)) / 10.0), (Q8 $f[16] $f[17]),
                ([int]$f[18] -bor ([int]$f[19] -shl 3)), [int]$f[20], [int]$f[21],
                (([int]$f[22] -bor ([int]$f[23] -shl 8)) / 10.0),
                ([int]$f[24] -bor ([int]$f[25] -shl 8)), 0))
            if ($phase -eq "heat") { $script:heatEndTj = Q8 $f[10] $f[11] }
            else { $script:coolEndTj = Q8 $f[10] $f[11] }
        }
    }
}

try {
    Write-Host ("[1/3] 加热：SE={0}，持续 {1} 秒（等平台）..." -f $HeatSE, $HeatSeconds)
    $sp.Write(("SE={0:F1}`r" -f $HeatSE))
    Pump ($HeatSeconds * 1000)

    Write-Host ("[2/3] 断开加热（SE=0），开始记录衰减 {0} 秒..." -f $CoolSeconds)
    $tSwitch = $sw.Elapsed.TotalSeconds
    $sp.Write("SE=0.0`r")
    Pump ($CoolSeconds * 1000)
} finally {
    $sp.Close()
}

Write-Host "[3/3] 落盘..."
$rows | Set-Content -Path $csvPath -Encoding utf8

$meta = [pscustomobject]@{
    port          = $Port
    heat_se       = $HeatSE
    heat_seconds  = $HeatSeconds
    cool_seconds  = $CoolSeconds
    t_switch_s    = [math]::Round($tSwitch, 2)
    tj_at_switch  = if ($null -ne $heatEndTj) { [math]::Round($heatEndTj, 2) } else { $null }
    tj_end        = if ($null -ne $coolEndTj) { [math]::Round($coolEndTj, 2) } else { $null }
    frames        = $frameCount
    drop_k        = if ($null -ne $heatEndTj -and $null -ne $coolEndTj) { [math]::Round($heatEndTj - $coolEndTj, 2) } else { $null }
    csv           = $csvPath
}
$meta | ConvertTo-Json | Set-Content -Path ($csvPath + ".meta.json") -Encoding utf8
Write-Host ""
Write-Host "==== 结果 ===="
Write-Host ("帧数        : {0}" -f $frameCount)
Write-Host ("加热末温度  : {0} ℃（断电时刻 t={1:F0} s）" -f $meta.tj_at_switch, $tSwitch)
Write-Host ("冷却末温度  : {0} ℃" -f $meta.tj_end)
Write-Host ("总降幅      : {0} K" -f $meta.drop_k)
Write-Host ("CSV -> {0}" -f $csvPath)
