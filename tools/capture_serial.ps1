# 采集 ESP32-C6 串口日志到 CSV（带本机时间戳），供标定用。
#
# 用法（在项目根目录）：
#   powershell -ExecutionPolicy Bypass -File tools\capture_serial.ps1
#   powershell -ExecutionPolicy Bypass -File tools\capture_serial.ps1 -Seconds 180 -Out tools\calib.csv
#
# 输出格式： 时间, 原始日志行
param(
    [string]$Port = "COM8",
    [int]$Baud = 115200,
    [int]$Seconds = 120,
    [string]$Out = "tools\calib_capture.csv"
)

$sp = New-Object System.IO.Ports.SerialPort $Port, $Baud, None, 8, one
$sp.DtrEnable = $false
$sp.RtsEnable = $false
$sp.ReadTimeout = 1500

$dir = Split-Path -Parent $Out
if ($dir -and !(Test-Path $dir)) { New-Item -ItemType Directory -Path $dir | Out-Null }

try {
    $sp.Open()
} catch {
    Write-Error "打不开 $Port：$($_.Exception.Message)（是不是有别的串口监视器占着？）"
    exit 1
}

Write-Host "采集 $Port，$Seconds 秒，保存到 $Out（Ctrl+C 提前结束）"

$writer = New-Object System.IO.StreamWriter($Out, $false, [System.Text.Encoding]::UTF8)
$writer.WriteLine("timestamp,line")
$end = (Get-Date).AddSeconds($Seconds)
$esc = [char]27

try {
    while ((Get-Date) -lt $end) {
        try {
            $line = $sp.ReadLine()
        } catch {
            continue
        }
        if ($null -eq $line) { continue }
        $clean = ($line -replace "$esc\[[0-9;]*m", "").Trim()
        if ($clean -eq "") { continue }
        $ts = (Get-Date).ToString("HH:mm:ss.fff")
        $writer.WriteLine("$ts,""$($clean -replace '"', '""')""")
        $writer.Flush()
        Write-Host "$ts  $clean"
    }
} finally {
    $writer.Close()
    $sp.Close()
    Write-Host "已保存 $Out"
}
