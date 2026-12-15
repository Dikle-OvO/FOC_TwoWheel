#requires -Version 7
<#
.SYNOPSIS
  平衡小车 (DengFOC V4) 一键编译 + 局域网自动发现 + OTA 无线推包

.DESCRIPTION
  1. 调用 PlatformIO 编译固件 (.pio/build/lolin32_lite/firmware.bin)
  2. 通过 UDP 广播信标 (端口 4211) 或 PING 主动探测 (端口 4210) 发现小车 IP
  3. 将固件推送到 http://<小车IP>/ota，等待 ESP32 重启并重新上线

.EXAMPLE
  .\deploy.ps1                  # 编译 + 自动扫描 + 推包
  .\deploy.ps1 -TargetIp 192.168.1.5   # 跳过扫描，直接推到指定 IP
  .\deploy.ps1 -SkipBuild       # 跳过编译，用现有固件直接推包
#>
param(
    [string]$TargetIp = "",
    [switch]$SkipBuild,
    [int]$TimeoutSec = 15
)

$ErrorActionPreference = 'Stop'

$pioEnv     = 'lolin32_lite'
$binPath    = Join-Path $PSScriptRoot ".pio\build\$pioEnv\firmware.bin"
$beaconPort = 4211    # 固件每秒广播信标 {"tag":"DENGFOC_BAL_V4","ip":...}
$ctrlPort   = 4210    # 固件监听 PING 并回复 PONG ip=...
$deviceTag  = 'DENGFOC_BAL_V4'

function Find-Pio {
    foreach ($name in 'pio', 'platformio') {
        $c = Get-Command $name -ErrorAction SilentlyContinue
        if ($c) { return $c.Source }
    }
    $fallback = Join-Path $env:USERPROFILE '.platformio\penv\Scripts\pio.exe'
    if (Test-Path $fallback) { return $fallback }
    throw "未找到 pio 命令，请先安装 PlatformIO"
}

# 双通道发现：被动收信标 + 主动 PING 广播，谁先命中用谁
function Find-CarIp {
    param([int]$TimeoutSec)

    $beacon = $null
    $probe  = [System.Net.Sockets.UdpClient]::new(0)
    try {
        try {
            $beacon = [System.Net.Sockets.UdpClient]::new($beaconPort)
        } catch {
            Write-Host "  (端口 $beaconPort 被占用，仅使用主动探测)" -ForegroundColor DarkYellow
        }
        $probe.Connect([System.Net.IPEndPoint]::new([System.Net.IPAddress]::Broadcast, $ctrlPort))
        $pingBytes = [System.Text.Encoding]::ASCII.GetBytes('PING')
        $ipPattern = '(\d{1,3}(?:\.\d{1,3}){3})'

        $deadline = (Get-Date).AddSeconds($TimeoutSec)
        $nextPing = [datetime]::MinValue
        while ((Get-Date) -lt $deadline) {
            if ((Get-Date) -ge $nextPing) {
                try { $probe.Send($pingBytes, $pingBytes.Length) | Out-Null } catch {}
                $nextPing = (Get-Date).AddSeconds(1)
                Write-Host "." -NoNewline
            }
            if ($beacon -and $beacon.Available) {
                $ep = [System.Net.IPEndPoint]::new([System.Net.IPAddress]::Any, 0)
                $msg = [System.Text.Encoding]::UTF8.GetString($beacon.Receive([ref]$ep))
                if ($msg -match ('"tag"\s*:\s*"' + $deviceTag + '"') -and $msg -match ('"ip"\s*:\s*"' + $ipPattern + '"')) {
                    return @{ Ip = $Matches[1]; Via = 'UDP 广播信标' }
                }
            }
            if ($probe.Available) {
                $ep = [System.Net.IPEndPoint]::new([System.Net.IPAddress]::Any, 0)
                $msg = [System.Text.Encoding]::ASCII.GetString($probe.Receive([ref]$ep))
                if ($msg -match ('PONG\s+ip=' + $ipPattern)) {
                    return @{ Ip = $Matches[1]; Via = 'PING 主动探测' }
                }
            }
            Start-Sleep -Milliseconds 100
        }
    } finally {
        if ($beacon) { $beacon.Close() }
        $probe.Close()
    }
    return $null
}

# ---------- 1. 编译 ----------
if (-not $SkipBuild) {
    Write-Host "`n[1/4] 编译固件 (env: $pioEnv)..." -ForegroundColor Cyan
    $pio = Find-Pio
    Push-Location $PSScriptRoot
    try {
        & $pio run -e $pioEnv
        if ($LASTEXITCODE -ne 0) { throw "编译失败 (exit code $LASTEXITCODE)" }
    } finally {
        Pop-Location
    }
} else {
    Write-Host "`n[1/4] 跳过编译 (-SkipBuild)" -ForegroundColor DarkYellow
}

if (-not (Test-Path $binPath)) { throw "找不到固件文件: $binPath" }
$sizeKb = [math]::Round((Get-Item $binPath).Length / 1KB)
Write-Host "固件就绪: $binPath ($sizeKb KB)" -ForegroundColor Green

# ---------- 2. 发现小车 ----------
if (-not $TargetIp) {
    Write-Host "`n[2/4] 扫描局域网中的平衡小车 (最多 ${TimeoutSec}s)" -ForegroundColor Cyan -NoNewline
    $found = Find-CarIp -TimeoutSec $TimeoutSec
    Write-Host ""
    if (-not $found) {
        throw "未发现平衡小车。请确认: 小车已上电且连入 WiFi、电脑与小车在同一网段;`n也可以用 -TargetIp <IP> 直接指定 (串口日志里有小车 IP)"
    }
    $TargetIp = $found.Ip
    Write-Host "发现小车: $TargetIp (via $($found.Via))" -ForegroundColor Green
} else {
    Write-Host "`n[2/4] 使用指定 IP: $TargetIp (跳过扫描)" -ForegroundColor DarkYellow
}

# ---------- 3. OTA 推包 ----------
Write-Host "`n[3/4] OTA 无线推包 -> http://$TargetIp/ota" -ForegroundColor Cyan
try {
    $resp = & curl.exe --progress-bar -S --connect-timeout 10 --max-time 300 `
        -F "update=@$binPath" "http://$TargetIp/ota"
} catch {
    throw "OTA 请求失败: $_"
}
if ($LASTEXITCODE -ne 0) { throw "OTA 上传失败 (curl exit $LASTEXITCODE)" }
Write-Host "小车应答: $resp"
if ("$resp" -notmatch 'OTA_OK') { throw "OTA 升级失败，小车应答: $resp" }

# ---------- 4. 等待重启上线 ----------
Write-Host "`n[4/4] 等待小车重启并重新上线 (最多 90s)..." -ForegroundColor Cyan
$deadline = (Get-Date).AddSeconds(90)
while ((Get-Date) -lt $deadline) {
    Start-Sleep -Seconds 2
    $st = & curl.exe -sS --connect-timeout 3 --max-time 5 "http://$TargetIp/status" 2>$null
    if ($LASTEXITCODE -eq 0 -and "$st" -match '"pitch"') {
        Write-Host "小车已带着新固件重新上线: $st" -ForegroundColor Green
        Write-Host "`n=== OTA 完成 ===" -ForegroundColor Green
        exit 0
    }
    Write-Host "." -NoNewline
}
Write-Host ""
Write-Host "警告: 90s 内未检测到小车重新上线，请手动检查 http://$TargetIp/status" -ForegroundColor Yellow
exit 1
