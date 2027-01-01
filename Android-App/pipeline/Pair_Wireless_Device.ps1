<#
.SYNOPSIS
    One-time pairing helper for Android 11+ Wireless Debugging devices (phone & tablets).
.DESCRIPTION
    Starts ADB, shows live mDNS Wireless Debugging services, runs `adb pair` and `adb connect`,
    queries device model / Android version, and saves the endpoint to pipeline\devices.json.
#>
param(
    [string]$PairHostPort = '',
    [string]$PairCode = '',
    [string]$ConnectHostPort = '',
    [string]$Label = ''
)

$ErrorActionPreference = 'Stop'
$Adb = 'C:\Users\siama\AppData\Local\Android\Sdk\platform-tools\adb.exe'
$DevicesJson = Join-Path $PSScriptRoot 'devices.json'

if (-not (Test-Path $Adb)) {
    throw "adb.exe not found at $Adb"
}

Write-Host '=== Android 11+ Wireless Debugging Pairing ===' -ForegroundColor Cyan
Write-Host 'On your phone/tablet:'
Write-Host '  1. Settings -> Developer options -> Wireless debugging (ON)'
Write-Host '  2. Tap "Pair device with pairing code" to see IP:port + 6-digit code'
Write-Host ''

& $Adb start-server | Out-Null
Write-Host 'Discovered mDNS Wireless Debugging services:' -ForegroundColor Gray
$prevEap = $ErrorActionPreference
$ErrorActionPreference = 'Continue'
$mdnsOutput = & $Adb mdns services 2>&1
$ErrorActionPreference = $prevEap
$mdnsOutput | ForEach-Object { Write-Host "  $_" }
Write-Host ''

if ([string]::IsNullOrWhiteSpace($PairHostPort)) {
    $PairHostPort = (Read-Host 'Pairing IP:port (e.g. 192.168.0.105:37123)').Trim()
}
if ([string]::IsNullOrWhiteSpace($PairCode)) {
    $PairCode = (Read-Host '6-digit Wi-Fi pairing code').Trim()
}

$pairIp = ''
if ($PairHostPort -match '^([0-9]+\.[0-9]+\.[0-9]+\.[0-9]+):[0-9]+$') {
    $pairIp = $Matches[1]
}

Write-Host "Pairing with $PairHostPort ..." -ForegroundColor Yellow
$prevEap = $ErrorActionPreference
$ErrorActionPreference = 'Continue'
$pairOut = & $Adb pair $PairHostPort $PairCode 2>&1
$pairExit = $LASTEXITCODE
$ErrorActionPreference = $prevEap
$pairText = ($pairOut | ForEach-Object { $_.ToString() }) -join "`n"
Write-Host $pairText
if ($pairExit -ne 0 -or $pairText -notmatch 'Successfully paired') {
    Write-Host ''
    Write-Host 'Tip: If you see "protocol fault", make sure you used the IP:port inside the' -ForegroundColor Yellow
    Write-Host '"Pair device with pairing code" popup (NOT the main Wireless debugging port),' -ForegroundColor Yellow
    Write-Host 'and keep that popup open while typing. If already paired, just run adb connect.' -ForegroundColor Yellow
    throw "Pairing failed for $PairHostPort."
}

if ([string]::IsNullOrWhiteSpace($ConnectHostPort)) {
    Write-Host ''
    Write-Host 'Now look at the main "Wireless debugging" screen for the IP address & Port (different port than pairing).'
    $ConnectHostPort = (Read-Host 'Connect IP:port (leave blank to auto-detect via mDNS)').Trim()
}

if ([string]::IsNullOrWhiteSpace($ConnectHostPort)) {
    $prevEap = $ErrorActionPreference
    $ErrorActionPreference = 'Continue'
    $mdnsAfter = & $Adb mdns services 2>&1
    $ErrorActionPreference = $prevEap
    foreach ($line in $mdnsAfter) {
        $s = $line.ToString()
        if ($s -match '_adb-tls-connect\._tcp\.\s+([0-9]+\.[0-9]+\.[0-9]+\.[0-9]+:[0-9]+)') {
            $candidate = $Matches[1]
            if ([string]::IsNullOrWhiteSpace($pairIp) -or $candidate.StartsWith("$pairIp`:")) {
                $ConnectHostPort = $candidate
                break
            }
        }
    }
}

if ([string]::IsNullOrWhiteSpace($ConnectHostPort)) {
    $ConnectHostPort = (Read-Host 'mDNS did not detect it yet. Enter main Wireless debugging IP:port').Trim()
}
if ([string]::IsNullOrWhiteSpace($ConnectHostPort)) {
    throw 'Connect IP:port is required to connect and save the device.'
}

Write-Host "Connecting to $ConnectHostPort ..." -ForegroundColor Yellow
$prevEap = $ErrorActionPreference
$ErrorActionPreference = 'Continue'
$connectOut = & $Adb connect $ConnectHostPort 2>&1
$connectExit = $LASTEXITCODE
$ErrorActionPreference = $prevEap
Write-Host (($connectOut | ForEach-Object { $_.ToString() }) -join "`n")
if ($connectExit -ne 0) {
    throw "adb connect failed for $ConnectHostPort"
}

$model = ((& $Adb -s $ConnectHostPort shell getprop ro.product.model 2>$null) | Out-String).Trim()
$androidVer = ((& $Adb -s $ConnectHostPort shell getprop ro.build.version.release 2>$null) | Out-String).Trim()
if ([string]::IsNullOrWhiteSpace($Label)) {
    if (-not [string]::IsNullOrWhiteSpace($model)) {
        $Label = $model
    } else {
        $Label = $ConnectHostPort
    }
}

$devices = @()
if (Test-Path $DevicesJson) {
    $raw = Get-Content $DevicesJson -Raw
    if (-not [string]::IsNullOrWhiteSpace($raw)) {
        $parsed = $raw | ConvertFrom-Json
        if ($parsed -is [System.Array]) {
            $devices = @($parsed)
        } elseif ($null -ne $parsed) {
            $devices = @($parsed)
        }
    }
}

$updated = @($devices | Where-Object { $_.endpoint -ne $ConnectHostPort })
$updated += [PSCustomObject]@{
    label          = $Label
    endpoint       = $ConnectHostPort
    model          = $model
    androidVersion = $androidVer
    pairedAt       = (Get-Date).ToString('o')
}

$utf8NoBom = New-Object System.Text.UTF8Encoding($false)
$jsonText = ConvertTo-Json -InputObject $updated -Depth 4
[System.IO.File]::WriteAllText($DevicesJson, $jsonText, $utf8NoBom)

Write-Host ''
Write-Host "Paired and saved: $Label ($model, Android $androidVer) -> $ConnectHostPort" -ForegroundColor Green
Write-Host "Device registry: $DevicesJson"
