<#
.SYNOPSIS
    Builds and wirelessly pushes the Arm Remote APK to all connected Android 11+ devices.
.DESCRIPTION
    Auto-discovers Android 11+ Wireless Debugging devices via `adb mdns services`, tries saved
    endpoints from pipeline\devices.json, and installs using Google's verified `android install`
    CLI (--use-delta-install) with automatic fallback to `adb install -r`.
#>
param(
    [ValidateSet('release', 'debug')]
    [string]$Variant = 'release',
    [switch]$SkipBuild,
    [switch]$NoLaunch,
    [string]$Device = '',
    [switch]$DryRun
)

$ErrorActionPreference = 'Stop'
$ProjectDir = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$JavaHome = 'C:\Users\siama\AppData\Local\Programs\TemurinJDK17\jdk-17.0.21.1+2'
$Adb = 'C:\Users\siama\AppData\Local\Android\Sdk\platform-tools\adb.exe'
$AndroidCli = 'C:\Users\siama\AppData\AndroidCLI\android.exe'
$ApkSigner = 'C:\Users\siama\AppData\Local\Android\Sdk\build-tools\36.0.0\apksigner.bat'
$DevicesJson = Join-Path $PSScriptRoot 'devices.json'
$PackageName = 'com.digitaltwin.armremote'
$MainActivity = 'com.digitaltwin.armremote/.MainActivity'

$env:JAVA_HOME = $JavaHome
$env:PATH = "$JavaHome\bin;$env:PATH"

if (-not (Test-Path $Adb)) {
    throw "adb.exe not found at $Adb"
}

$gradleTask = 'assembleRelease'
$apkRelPath = 'app\build\outputs\apk\release\app-release.apk'
if ($Variant -eq 'debug') {
    $gradleTask = 'assembleDebug'
    $apkRelPath = 'app\build\outputs\apk\debug\app-debug.apk'
}
$apkPath = Join-Path $ProjectDir $apkRelPath

if (-not $SkipBuild) {
    Write-Host "Building $Variant APK ($gradleTask)..." -ForegroundColor Cyan
    Push-Location $ProjectDir
    try {
        & (Join-Path $ProjectDir 'gradlew.bat') $gradleTask --no-daemon
        if ($LASTEXITCODE -ne 0) {
            throw "Gradle build failed with exit code $LASTEXITCODE"
        }
    } finally {
        Pop-Location
    }
}

if (-not (Test-Path $apkPath)) {
    throw "APK not found at $apkPath. Run without -SkipBuild first."
}

$apkInfo = Get-Item $apkPath
$apkSizeMb = [Math]::Round($apkInfo.Length / 1MB, 2)
$certLine = 'unsigned/unknown'
if (Test-Path $ApkSigner) {
    $certOut = & $ApkSigner verify --print-certs $apkPath 2>&1
    $shaLine = $certOut | Where-Object { $_ -match 'SHA-256 digest:' } | Select-Object -First 1
    if ($shaLine) {
        $certLine = ($shaLine.ToString() -replace '^\s*', '')
    }
}

Write-Host "APK: $apkPath ($apkSizeMb MB)" -ForegroundColor Gray
Write-Host "Signing cert: $certLine" -ForegroundColor Gray

# Start ADB and auto-discover Wireless Debugging endpoints
& $Adb start-server | Out-Null

$discoveredEndpoints = New-Object System.Collections.Generic.List[string]
$mdnsLines = & $Adb mdns services 2>&1
foreach ($line in $mdnsLines) {
    if ($line -match '_adb-tls-connect\._tcp\.\s+([0-9]+\.[0-9]+\.[0-9]+\.[0-9]+:[0-9]+)') {
        $ep = $Matches[1]
        if (-not $discoveredEndpoints.Contains($ep)) {
            $discoveredEndpoints.Add($ep)
        }
    }
}

if (Test-Path $DevicesJson) {
    $raw = Get-Content $DevicesJson -Raw
    if (-not [string]::IsNullOrWhiteSpace($raw)) {
        $saved = $raw | ConvertFrom-Json
        if ($saved -isnot [System.Array]) { $saved = @($saved) }
        foreach ($entry in $saved) {
            $ep = [string]$entry.endpoint
            if (-not [string]::IsNullOrWhiteSpace($ep) -and -not $discoveredEndpoints.Contains($ep)) {
                $discoveredEndpoints.Add($ep)
            }
        }
    }
}

if ([string]::IsNullOrWhiteSpace($Device)) {
    foreach ($ep in $discoveredEndpoints) {
        & $Adb connect $ep 2>&1 | Out-Null
    }
}

# Collect connected devices
$onlineDevices = @()
$adbLines = & $Adb devices -l 2>&1
foreach ($line in $adbLines) {
    $trimmed = $line.Trim()
    if ([string]::IsNullOrWhiteSpace($trimmed) -or $trimmed -like 'List of devices*') {
        continue
    }
    if ($trimmed -match '^(\S+)\s+(\S+)(.*)$') {
        $serial = $Matches[1]
        $state = $Matches[2]
        $rest = $Matches[3]
        if ($state -eq 'unauthorized') {
            Write-Host "WARNING: Device $serial is unauthorized. Accept the debugging prompt on screen." -ForegroundColor Yellow
            continue
        }
        if ($state -eq 'offline') {
            Write-Host "WARNING: Device $serial is offline. Skipping." -ForegroundColor Yellow
            continue
        }
        if ($state -eq 'device') {
            if (-not [string]::IsNullOrWhiteSpace($Device) -and $serial -ne $Device) {
                continue
            }
            $model = $serial
            if ($rest -match 'model:(\S+)') {
                $model = $Matches[1]
            }
            $onlineDevices += [PSCustomObject]@{
                Serial = $serial
                Model  = $model
            }
        }
    }
}

if ($DryRun) {
    Write-Host ''
    Write-Host '=== DRY RUN SUMMARY ===' -ForegroundColor Cyan
    Write-Host "Variant       : $Variant"
    Write-Host "APK           : $apkPath ($apkSizeMb MB)"
    Write-Host "Android CLI   : $(Test-Path $AndroidCli)"
    Write-Host "Discovered EP : $($discoveredEndpoints.Count)"
    Write-Host "Online Target : $($onlineDevices.Count)"
    if ($onlineDevices.Count -gt 0) {
        $onlineDevices | Format-Table -AutoSize
    } else {
        Write-Host 'No wireless/USB ADB devices currently online. Run Pair_Wireless_Device.ps1 to pair.' -ForegroundColor Yellow
    }
    exit 0
}

if ($onlineDevices.Count -eq 0) {
    Write-Host 'No online Android devices found.' -ForegroundColor Yellow
    Write-Host 'Run pipeline\Pair_Wireless_Device.ps1 once on each Android 11+ phone/tablet while on the same Wi-Fi.'
    exit 1
}

$results = @()
foreach ($dev in $onlineDevices) {
    $sw = [System.Diagnostics.Stopwatch]::StartNew()
    $status = 'FAILED'
    $method = 'android-cli'

    Write-Host "Installing to $($dev.Model) ($($dev.Serial))..." -ForegroundColor Cyan
    $installed = $false

    if (Test-Path $AndroidCli) {
        & $AndroidCli install --device $dev.Serial --apks $apkPath --use-delta-install
        if ($LASTEXITCODE -eq 0) {
            $installed = $true
        } else {
            Write-Host "  android install returned $LASTEXITCODE; falling back to adb install -r ..." -ForegroundColor Yellow
        }
    }

    if (-not $installed) {
        $method = 'adb'
        & $Adb -s $dev.Serial install -r $apkPath
        if ($LASTEXITCODE -eq 0) {
            $installed = $true
        }
    }

    if ($installed) {
        $status = "OK ($method)"
        if (-not $NoLaunch) {
            & $Adb -s $dev.Serial shell am start -n $MainActivity 2>&1 | Out-Null
        }
    }

    $sw.Stop()
    $results += [PSCustomObject]@{
        Model    = $dev.Model
        Serial   = $dev.Serial
        Status   = $status
        Duration = ('{0:N1}s' -f $sw.Elapsed.TotalSeconds)
    }
}

Write-Host ''
Write-Host '=== Push Summary ===' -ForegroundColor Green
$results | Format-Table -AutoSize

$failed = @($results | Where-Object { $_.Status -eq 'FAILED' })
if ($failed.Count -gt 0) {
    exit 1
}
