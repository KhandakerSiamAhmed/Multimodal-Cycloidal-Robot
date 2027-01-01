<#
.SYNOPSIS
    One-Click Windows GUI app to connect all paired Android devices (phone & tablet)
    over Wi-Fi and push Arm Remote updates wirelessly.
#>
Add-Type -AssemblyName System.Windows.Forms
Add-Type -AssemblyName System.Drawing

[System.Windows.Forms.Application]::EnableVisualStyles()

$Script:PipelineDir = $PSScriptRoot
$Script:ProjectDir  = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$Script:DevicesJson = Join-Path $PSScriptRoot 'devices.json'
$Script:Adb         = 'C:\Users\siama\AppData\Local\Android\Sdk\platform-tools\adb.exe'
$Script:AndroidCli  = 'C:\Users\siama\AppData\AndroidCLI\android.exe'
$Script:JavaHome    = 'C:\Users\siama\AppData\Local\Programs\TemurinJDK17\jdk-17.0.21.1+2'
$Script:ApkRelease  = Join-Path $Script:ProjectDir 'app\build\outputs\apk\release\app-release.apk'
$Script:MainActivity = 'com.digitaltwin.armremote/.MainActivity'

$env:JAVA_HOME = $Script:JavaHome
$env:PATH = "$Script:JavaHome\bin;$env:PATH"

# Precision Graphite palette (matches Digital Twin & Android app)
$BgApp       = [System.Drawing.Color]::FromArgb(17, 18, 20)
$BgSurface   = [System.Drawing.Color]::FromArgb(22, 23, 26)
$BgRaised    = [System.Drawing.Color]::FromArgb(29, 31, 36)
$BorderColor = [System.Drawing.Color]::FromArgb(38, 41, 48)
$TextPrimary = [System.Drawing.Color]::FromArgb(229, 231, 235)
$TextMuted   = [System.Drawing.Color]::FromArgb(140, 148, 160)
$AccentBlue  = [System.Drawing.Color]::FromArgb(59, 130, 246)
$StatusOk    = [System.Drawing.Color]::FromArgb(34, 197, 94)
$StatusWarn  = [System.Drawing.Color]::FromArgb(217, 155, 38)
$StatusErr   = [System.Drawing.Color]::FromArgb(220, 38, 38)

function Load-SavedDevices {
    if (-not (Test-Path $Script:DevicesJson)) { return @() }
    try {
        $raw = Get-Content $Script:DevicesJson -Raw
        if ([string]::IsNullOrWhiteSpace($raw)) { return @() }
        $parsed = $raw | ConvertFrom-Json
        if ($parsed -is [System.Array]) { return @($parsed) }
        if ($null -ne $parsed) { return @($parsed) }
    } catch {}
    return @()
}

function Save-DeviceEntry([string]$endpoint, [string]$model, [string]$androidVer) {
    $devices = @(Load-SavedDevices)
    $updated = @($devices | Where-Object { $_.endpoint -ne $endpoint })
    $label = if ([string]::IsNullOrWhiteSpace($model)) { $endpoint } else { $model }
    $updated += [PSCustomObject]@{
        label          = $label
        endpoint       = $endpoint
        model          = $model
        androidVersion = $androidVer
        pairedAt       = (Get-Date).ToString('o')
    }
    $utf8NoBom = New-Object System.Text.UTF8Encoding($false)
    [System.IO.File]::WriteAllText($Script:DevicesJson, (ConvertTo-Json -InputObject $updated -Depth 4), $utf8NoBom)
}

function Invoke-AdbQuiet([string[]]$adbArgs) {
    $prev = $ErrorActionPreference
    $ErrorActionPreference = 'Continue'
    $out = & $Script:Adb @adbArgs 2>&1
    $code = $LASTEXITCODE
    $ErrorActionPreference = $prev
    return [PSCustomObject]@{
        ExitCode = $code
        Text     = (($out | ForEach-Object { $_.ToString() }) -join "`n").Trim()
        Lines    = @($out | ForEach-Object { $_.ToString() })
    }
}

function Append-Log([string]$msg) {
    $ts = (Get-Date).ToString('HH:mm:ss')
    $logBox.AppendText("[$ts] $msg`r`n")
    $logBox.SelectionStart = $logBox.TextLength
    $logBox.ScrollToCaret()
    [System.Windows.Forms.Application]::DoEvents()
}

function Get-OnlineDeviceMap {
    $map = @{}
    $res = Invoke-AdbQuiet @('devices', '-l')
    foreach ($line in $res.Lines) {
        $t = $line.Trim()
        if ([string]::IsNullOrWhiteSpace($t) -or $t -like 'List of devices*') { continue }
        if ($t -match '^(\S+)\s+(\S+)(.*)$') {
            $serial = $Matches[1]
            $state  = $Matches[2]
            $rest   = $Matches[3]
            $model  = $serial
            if ($rest -match 'model:(\S+)') { $model = $Matches[1] }
            $map[$serial] = [PSCustomObject]@{ Serial = $serial; State = $state; Model = $model }
        }
    }
    return $map
}

function Refresh-DeviceList {
    $deviceList.Items.Clear()
    $onlineMap = Get-OnlineDeviceMap
    $saved = @(Load-SavedDevices)
    $shownSerials = New-Object System.Collections.Generic.HashSet[string]

    foreach ($d in $saved) {
        $ep = [string]$d.endpoint
        [void]$shownSerials.Add($ep)
        $status = 'Offline'
        $color = $TextMuted
        if ($onlineMap.ContainsKey($ep)) {
            $st = $onlineMap[$ep].State
            if ($st -eq 'device') { $status = 'Online'; $color = $StatusOk }
            elseif ($st -eq 'unauthorized') { $status = 'Unauthorized'; $color = $StatusWarn }
            else { $status = $st; $color = $StatusWarn }
        }
        $label = if ($d.label) { [string]$d.label } else { $ep }
        $ver = if ($d.androidVersion) { "Android $($d.androidVersion)" } else { '-' }
        $item = New-Object System.Windows.Forms.ListViewItem($label)
        [void]$item.SubItems.Add($ep)
        [void]$item.SubItems.Add($ver)
        [void]$item.SubItems.Add($status)
        $item.ForeColor = $color
        [void]$deviceList.Items.Add($item)
    }

    foreach ($key in $onlineMap.Keys) {
        if (-not $shownSerials.Contains($key)) {
            $info = $onlineMap[$key]
            $status = if ($info.State -eq 'device') { 'Online' } else { $info.State }
            $color = if ($info.State -eq 'device') { $StatusOk } else { $StatusWarn }
            $item = New-Object System.Windows.Forms.ListViewItem($info.Model)
            [void]$item.SubItems.Add($info.Serial)
            [void]$item.SubItems.Add('Wi-Fi/USB')
            [void]$item.SubItems.Add($status)
            $item.ForeColor = $color
            [void]$deviceList.Items.Add($item)
        }
    }

    $onlineCount = @($onlineMap.Values | Where-Object { $_.State -eq 'device' }).Count
    $statusLabel.Text = "$onlineCount device(s) online"
    $statusLabel.ForeColor = if ($onlineCount -gt 0) { $StatusOk } else { $TextMuted }
}

function Connect-AllDevices {
    Append-Log 'Starting ADB & scanning for Wireless Debugging devices...'
    [void](Invoke-AdbQuiet @('start-server'))

    $endpoints = New-Object System.Collections.Generic.List[string]
    $mdns = Invoke-AdbQuiet @('mdns', 'services')
    foreach ($line in $mdns.Lines) {
        if ($line -match '_adb-tls-connect\._tcp\.\s+([0-9]+\.[0-9]+\.[0-9]+\.[0-9]+:[0-9]+)') {
            $ep = $Matches[1]
            if (-not $endpoints.Contains($ep)) { $endpoints.Add($ep) }
        }
    }

    foreach ($d in @(Load-SavedDevices)) {
        $ep = [string]$d.endpoint
        if (-not [string]::IsNullOrWhiteSpace($ep) -and -not $endpoints.Contains($ep)) {
            $endpoints.Add($ep)
        }
    }

    foreach ($ep in $endpoints) {
        $res = Invoke-AdbQuiet @('connect', $ep)
        $line = ($res.Text -replace '\r?\n', ' ').Trim()
        if ($line -match 'connected to') {
            Append-Log "Connected: $ep"
        } else {
            Append-Log "Could not reach $ep ($line)"
        }
    }

    Refresh-DeviceList
}

function Set-Busy([bool]$busy) {
    $btnConnect.Enabled = -not $busy
    $btnPush.Enabled    = -not $busy
    $btnQuickAdd.Enabled = -not $busy
    $btnGitHub.Enabled  = -not $busy
    $btnPair.Enabled    = -not $busy
    $form.Cursor = if ($busy) { [System.Windows.Forms.Cursors]::WaitCursor } else { [System.Windows.Forms.Cursors]::Default }
    [System.Windows.Forms.Application]::DoEvents()
}

function Push-ToAllOnline {
    Set-Busy $true
    try {
        Connect-AllDevices
        $onlineMap = Get-OnlineDeviceMap
        $targets = @($onlineMap.Values | Where-Object { $_.State -eq 'device' })
        if ($targets.Count -eq 0) {
            Append-Log 'No online devices found. Make sure Wireless debugging is ON on phone/tablet.'
            return
        }

        if (-not $chkSkipBuild.Checked) {
            Append-Log 'Building signed release APK (gradlew assembleRelease)...'
            Push-Location $Script:ProjectDir
            try {
                $prev = $ErrorActionPreference
                $ErrorActionPreference = 'Continue'
                & (Join-Path $Script:ProjectDir 'gradlew.bat') assembleRelease --no-daemon 2>&1 | Out-Null
                $buildCode = $LASTEXITCODE
                $ErrorActionPreference = $prev
                if ($buildCode -ne 0) {
                    Append-Log "ERROR: Gradle build failed (exit code $buildCode)."
                    return
                }
            } finally {
                Pop-Location
            }
            Append-Log 'Build succeeded.'
        }

        if (-not (Test-Path $Script:ApkRelease)) {
            Append-Log "ERROR: APK not found at $Script:ApkRelease"
            return
        }

        foreach ($t in $targets) {
            $sw = [System.Diagnostics.Stopwatch]::StartNew()
            Append-Log "Pushing to $($t.Model) ($($t.Serial))..."
            $installed = $false
            if (Test-Path $Script:AndroidCli) {
                $prev = $ErrorActionPreference
                $ErrorActionPreference = 'Continue'
                $cliOut = & $Script:AndroidCli install --device $t.Serial --apks $Script:ApkRelease --use-delta-install 2>&1
                $cliCode = $LASTEXITCODE
                $ErrorActionPreference = $prev
                if ($cliCode -eq 0) {
                    $installed = $true
                    $deltaLine = $cliOut | Where-Object { $_ -match 'Delta Install:' } | Select-Object -First 1
                    if ($deltaLine) { Append-Log "  $deltaLine" }
                } else {
                    Append-Log '  android-cli fallback -> adb install -r'
                }
            }
            if (-not $installed) {
                $adbRes = Invoke-AdbQuiet @('-s', $t.Serial, 'install', '-r', $Script:ApkRelease)
                if ($adbRes.ExitCode -eq 0) {
                    $installed = $true
                } else {
                    Append-Log "  ERROR: $($adbRes.Text)"
                }
            }
            $sw.Stop()
            if ($installed) {
                [void](Invoke-AdbQuiet @('-s', $t.Serial, 'shell', 'am', 'start', '-n', $Script:MainActivity))
                Append-Log ("  OK: {0} updated & launched ({1:N1}s)" -f $t.Model, $sw.Elapsed.TotalSeconds)
            }
        }
        Refresh-DeviceList
    } finally {
        Set-Busy $false
    }
}

# --- Build Form ---
$form = New-Object System.Windows.Forms.Form
$form.Text = 'Arm Remote — One-Click Wireless Updater'
$form.Size = New-Object System.Drawing.Size(640, 520)
$form.MinimumSize = New-Object System.Drawing.Size(600, 480)
$form.StartPosition = 'CenterScreen'
$form.BackColor = $BgApp
$form.ForeColor = $TextPrimary
$form.Font = New-Object System.Drawing.Font('Segoe UI', 9.5)

# Header
$lblTitle = New-Object System.Windows.Forms.Label
$lblTitle.Text = 'Arm Remote · Wireless Devices'
$lblTitle.Font = New-Object System.Drawing.Font('Segoe UI', 13, [System.Drawing.FontStyle]::Bold)
$lblTitle.Location = New-Object System.Drawing.Point(18, 14)
$lblTitle.AutoSize = $true
$form.Controls.Add($lblTitle)

$statusLabel = New-Object System.Windows.Forms.Label
$statusLabel.Text = 'Checking...'
$statusLabel.Font = New-Object System.Drawing.Font('Segoe UI', 9.5, [System.Drawing.FontStyle]::Bold)
$statusLabel.ForeColor = $TextMuted
$statusLabel.Location = New-Object System.Drawing.Point(450, 19)
$statusLabel.Size = New-Object System.Drawing.Size(160, 22)
$statusLabel.TextAlign = 'MiddleRight'
$form.Controls.Add($statusLabel)

# Device ListView
$deviceList = New-Object System.Windows.Forms.ListView
$deviceList.Location = New-Object System.Drawing.Point(18, 52)
$deviceList.Size = New-Object System.Drawing.Size(588, 118)
$deviceList.View = 'Details'
$deviceList.FullRowSelect = $true
$deviceList.GridLines = $false
$deviceList.BackColor = $BgSurface
$deviceList.ForeColor = $TextPrimary
$deviceList.BorderStyle = 'FixedSingle'
$deviceList.Anchor = 'Top,Left,Right'
[void]$deviceList.Columns.Add('Device', 150)
[void]$deviceList.Columns.Add('Endpoint (IP:Port)', 210)
[void]$deviceList.Columns.Add('OS', 110)
[void]$deviceList.Columns.Add('Status', 100)
$form.Controls.Add($deviceList)

# Primary action buttons row
$btnConnect = New-Object System.Windows.Forms.Button
$btnConnect.Text = 'Connect Both Devices'
$btnConnect.Location = New-Object System.Drawing.Point(18, 182)
$btnConnect.Size = New-Object System.Drawing.Size(288, 42)
$btnConnect.FlatStyle = 'Flat'
$btnConnect.BackColor = $BgRaised
$btnConnect.ForeColor = $TextPrimary
$btnConnect.FlatAppearance.BorderColor = $BorderColor
$btnConnect.Font = New-Object System.Drawing.Font('Segoe UI', 10, [System.Drawing.FontStyle]::Bold)
$form.Controls.Add($btnConnect)

$btnPush = New-Object System.Windows.Forms.Button
$btnPush.Text = 'Connect & Push App to Both'
$btnPush.Location = New-Object System.Drawing.Point(318, 182)
$btnPush.Size = New-Object System.Drawing.Size(288, 42)
$btnPush.FlatStyle = 'Flat'
$btnPush.BackColor = $AccentBlue
$btnPush.ForeColor = [System.Drawing.Color]::White
$btnPush.FlatAppearance.BorderSize = 0
$btnPush.Font = New-Object System.Drawing.Font('Segoe UI', 10, [System.Drawing.FontStyle]::Bold)
$form.Controls.Add($btnPush)

# Checkbox + secondary buttons
$chkSkipBuild = New-Object System.Windows.Forms.CheckBox
$chkSkipBuild.Text = 'Skip rebuild (fast re-push of existing APK)'
$chkSkipBuild.Checked = $true
$chkSkipBuild.Location = New-Object System.Drawing.Point(20, 233)
$chkSkipBuild.AutoSize = $true
$chkSkipBuild.ForeColor = $TextMuted
$form.Controls.Add($chkSkipBuild)

$btnGitHub = New-Object System.Windows.Forms.Button
$btnGitHub.Text = 'Publish GitHub OTA'
$btnGitHub.Location = New-Object System.Drawing.Point(318, 230)
$btnGitHub.Size = New-Object System.Drawing.Size(140, 30)
$btnGitHub.FlatStyle = 'Flat'
$btnGitHub.BackColor = $BgRaised
$btnGitHub.ForeColor = $TextPrimary
$btnGitHub.FlatAppearance.BorderColor = $BorderColor
$form.Controls.Add($btnGitHub)

$btnPair = New-Object System.Windows.Forms.Button
$btnPair.Text = 'Pair New Device'
$btnPair.Location = New-Object System.Drawing.Point(466, 230)
$btnPair.Size = New-Object System.Drawing.Size(140, 30)
$btnPair.FlatStyle = 'Flat'
$btnPair.BackColor = $BgRaised
$btnPair.ForeColor = $TextPrimary
$btnPair.FlatAppearance.BorderColor = $BorderColor
$form.Controls.Add($btnPair)

# Quick connect by IP:Port row
$lblQuick = New-Object System.Windows.Forms.Label
$lblQuick.Text = 'Port changed? Quick-connect IP:Port:'
$lblQuick.Location = New-Object System.Drawing.Point(18, 276)
$lblQuick.AutoSize = $true
$lblQuick.ForeColor = $TextMuted
$form.Controls.Add($lblQuick)

$txtEndpoint = New-Object System.Windows.Forms.TextBox
$txtEndpoint.Location = New-Object System.Drawing.Point(255, 273)
$txtEndpoint.Size = New-Object System.Drawing.Size(220, 25)
$txtEndpoint.BackColor = $BgSurface
$txtEndpoint.ForeColor = $TextPrimary
$txtEndpoint.BorderStyle = 'FixedSingle'
$form.Controls.Add($txtEndpoint)

$btnQuickAdd = New-Object System.Windows.Forms.Button
$btnQuickAdd.Text = 'Connect & Save'
$btnQuickAdd.Location = New-Object System.Drawing.Point(484, 271)
$btnQuickAdd.Size = New-Object System.Drawing.Size(122, 28)
$btnQuickAdd.FlatStyle = 'Flat'
$btnQuickAdd.BackColor = $BgRaised
$btnQuickAdd.ForeColor = $TextPrimary
$btnQuickAdd.FlatAppearance.BorderColor = $BorderColor
$form.Controls.Add($btnQuickAdd)

# Log box
$logBox = New-Object System.Windows.Forms.TextBox
$logBox.Location = New-Object System.Drawing.Point(18, 312)
$logBox.Size = New-Object System.Drawing.Size(588, 152)
$logBox.Multiline = $true
$logBox.ReadOnly = $true
$logBox.ScrollBars = 'Vertical'
$logBox.BackColor = $BgSurface
$logBox.ForeColor = $TextPrimary
$logBox.BorderStyle = 'FixedSingle'
$logBox.Font = New-Object System.Drawing.Font('Consolas', 8.5)
$logBox.Anchor = 'Top,Bottom,Left,Right'
$form.Controls.Add($logBox)

# Wire events
$btnConnect.Add_Click({
    Set-Busy $true
    try { Connect-AllDevices } finally { Set-Busy $false }
})

$btnPush.Add_Click({
    Push-ToAllOnline
})

$btnQuickAdd.Add_Click({
    $ep = $txtEndpoint.Text.Trim()
    if ([string]::IsNullOrWhiteSpace($ep)) { return }
    Set-Busy $true
    try {
        Append-Log "Connecting to $ep ..."
        $res = Invoke-AdbQuiet @('connect', $ep)
        Append-Log $res.Text
        if ($res.Text -match 'connected to') {
            $m = (Invoke-AdbQuiet @('-s', $ep, 'shell', 'getprop', 'ro.product.model')).Text
            $v = (Invoke-AdbQuiet @('-s', $ep, 'shell', 'getprop', 'ro.build.version.release')).Text
            Save-DeviceEntry $ep $m $v
            Append-Log "Saved $m (Android $v) -> $ep"
            $txtEndpoint.Clear()
        }
        Refresh-DeviceList
    } finally {
        Set-Busy $false
    }
})

$btnGitHub.Add_Click({
    $pubScript = Join-Path $Script:PipelineDir 'Publish_GitHub_Release.ps1'
    Start-Process powershell -ArgumentList "-NoExit -NoProfile -ExecutionPolicy Bypass -File `"$pubScript`""
    Append-Log 'Opened GitHub Release OTA publisher window.'
})

$btnPair.Add_Click({
    $pairScript = Join-Path $Script:PipelineDir 'Pair_Wireless_Device.ps1'
    Start-Process powershell -ArgumentList "-NoExit -NoProfile -ExecutionPolicy Bypass -File `"$pairScript`""
    Append-Log 'Opened Wireless Debugging pairing window.'
})

$form.Add_Shown({
    Refresh-DeviceList
    Append-Log 'Ready. Click "Connect Both Devices" or "Connect & Push App to Both".'
})

[void]$form.ShowDialog()
