<#
.SYNOPSIS
    Bumps version, builds signed release APK, computes SHA-256 manifest, and publishes a GitHub Release.
.DESCRIPTION
    Uses the verified GitHub plugin `gh.cmd` CLI and persistent keystore configured in keystore.properties.
    Does NOT create or require a local `.git` repository.
#>
param(
    [ValidateSet('none', 'patch', 'minor', 'major')]
    [string]$Bump = 'patch',
    [string]$VersionName = '',
    [switch]$SkipBump,
    [string]$Notes = '',
    [string]$Repo = 'KhandakerSiamAhmed/Digital-Twin-Arm-Remote',
    [switch]$DryRun
)

$ErrorActionPreference = 'Stop'
$ProjectDir = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$JavaHome = 'C:\Users\siama\AppData\Local\Programs\TemurinJDK17\jdk-17.0.21.1+2'
$GhCmd = 'C:\Users\siama\.gemini\config\plugins\github\skills\github\scripts\gh.cmd'
$VersionPropsPath = Join-Path $ProjectDir 'version.properties'
$OtaDir = Join-Path $ProjectDir 'app\build\outputs\ota'
$ReleaseApkPath = Join-Path $ProjectDir 'app\build\outputs\apk\release\app-release.apk'

$env:JAVA_HOME = $JavaHome
$env:PATH = "$JavaHome\bin;$env:PATH"

if (-not (Test-Path $VersionPropsPath)) {
    throw "version.properties not found at $VersionPropsPath"
}

# Read version.properties
$curCode = 1
$curName = '1.0.0'
foreach ($line in Get-Content $VersionPropsPath) {
    if ($line -match '^\s*VERSION_CODE\s*=\s*(\d+)') {
        $curCode = [int]$Matches[1]
    } elseif ($line -match '^\s*VERSION_NAME\s*=\s*(\S+)') {
        $curName = $Matches[1]
    }
}

$newCode = $curCode
$newName = $curName

if (-not $SkipBump -and $Bump -ne 'none') {
    $newCode = $curCode + 1
    if (-not [string]::IsNullOrWhiteSpace($VersionName)) {
        $newName = $VersionName.Trim().TrimStart('v', 'V')
    } else {
        $parts = $curName.Split('.')
        $major = 0; $minor = 0; $patch = 0
        if ($parts.Length -ge 1) { [int]::TryParse($parts[0], [ref]$major) | Out-Null }
        if ($parts.Length -ge 2) { [int]::TryParse($parts[1], [ref]$minor) | Out-Null }
        if ($parts.Length -ge 3) { [int]::TryParse($parts[2], [ref]$patch) | Out-Null }
        switch ($Bump) {
            'major' { $major++; $minor = 0; $patch = 0 }
            'minor' { $minor++; $patch = 0 }
            'patch' { $patch++ }
        }
        $newName = "$major.$minor.$patch"
    }
} elseif (-not [string]::IsNullOrWhiteSpace($VersionName)) {
    $newName = $VersionName.Trim().TrimStart('v', 'V')
}

$tagName = "v$newName"
$stagedApkName = "arm-remote-$tagName.apk"

Write-Host "Release target: $Repo -> $tagName (versionCode $newCode, from $curName/$curCode)" -ForegroundColor Cyan

if (-not $DryRun -and ($newCode -ne $curCode -or $newName -ne $curName)) {
    $utf8NoBom = New-Object System.Text.UTF8Encoding($false)
    $propsText = "VERSION_CODE=$newCode`nVERSION_NAME=$newName`n"
    [System.IO.File]::WriteAllText($VersionPropsPath, $propsText, $utf8NoBom)
    Write-Host "Updated version.properties -> $newName (build $newCode)" -ForegroundColor Gray
}

Push-Location $ProjectDir
try {
    Write-Host 'Running unit tests and assembling signed release APK...' -ForegroundColor Cyan
    & (Join-Path $ProjectDir 'gradlew.bat') testDebugUnitTest assembleRelease --no-daemon
    if ($LASTEXITCODE -ne 0) {
        throw "Gradle test/build failed with exit code $LASTEXITCODE"
    }
} finally {
    Pop-Location
}

if (-not (Test-Path $ReleaseApkPath)) {
    throw "Release APK not found at $ReleaseApkPath"
}

if (-not (Test-Path $OtaDir)) {
    New-Item -ItemType Directory -Path $OtaDir -Force | Out-Null
}
$stagedApkPath = Join-Path $OtaDir $stagedApkName
$manifestPath = Join-Path $OtaDir 'update-manifest.json'

Copy-Item -Path $ReleaseApkPath -Destination $stagedApkPath -Force
$sha256 = (Get-FileHash -Path $stagedApkPath -Algorithm SHA256).Hash.ToLowerInvariant()
$sizeBytes = (Get-Item $stagedApkPath).Length

if ([string]::IsNullOrWhiteSpace($Notes)) {
    $Notes = "Arm Remote $tagName (build $newCode)"
}

$manifestObj = [PSCustomObject]@{
    versionCode = $newCode
    versionName = $newName
    apkFileName = $stagedApkName
    sha256      = $sha256
    sizeBytes   = $sizeBytes
    minSdk      = 26
    notes       = $Notes
    publishedAt = (Get-Date).ToUniversalTime().ToString('o')
}
$utf8NoBom = New-Object System.Text.UTF8Encoding($false)
[System.IO.File]::WriteAllText($manifestPath, (ConvertTo-Json -InputObject $manifestObj -Depth 4), $utf8NoBom)

Write-Host "Staged APK      : $stagedApkPath ($sizeBytes bytes)" -ForegroundColor Gray
Write-Host "SHA-256         : $sha256" -ForegroundColor Gray
Write-Host "Update manifest : $manifestPath" -ForegroundColor Gray

if ($DryRun) {
    Write-Host 'DRY RUN complete — skipping GitHub release upload.' -ForegroundColor Yellow
    exit 0
}

if (-not (Test-Path $GhCmd)) {
    throw "Verified GitHub CLI launcher not found at $GhCmd"
}

Write-Host "Publishing GitHub Release $tagName to $Repo ..." -ForegroundColor Cyan
& $GhCmd release create $tagName $stagedApkPath $manifestPath -R $Repo --target main --title "Arm Remote $tagName" --notes $Notes
if ($LASTEXITCODE -ne 0) {
    throw "gh release create failed with exit code $LASTEXITCODE"
}

Write-Host ''
Write-Host "Published: https://github.com/$Repo/releases/tag/$tagName" -ForegroundColor Green
Write-Host "Direct APK: https://github.com/$Repo/releases/download/$tagName/$stagedApkName" -ForegroundColor Green
