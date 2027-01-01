@echo off
setlocal
set "PIPELINE_DIR=%~dp0"
set "MODE=%~1"
if "%MODE%"=="" set "MODE=adb"

if /I "%MODE%"=="pair" (
    powershell -NoProfile -ExecutionPolicy Bypass -File "%PIPELINE_DIR%Pair_Wireless_Device.ps1"
    exit /b %ERRORLEVEL%
)

if /I "%MODE%"=="adb" (
    powershell -NoProfile -ExecutionPolicy Bypass -File "%PIPELINE_DIR%Push_Wireless_Adb.ps1"
    exit /b %ERRORLEVEL%
)

if /I "%MODE%"=="github" (
    powershell -NoProfile -ExecutionPolicy Bypass -File "%PIPELINE_DIR%Publish_GitHub_Release.ps1"
    exit /b %ERRORLEVEL%
)

if /I "%MODE%"=="all" (
    powershell -NoProfile -ExecutionPolicy Bypass -File "%PIPELINE_DIR%Publish_GitHub_Release.ps1"
    if errorlevel 1 exit /b %ERRORLEVEL%
    powershell -NoProfile -ExecutionPolicy Bypass -File "%PIPELINE_DIR%Push_Wireless_Adb.ps1" -SkipBuild
    exit /b %ERRORLEVEL%
)

echo Usage: %~nx0 [pair^|adb^|github^|all]
echo   pair   - Pair an Android 11+ phone/tablet via Wireless Debugging (one-time)
echo   adb    - Build and wirelessly push APK to all online ADB devices (default)
echo   github - Bump version, test, build, and publish a GitHub Release OTA update
echo   all    - Publish to GitHub Releases AND wirelessly push to online ADB devices
exit /b 1
