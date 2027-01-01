# Android Controller (`Android-App/`)

Native **Kotlin + Jetpack Compose (Material 3)** remote FK/IK controller for the 4-DOF Robotic Arm Digital Twin and ESP32-C6 hardware (`com.digitaltwin.armremote`, `minSdk 26`, `targetSdk 36`, JDK 17).

UI design follows [`../Documentation/Digital-Twin/Android_UI_Guidelines.md`](../Documentation/Digital-Twin/Android_UI_Guidelines.md) (neutral graphite surfaces, crisp typography, tabular readouts).

## Features

- **FK Control Tab:** J1–J4 sliders and numeric readouts plus **J4 Ground-Angle Lock** toggle and angle control.
- **IK Control Tab:** Planar XY jog pad, Z elevation track, `1 / 5 / 10 / 25 mm` steppers, target pitch mode/angle, and analytical branch selector.
- **Persistent Top Control Bar:** Live connection status, `HOME`, and `STOP` controls accessible from every tab.
- **Connection Sheet (`robot-remote-v1`):**
  - **Wi-Fi WebSocket** — connects directly to the Digital Twin Vite relay (`/ws/remote`).
  - **Wi-Fi HTTP** — polls/commands ESP32-C6 hardware nodes directly.
  - **BLE Nordic UART Service (NUS)** — wireless low-energy link for compatible boards.
  - **Bluetooth Classic SPP (RFCOMM)** — pairs with PC Incoming COM ports or HC-05/ESP32 SPP bridges.

## Build & Unit Tests

Requires **JDK 17** and **Android SDK** (`compileSdk 36`, `build-tools 36.0.0`). Set `sdk.dir` in `local.properties` (gitignored).

```bash
cd Android-App
./gradlew testDebugUnitTest assembleDebug   # Windows: gradlew.bat testDebugUnitTest assembleDebug
```

Unit tests cover protocol serialization (`RobotProtocolTest`, 3 tests) and ViewModel state/commands (`ArmRemoteViewModelTest`, 2 tests). Output APK is generated locally at `app/build/outputs/apk/debug/app-debug.apk` (excluded from Git).
