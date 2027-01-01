<p align="center">
  <img src="Logo.jpg" alt="Multimodal Cycloidal-Actuated Manipulator" width="200"/>
</p>

<h1 align="center">Multimodal Cycloidal-Actuated Manipulator</h1>

<p align="center">
  <strong>4-DOF Collaborative Robotic Arm — Decentralized Wireless Control — Cycloidal Gearboxes — Live 3D Digital Twin & Android Controller</strong>
</p>

---

## What Is This?

A prototype **4-DOF collaborative robotic arm (cobot)** (`R⊥R∥R∥R`, Yaw-Pitch-Pitch-Pitch) combining 3D-printed cycloidal gearboxes, low-cost off-the-shelf electronics, a **decentralized wireless control architecture** (ESP32-S3 master + per-joint ESP32-C6 nodes over ESP-NOW), a browser-based **3D Digital Twin** built on the real SolidWorks 2025 `rev_C` CAD assembly, and a native **Android FK/IK controller app**.

- **J1–J4 + Gripper Holder (`rev_C` CAD):** Base (J1), Shoulder (J2), Elbow (J3), Wrist + MG996R Gripper Holder (J4) completed in SolidWorks 2025 and animated in `Digital-Twin/`.
- **4-DOF Digital Twin & Remote Control:** Includes analytical 4-DOF/3-DOF/2-DOF IK, Numerical DLS fallback, J4 Ground-Angle Lock, Singularity Guard with smooth trajectory planning, PBR materials, ESP32-C6 Serial/Wi-Fi telemetry, and a LAN WebSocket/HTTP + Bluetooth SPP remote bridge (`robot-remote-v1`).
- **Native Android Controller (`Android-App/`):** Kotlin + Jetpack Compose (Material 3) app for remote FK/IK control over Wi-Fi WebSocket, Wi-Fi HTTP (ESP32-C6), BLE NUS, and Bluetooth Classic SPP.

---

## System Architecture

```
[ Input Modalities ]              [ Master Node ]                       [ Joint Nodes ]
--------------------              ---------------                       ---------------
(1) Teleoperation                 +-----------------------+   ESP-NOW    +-------------------------------+
    Replica Arm + AS5600 -------> | ESP32-S3 Master Node  |  (Star Topo) | Node 1: Base Joint (11:1)     |
                                  | - Inverse Kinematics  | -----------> | - ESP32-C6 | AS5600 | TMC2209 |
(2) Computer Vision               | - S-Curve Trajectory  |   (< 1 ms)   +-------------------------------+
    Camera -> OpenCV   ---------> | - State Machine       |   ESP-NOW    +-------------------------------+
                                  +-----------+-----------+ -----------> | Node 2: Shoulder Joint (22:1) |
(3) Voice Commands                            |               (< 1 ms)   | - ESP32-C6 | AS5600 | TB6600  |
    Cloud NLP          --------->             |               ESP-NOW    +-------------------------------+
                                              +------------------------> | Nodes 3–4 (J3/J4, CAD done)   |
                                              |                          +-------------------------------+
                                 USB Serial / Wi-Fi HTTP
                                              v
                       [ 4-DOF Digital Twin (React + TS + Three.js) ]
                       - rev_C CAD (56 instances), PBR studio materials
                       - Analytical 4-DOF/3-DOF/2-DOF IK + Singularity Guard
                       - J4 Ground-Angle Lock & ESP32-C6 live telemetry
                                              ^
                         LAN WebSocket (/ws/remote) / HTTP / BT SPP
                                              |
                       [ Android Controller (Kotlin + Compose, FK/IK) ]
```

---

## Hardware & Drivetrain (Updated from `rev_C` CAD)

| Joint | Actuator | Driver | Reduction | Status |
|-------|----------|--------|-----------|--------|
| **J1 Base (Yaw)** | NEMA 17 | TMC2209 | **11:1** cycloidal | CAD done · ratio verified · firmware proto done |
| **J2 Shoulder (Pitch)** | NEMA 23 | TB6600 | **22:1** (GT2 20T→40T 2:1 × 11:1 cycloidal) | CAD done · ratio verified |
| **J3 Elbow (Pitch)** | NEMA 17 (CAD) | TBD | **22:1** (GT2 20T→40T 2:1 × 11:1 cycloidal, CAD-derived) | CAD done (`rev_C`) · ratio provisional |
| **J4 Wrist (Pitch)** | MG996R Servo | Direct drive | **1:1** (round servo horn, CAD-derived) | CAD done (`rev_C`) · ratio provisional |
| **End Effector** | MG996R Servo | — | `GripperHolder L/R` + `Gripper mg996R` (CAD) | Holder CAD done (`rev_C`) |

> Electronics: ESP32-S3 master (target), ESP32-C6 Super Mini joint nodes, AS5600 12-bit I2C magnetic encoders, 24 V DC bus + buck converters, 2020 aluminum extrusion links.

---

## Repository Structure

```text
Multimodal-Cycloidal-Robot/
├── README.md
├── LICENSE
├── Logo.jpg
├── Documentation/
│   ├── Project_Overview.md
│   ├── BOM.csv
│   ├── PROGRESS_STATE.md
│   ├── Hardware/                      ← AS5600, ESP32-C6, TMC2209 notes
│   └── Digital-Twin/                  ← Architecture, CAD Inventory, rev_C hashes, Android UI guidelines
├── Firmware/
│   └── Joint1_ESP32C6_AS5600/         ← Working ESP32-C6 + AS5600 + TMC2209 firmware
├── Digital-Twin/                      ← Vite + React + TS + Three.js 4-DOF Digital Twin (rev_C)
│   ├── public/models/                 ← Active rev_C model.glb + manifests + catalog.json
│   ├── scripts/                       ← STEP→GLB converter & LAN WS/HTTP remote bridge plugin
│   ├── src/                           ← Core FK/IK/SingularityGuard, PBR scene, UI, ESP32 & remote bridges
│   └── fetch_joint_angle.py           ← Python HTTP polling client
├── Android-App/                       ← Native Kotlin + Jetpack Compose (M3) FK/IK remote controller
└── CAD/                               ← Legacy reference CAD (full SW/STEP archives kept local)
```

---

## Quick Start

### Digital Twin (Browser Viewer, Simulator, IK & Remote Bridge)

See [`Digital-Twin/README.md`](Digital-Twin/README.md).

```bash
cd Digital-Twin
npm install
npm run dev
```

Open `http://localhost:5173`. Use **Motion Control** for FK/IK simulation (`J1` 11:1, `J2` 22:1, `J3` 22:1 provisional, `J4` 1:1 provisional), **Hardware** for ESP32-C6 USB Serial/Wi-Fi HTTP telemetry, and **Remote** to connect the Android controller over `/ws/remote` or Bluetooth COM SPP.

### Android Controller (`Android-App/`)

See [`Android-App/README.md`](Android-App/README.md). Requires JDK 17 and Android SDK (`compileSdk 36`).

```bash
cd Android-App
./gradlew testDebugUnitTest assembleDebug   # Windows: gradlew.bat testDebugUnitTest assembleDebug
```

### Joint 1 Firmware

See [`Firmware/Joint1_ESP32C6_AS5600/README.md`](Firmware/Joint1_ESP32C6_AS5600/README.md).

---

## License

[MIT License](LICENSE)
