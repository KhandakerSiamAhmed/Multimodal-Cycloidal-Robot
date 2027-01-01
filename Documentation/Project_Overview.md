# 4-DOF Prototype Collaborative Robotic Manipulator (Cobot)

## Project Overview

This project presents a **4-DOF prototype collaborative robotic manipulator (cobot)** (`R⊥R∥R∥R`, Yaw-Pitch-Pitch-Pitch) developed as a modular platform for automated light-assembly and laboratory tasks. Built around a decentralized wireless control architecture, low-cost off-the-shelf hardware, 3D-printed cycloidal gearboxes, a browser-based **Digital Twin** (`rev_C`), and a native **Android FK/IK controller**, the system is designed for multi-modal interaction and real-time disturbance compensation.

> **Current Status:** Full 4-DOF + gripper holder CAD (**`rev_C`**), the **Digital Twin** (`Digital-Twin/`), the LAN WebSocket/HTTP + Bluetooth SPP remote bridge (`robot-remote-v1`), and the native **Android controller** (`Android-App/`) are implemented and tested. J3 and J4 ratios/direction signs/limits remain **provisional** pending physical confirmation.

---

## Problem Statement & Motivation

* **Prohibitive Cost & Proprietary Barriers:** Closed commercial systems require high capital investment and proprietary supply chains, limiting accessibility for prototyping and research.
* **Centralized Compute Bottlenecks:** Single-processor architectures manage all kinematic and low-level loop computations simultaneously, introducing processing bottlenecks and single points of failure.
* **Joint Backlash:** Conventional low-cost gear trains introduce backlash and mechanical play, causing positional uncertainty at the end effector.
* **Harness Clutter & Latency:** Multi-joint wiring harnesses add mechanical fatigue, while standard networked wireless solutions introduce latency spikes.

---

## Complete System Architecture

```
[ Input Modalities ]              [ Master Coordination ]                [ Distributed Actuation Nodes ]
--------------------              -----------------------                -------------------------------
(1) Teleoperation
    Master Replica Arm  -------->
    + AS5600 Encoders
                                  +-----------------------+   ESP-NOW    +-------------------------------+
(2) Vision / Object Det.          | ESP32-S3 Master Node  |  (Star Topo) | Node 1: Base Joint (J1)       |
    Camera -> OpenCV   ---------> | - IK Solver           | -----------> | - ESP32-C6 | AS5600 | 11:1    |
                                  | - S-Curve Trajectory  |   (target    | - NEMA 17 + TMC2209 Driver    |
(3) Voice Commands                | - State Machine       |    < 1 ms)   +-------------------------------+
    Cloud NLP          ---------> +-----------+-----------+
                                              |               ESP-NOW    +-------------------------------+
(4) Digital Twin (rev_C)                      +------------------------> | Node 2: Shoulder Joint (J2)   |
    Browser (Three.js) <== USB Serial (115200) / Wi-Fi HTTP =========== | - ESP32-C6 | AS5600 | 22:1    |
    IK / Singularity Guard                    |   (current J1 proto)     | - NEMA 23 + TB6600 Driver     |
          ^                                   |                          +-------------------------------+
          | WS / HTTP / BT SPP                |
(5) Android Controller                        |               ESP-NOW    +-------------------------------+
    Kotlin + Compose (FK/IK)                  +------------------------> | Node 3 (J3) & Node 4 (J4)     |
                                                                         | - CAD done (rev_C)            |
                                                                         | - J3 22:1 / J4 1:1 provisional|
                                                                         +-------------------------------+
```

---

## Subsystem Specifications

### 1. Mechanical Arm & Drivetrain

The mechanical structure combines **2020 aluminum extrusion profiles** with 3D-printed brackets and custom 3D-printed cycloidal speed reducers for low backlash and high shock resistance:

| Joint Node | Physical Joint | CAD Status | Actuator | Motor Driver | Drivetrain Reduction |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Node 1** | **Base (J1, Yaw)** | Done (`rev_C`) | NEMA 17 Stepper | TMC2209 (Silent / Micro-stepping) | Cycloidal (**11:1**, verified) |
| **Node 2** | **Shoulder (J2, Pitch)** | Done (`rev_C`) | NEMA 23 Stepper | TB6600 (High-current) | GT2 20T→40T (2:1) → Cycloidal (11:1) = **22:1** (verified) |
| **Node 3** | **Elbow (J3, Pitch)** | Done (`rev_C`) | NEMA 17 Stepper (CAD) | TBD | GT2 20T→40T (2:1) → Cycloidal (11:1) = **22:1** (provisional) |
| **Node 4** | **Wrist (J4, Pitch)** | Done (`rev_C`) | MG996R Servo | Direct drive | **1:1** round servo horn (provisional) |

* **End Effector:** `GripperHolder L/R` + `Gripper mg996R` servo mount integrated in `rev_C` (compliant **Fin-Ray mechanical gripper** fingers planned).

---

### 2. Distributed Control & Electronics Architecture

* **Current Prototype (`Firmware/Joint1_ESP32C6_AS5600/`):** ESP32-C6 Super Mini reading an AS5600 12-bit magnetic encoder over I2C and driving a TMC2209 stepper driver, streaming JSON telemetry and accepting Continuous RPM / PID / zero commands over **USB Serial (`115200` baud)** and **Wi-Fi HTTP** (`/status`, `/angle`, `/api/zero`).
* **Target Master Node (ESP32-S3):** Central supervisor executing inverse kinematics (IK), S-curve trajectory profiling, and unified state machine management.
* **Target Actuator Nodes (ESP32-C6 Super Mini):**
  * **Feedback:** AS5600 12-bit magnetic absolute encoders over I2C.
  * **Control Law:** Onboard **Active Disturbance Rejection Control (ADRC)** loop running locally on each ESP32-C6 to estimate and cancel nonlinear friction, load disturbances, and dynamic model uncertainties.
* **Target Wireless Interconnect:** Point-to-point **ESP-NOW star topology** for router-free wireless communication (**< 1 ms** target latency) between the master and joint nodes.

---

### 3. Digital Twin Subsystem (`Digital-Twin/`)

* **Stack:** Vite 6 + React 18 + TypeScript 5 + plain Three.js (`0.170.0`) + Zustand 5 + Vitest (`116/116` tests passing).
* **Features:**
  * Z-up 3D viewer loaded from `Digital-Twin/public/models/current_assembly/rev_C/model.glb` (`17.20 MB`, 56 part instances, 53 unique parts, 64 nodes) with pure PBR material styling and procedural studio `RoomEnvironment` IBL.
  * Interactive precision graphite engineering UI, assembly editor, and versioned JSON configs with SHA256 compatibility diffs.
  * Sibling-safe post-FK solver across J1–J4 with black-box transmission models and dynamic CAD frame derivation.
  * Closed-form **Analytical 4-DOF IK** (`R⊥R∥R∥R`, `'auto'`/`'fixed'` pitch, 4 branches), **3-DOF IK**, **2-DOF IK**, and **Numerical DLS** fallback.
  * **J4 Ground-Angle Lock** (`0°`, `±90°`, custom) and **Singularity Guard** with subdivided Cartesian checks, smooth joint-space arc fallback, and hard blocking with warnings.
  * **Live Hardware Telemetry (`HardwarePanel`):** USB Web Serial (`115200` baud) or Wi-Fi HTTP (`/status` with `/angle` fallback, `/api/zero`) with AS5600 diagnostics and Soft Zero.
  * **Remote Controller Bridge (`robot-remote-v1`):** Zero-dependency Vite WebSocket relay (`/ws/remote`), HTTP endpoints (`/api/remote/info`, `/state`, `/command`), and optional Web Serial Bluetooth SPP bridge.

---

### 4. Native Android Controller (`Android-App/`)

* **Stack:** Kotlin + Jetpack Compose (Material 3), `com.digitaltwin.armremote` (`minSdk 26`, `targetSdk 36`, JDK 17).
* **Features:**
  * **FK tab:** J1–J4 sliders/readouts and **J4 Ground-Angle Lock** control.
  * **IK tab:** Planar XY jog pad, Z elevation track, `1 / 5 / 10 / 25 mm` steppers, pitch mode/angle, and branch selector.
  * **Persistent Top Control Bar:** Live link state, `HOME`, and `STOP`.
  * **Transports:** Wi-Fi WebSocket (`/ws/remote` to Digital Twin), Wi-Fi HTTP (ESP32-C6), BLE Nordic UART Service (NUS), and Bluetooth Classic SPP (RFCOMM).
  * Follows [`Documentation/Digital-Twin/Android_UI_Guidelines.md`](Digital-Twin/Android_UI_Guidelines.md).

---

### 5. Multi-Modal Input Modalities (Planned / Semester 2)

* **Teleoperation (Leader-Follower):** Passive unactuated master replica arm fitted with AS5600 magnetic absolute encoders for kinesthetic teaching and direct joint mirroring.
* **Vision / Object Detection:** Overhead camera feeding an **OpenCV pipeline** for coordinate tracking, target identification, and automated spatial localization.
* **Voice Commands:** Hands-free tertiary input processed via a **Cloud NLP** pipeline for state transitions, predefined routine triggers, and emergency stop overrides.

---

## Expected Outcomes & Evolution Path

**Baseline Verification**
* Backlash-free multi-axis synchronized tracking across variable payload profiles.
* Deterministic, low-latency wireless data interchange across all distributed actuator nodes.
* Robust disturbance rejection and vibration suppression via localized ADRC loops.
* Real-time browser Digital Twin synchronized with physical ESP32-C6 + AS5600 telemetry and remote Android control.

**Future Enhancements**
* Confirm physical J3/J4 parameters, build remaining ESP32-C6 joint firmware nodes, and deploy the ESP32-S3 master.
* Migration to field-oriented control (FOC) brushless DC (BLDC) actuators for dynamic backdrivability.
* Direct torque sensing for ISO-compliant collaborative power and force limiting (PFL).
* Real-time spatial edge-AI vision overlays for automated obstacle detection and dynamic path replanning.
