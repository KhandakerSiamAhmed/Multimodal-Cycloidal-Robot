# 4-DOF Prototype Collaborative Robotic Manipulator (Cobot)

## Project Overview

This project presents a **4-DOF prototype collaborative robotic manipulator (cobot)** developed as a modular platform for automated light-assembly and laboratory tasks. Built around a decentralized wireless control architecture, low-cost off-the-shelf hardware, 3D-printed cycloidal gearboxes, and a browser-based **Digital Twin v2**, the system is designed for multi-modal interaction and real-time disturbance compensation.

> **Current Status:** Base (**J1**, 11:1 cycloidal) and Shoulder (**J2**, 22:1 compound GT2 + cycloidal, 2020 extrusion output) CAD and the 4-DOF **Digital Twin v2** (`Digital-Twin/`) are complete. **J3** and **J4** CAD, ratios, and limits are upcoming (TBD).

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
(4) Digital Twin v2                           +------------------------> | Node 2: Shoulder Joint (J2)   |
    Browser (Three.js) <== USB Serial (115200) / Wi-Fi HTTP =========== | - ESP32-C6 | AS5600 | 22:1    |
    Telemetry & Control                       |   (current J1 proto)     | - NEMA 23 + TB6600 Driver     |
                                              |                          +-------------------------------+
                                              |
                                              |               ESP-NOW    +-------------------------------+
                                              +------------------------> | Node 3 (J3) & Node 4 (J4)     |
                                                                         | - Upcoming / TBD CAD & Ratios |
                                                                         +-------------------------------+
```

---

## Subsystem Specifications

### 1. Mechanical Arm & Drivetrain

The mechanical structure combines **2020 aluminum extrusion profiles** with 3D-printed brackets and custom 3D-printed cycloidal speed reducers for low backlash and high shock resistance:

| Joint Node | Physical Joint | CAD Status | Actuator | Motor Driver | Drivetrain Reduction |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Node 1** | **Base (J1)** | Done (SolidWorks 2025) | NEMA 17 Stepper | TMC2209 (Silent / Micro-stepping) | Cycloidal (**11:1**) |
| **Node 2** | **Shoulder (J2)** | Done (SolidWorks 2025, 2020 extrusion output) | NEMA 23 Stepper | TB6600 (High-current) | GT2 20T→40T (2:1) → Cycloidal (11:1) = **22:1** |
| **Node 3** | **Joint 3 (J3)** | Upcoming (TBD) | TBD | TBD | TBD |
| **Node 4** | **Joint 4 (J4)** | Upcoming (TBD) | TBD | TBD | TBD |

* **End Effector (planned):** Compliant **Fin-Ray mechanical gripper** for adaptive grasping of diverse workpiece geometries.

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

* **Stack:** Vite 6 + React 18 + TypeScript 5 + plain Three.js (`0.170.0`) + Zustand 5 + Vitest.
* **Features:**
  * Z-up 3D viewer loaded from lean indexed runtime assets (`Digital-Twin/public/models/current_assembly/rev_A/model.glb`, `9.50 MB`, + `manifest.json` + `catalog.json`).
  * Interactive assembly editor (move/rotate gizmo, reparenting, clone, extra GLB import, versioned JSON configs with SHA256 compatibility diffs).
  * 4-DOF joint slots (J1 11:1 & J2 22:1 pre-configured as `provisional`, J3 & J4 ready as `unconfigured`), black-box transmission model, pivot-based FK, and gearbox-output `0°–360°` simulation controls.
  * **Live Hardware Telemetry & Control (`HardwarePanel`):** Connects directly to the existing ESP32-C6 firmware over **USB Web Serial (`115200` baud)** or **Wi-Fi HTTP** (`/status` with `/angle` fallback, `/api/zero`), displaying AS5600 diagnostics (angle, cumulative, RPM, raw `/4096`, AGC, magnet status, RSSI, Hz) and mapping encoder feedback to either motor shaft (`÷ R`) or gearbox output (`1:1`).
* **CAD Expansion Workflow:** See `Documentation/Digital-Twin/J3_J4_Integration_Guide.md` for exporting and integrating J3/J4 (`rev_B`).

---

### 4. Multi-Modal Input Modalities (Planned / Semester 2)

* **Teleoperation (Leader-Follower):** Passive unactuated master replica arm fitted with AS5600 magnetic absolute encoders for kinesthetic teaching and direct joint mirroring.
* **Vision / Object Detection:** Overhead camera feeding an **OpenCV pipeline** for coordinate tracking, target identification, and automated spatial localization.
* **Voice Commands:** Hands-free tertiary input processed via a **Cloud NLP** pipeline for state transitions, predefined routine triggers, and emergency stop overrides.

---

## Expected Outcomes & Evolution Path

**Baseline Verification**
* Backlash-free multi-axis synchronized tracking across variable payload profiles.
* Deterministic, low-latency wireless data interchange across all distributed actuator nodes.
* Robust disturbance rejection and vibration suppression via localized ADRC loops.
* Real-time browser Digital Twin synchronized with physical ESP32-C6 + AS5600 telemetry.

**Future Enhancements**
* Complete J3 & J4 mechanical CAD, firmware nodes, and full 4-DOF kinematics.
* Migration to field-oriented control (FOC) brushless DC (BLDC) actuators for dynamic backdrivability.
* Direct torque sensing for ISO-compliant collaborative power and force limiting (PFL).
* Real-time spatial edge-AI vision overlays for automated obstacle detection and dynamic path replanning.