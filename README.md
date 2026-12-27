<p align="center">
  <img src="Logo.jpg" alt="Multimodal Cycloidal-Actuated Manipulator" width="200"/>
</p>

<h1 align="center">Multimodal Cycloidal-Actuated Manipulator</h1>

<p align="center">
  <strong>4-DOF Collaborative Robotic Arm — Decentralized Wireless Control — Cycloidal Gearboxes — Live 3D Digital Twin</strong>
</p>

---

## What Is This?

A prototype **collaborative robotic arm (cobot)** evolving toward **4-DOF**, combining 3D-printed cycloidal gearboxes, low-cost off-the-shelf electronics, a **decentralized wireless control architecture** (ESP32-S3 master + per-joint ESP32-C6 nodes over ESP-NOW), and a browser-based **3D Digital Twin** built on the real SolidWorks 2025 CAD assemblies.

- **Base (J1) & Shoulder (J2):** CAD completed in SolidWorks 2025 and animated in the upgraded Digital Twin (`Digital-Twin/`).
- **Joints 3 & 4:** Slots and multi-revision STEP → GLB pipeline are ready; integration steps are documented in [`Documentation/Digital-Twin/J3_J4_Integration_Guide.md`](Documentation/Digital-Twin/J3_J4_Integration_Guide.md).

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
                                              +------------------------> | Nodes 3–4 (Upcoming)          |
                                                                         +-------------------------------+
                                              |
                                 USB Serial / Wi-Fi HTTP
                                              v
                       [ 4-DOF Digital Twin (React + TS + Three.js) ]
                       - Live AS5600 telemetry & magnet/AGC health
                       - Real SolidWorks CAD viewer + assembly editor
                       - Offline simulator (Base 11:1, Shoulder 22:1)
```

---

## Hardware & Drivetrain (Updated from CAD)

| Joint | Actuator | Driver | Reduction | Status |
|-------|----------|--------|-----------|--------|
| **J1 Base (Yaw)** | NEMA 17 | TMC2209 | **11:1** cycloidal | CAD done · firmware prototype done |
| **J2 Shoulder (Pitch)** | NEMA 23 | TB6600 | **22:1** (GT2 20T→40T 2:1 × 11:1 cycloidal) | CAD done |
| **J3–J4** | TBD | TBD | TBD (unconfigured) | Planned |
| **End Effector** | MG996R Servo | — | Fin-Ray compliant gripper | Planned |

> Electronics: ESP32-S3 master, ESP32-C6 Super Mini joint nodes, AS5600 12-bit I2C magnetic encoders, 24 V DC bus + buck converters, 2020 aluminum extrusion links.

---

## Repository Structure

```
Multimodal-Cycloidal-Robot/
├── README.md
├── LICENSE
├── Logo.jpg
├── Documentation/
│   ├── Project_Overview.md
│   ├── BOM.csv
│   ├── PROGRESS_STATE.md
│   ├── Hardware/                      ← AS5600, ESP32-C6, TMC2209 notes
│   └── Digital-Twin/                  ← Architecture, Coordinate System, CAD Import & J3/J4 guides
├── Firmware/
│   └── Joint1_ESP32C6_AS5600/         ← Working ESP32-C6 + AS5600 + TMC2209 firmware
├── Digital-Twin/                      ← Upgraded Vite + React + TS + Three.js 4-DOF Digital Twin
│   ├── public/models/                 ← Optimized indexed runtime GLB + manifest + catalog
│   ├── scripts/convert-step.mjs       ← Local multi-revision STEP AP214 → GLB converter
│   ├── src/                           ← Core FK/transmission/config, scene, UI, ESP32-C6 bridge
│   └── fetch_joint_angle.py           ← Python HTTP polling client
└── CAD/                               ← Legacy reference CAD (full SW/STEP archives kept local)
```

---

## Quick Start

### Digital Twin (Browser Viewer, Simulator & Live ESP32-C6 Telemetry)

See [`Digital-Twin/README.md`](Digital-Twin/README.md).

```bash
cd Digital-Twin
npm install
npm run dev
```

Open `http://localhost:5173`, use **Motion Control** for offline simulation (**J1 11:1**, **J2 22:1**), or click **Hardware** to connect your ESP32-C6 via **USB Serial (115200 baud)** or **Wi-Fi HTTP (`joint1.local`)**.

### Joint 1 Firmware

See [`Firmware/Joint1_ESP32C6_AS5600/README.md`](Firmware/Joint1_ESP32C6_AS5600/README.md).

---

## License

[MIT License](LICENSE)
