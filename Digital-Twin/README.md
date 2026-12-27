# Digital Twin — 4-DOF Robotic Arm Viewer, Simulator & ESP32-C6 Telemetry

Browser-based 3D Digital Twin built on the real SolidWorks 2025 assemblies (**Base 11:1**, **Shoulder 22:1**, J3/J4 slots ready), upgraded from the original single-motor `digital_twin.html` while preserving full compatibility with the existing **ESP32-C6 + AS5600** communication & telemetry protocol.

## Features

- **Real CAD 3D Viewer (Z-up, Three.js):** All 33 part instances from `DigitalTwinCurrent Assembly` (indexed runtime GLB + manifest, no raw `.SLDPRT`/`.STEP` files required in the browser or repo).
- **Interactive Assembly Editor:** Collapsible tree explorer, click/tree selection, visibility/lock, rename, Local/Global `TransformControls` gizmo & numeric mm/deg inputs, world-preserving reparenting, duplicate/delete, extra `.glb` import, Layer 3 fixed/revolute relationships, and schema-versioned JSON configs with compatibility checks.
- **4-DOF Kinematics & Black-Box Transmission Simulator:**
  - **J1 Base (11:1)** and **J2 Shoulder (22:1)** pre-configured with exact CAD centrelines, continuous `0°–360°` gearbox-output sliders, live motor/output readouts, velocity/direction/Start-Stop controls, and live 3D joint axis arrows.
  - **J3 & J4** remain clearly marked `Unconfigured` until their CAD is added.
- **Live ESP32-C6 Hardware Link (`Hardware` button in Toolbar):**
  - **USB Web Serial (`115200 baud`, ~33 Hz JSON lines):** Matches `Firmware/Joint1_ESP32C6_AS5600/Joint1_ESP32C6_AS5600.ino` (`j` JSON stream toggle, `z` hardware zero, `t` open-loop test, Continuous RPM & PID Target/Gains JSON commands).
  - **Wi-Fi HTTP (`joint1.local` / IP):** Polls `GET /status` (with `/angle` fallback) and supports `POST /api/zero`.
  - **AS5600 Diagnostics:** Wrapped & cumulative angle, RPM / Cmd RPM, raw ticks (`/4096`), AGC bar (`0–255`), magnet health, RSSI, update rate (`Hz`), and Soft Zero (tare).
  - **Encoder Mapping:** Choose target joint (`J1–J4`) and encoder side (**Motor Shaft ÷ R** or **Gearbox Output 1:1**).
  - Runs 100% offline in simulation mode when no ESP32-C6 is connected.

## Quick Start

Requires **Node.js LTS**.

```bash
cd Digital-Twin
npm install
npm run dev      # http://localhost:5173
```

Other commands:

```bash
npm run build    # Type-check & production bundle
npm test         # Run Vitest unit tests (core math, FK, configs, ESP32 telemetry)
```

### Adding Future CAD Revisions (e.g. J3/J4 `rev_B`)

Raw SolidWorks and STEP files are kept locally outside Git. To convert a new STEP AP214 export into a revisioned runtime GLB + manifest:

```bash
node scripts/convert-step.mjs --input "../CAD/Step Files Rev B" --root "DigitalTwinCurrent Assembly.STEP" --asset-id current_assembly --rev rev_B
```

See [`../Documentation/Digital-Twin/J3_J4_Integration_Guide.md`](../Documentation/Digital-Twin/J3_J4_Integration_Guide.md).

## Python Telemetry Client

`fetch_joint_angle.py` is retained for quick terminal polling against the ESP32-C6 HTTP `/angle` endpoint:

```bash
python fetch_joint_angle.py joint1.local
```
