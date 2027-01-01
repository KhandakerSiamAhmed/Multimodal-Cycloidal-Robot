# Digital Twin — 4-DOF Robotic Arm Viewer, Simulator, IK & Remote Bridge

Browser-based 3D Digital Twin built on the real SolidWorks 2025 **`rev_C`** assembly (**56 part instances, 53 unique parts, 64 nodes** — J1–J4 + MG996R gripper holder), using plain Three.js, React 18, TypeScript 5, Vite 6, Zustand 5, and Vitest.

## Features

- **Real CAD 3D Viewer (`rev_C`, Z-up, Three.js):**
  - Active runtime mesh: `public/models/current_assembly/rev_C/model.glb` (`17.20 MB`, 547,272 unique triangles) + `manifest.json`.
  - Pure PBR material classifier (`PartMaterials.ts`) and procedural studio `RoomEnvironment` IBL (white 3D-printed parts, black anodized 2020 extrusions, chrome bearings, machined aluminum pulleys, two-tone NEMA 17 steppers, stock MG996R servo).
  - Precision graphite engineering UI with collapsible 3-panel layout (`AssemblyExplorer`, `Inspector`, `MotionPanel`).
- **4-DOF Forward Kinematics & Black-Box Transmissions:**
  - **J1 Base (11:1)** and **J2 Shoulder (22:1)** verified ratios; **J3 Elbow (22:1)** and **J4 Wrist (1:1)** CAD-derived (`provisional` pending physical confirmation).
  - Sibling-safe post-FK solver with dynamic joint frame derivation from live STEP transforms.
- **Inverse Kinematics, J4 Ground-Angle Lock & Singularity Guard:**
  - Closed-form **Analytical 4-DOF IK** (`R⊥R∥R∥R`) via wrist-center decoupling with `'auto'` pitch (singularity-aware optimization) or `'fixed'` pitch (`0°` horizontal, `±90°`, custom) and up to 4 branches (`Front Up/Dn`, `Back Up/Dn`).
  - Analytical **3-DOF** (`rev_B`/zero-`L₃`) and **2-DOF** (`rev_A` fallback) solvers plus **Numerical DLS** fallback.
  - **J4 Ground-Angle Lock** (`J4OrientationLock.ts`) enforced across FK, simulation, hardware, `Home All`, and IK.
  - **Singularity Guard** (`SingularityGuard.ts`) checks base-axis clearance, elbow extension/fold, Jacobian `σ_min`, and subdivided Cartesian paths with automatic smooth joint-space arc fallback or hard blocking with warning banners.
- **ESP32-C6 Live Hardware Link (`Hardware`):**
  - USB Web Serial (`115200` baud JSON lines) and Wi-Fi HTTP (`GET /status` with `/angle` fallback, `POST /api/zero`) matching `Firmware/Joint1_ESP32C6_AS5600/`.
  - AS5600 diagnostics (angle, cumulative, RPM, raw `/4096`, AGC, magnet status, RSSI, Hz) and Soft Zero.
- **Remote Controller Bridge (`Remote`, `robot-remote-v1`):**
  - Zero-dependency Vite WebSocket relay (`/ws/remote`) + HTTP endpoints (`/api/remote/info`, `/api/remote/state`, `/api/remote/command`) + optional Web Serial Bluetooth Incoming COM SPP bridge for the companion [`../Android-App/`](../Android-App/).

## Committed Model Assets

To keep the repository lean while preserving full test coverage:
- **Committed GLB:** Active `public/models/current_assembly/rev_C/model.glb` (`17.20 MB`).
- **Excluded local-only binaries:** Raw SolidWorks/STEP archives (`CAD/`) and superseded `rev_A/model.glb` (`9.50 MB`) & `rev_B/model.glb` (`16.44 MB`).
- **Retained manifests:** Lightweight `rev_A/manifest.json` (`22.9 KB`) and `rev_B/manifest.json` (`35.4 KB`) are kept so all **116/116 Vitest unit tests** (including revision migration, FK, IK, and material classification tests) pass on a fresh clone.

## Quick Start

Requires **Node.js LTS**.

```bash
cd Digital-Twin
npm install
npm run dev      # http://localhost:5173
```

Other commands:

```bash
npm run build    # Type-check (tsc --noEmit) & production bundle
npm test         # Run Vitest unit tests (17 files, 116 tests)
```

### Converting New CAD Revisions

Run `scripts/convert-step.mjs` locally against exported STEP AP214 files (kept outside Git):

```bash
node scripts/convert-step.mjs --input "../CAD/Step Files" --root "DigitalTwinCurrent Assembly.STEP" --asset-id current_assembly --rev rev_D
```

See [`../Documentation/Digital-Twin/J3_J4_Integration_Guide.md`](../Documentation/Digital-Twin/J3_J4_Integration_Guide.md).

## Python Telemetry Client

`fetch_joint_angle.py` is retained for quick terminal polling against the ESP32-C6 HTTP `/angle` endpoint:

```bash
python fetch_joint_angle.py joint1.local
```
