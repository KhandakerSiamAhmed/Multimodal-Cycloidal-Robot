# PROGRESS_STATE.md

> **Read this file at the start of every session. Update it at the end.**

---

## Status

```yaml
PROJECT: Multimodal Cycloidal-Actuated Manipulator
LAST_UPDATED: 2027-01-01
CURRENT_PHASE: Phase 6 Complete — 4-DOF rev_C Digital Twin & Native Android Controller
```

## What's Done

- Hardware specs & BOM defined
- Joint 1 firmware prototype (`Firmware/Joint1_ESP32C6_AS5600/`: ESP32-C6 + AS5600 + TMC2209, USB Serial + Wi-Fi HTTP)
- **Full 4-DOF + Gripper Holder CAD (`rev_C`)** completed in SolidWorks 2025 (64 nodes, 56 part instances, 53 unique parts, 61 STEP files)
- **Digital Twin (`Digital-Twin/`, active `rev_C`):**
  - Indexed runtime `rev_C/model.glb` (`17.20 MB`) + `manifest.json` + `catalog.json` (superseded `rev_A`/`rev_B` GLBs excluded from Git; manifests retained for tests)
  - Sibling-safe post-FK solver with dynamic joint frame derivation
  - Closed-form **Analytical 4-DOF IK** (`R⊥R∥R∥R`, `'auto'`/`'fixed'` pitch, 4 branches), **3-DOF IK**, **2-DOF IK**, and **Numerical DLS** fallback
  - **J4 Ground-Angle Lock** enforced across FK, simulation, hardware, `Home All`, and IK
  - **Singularity Guard** with subdivided path checks, smooth joint-space arc fallback, and warning banners
  - PBR material classifier + studio `RoomEnvironment` IBL + precision graphite UI redesign
  - ESP32-C6 live hardware link (USB Web Serial + Wi-Fi HTTP)
  - Zero-dep LAN WebSocket/HTTP + Bluetooth COM SPP remote bridge (`robot-remote-v1`)
  - **Tests:** 17/17 Vitest files, 116/116 tests passing; clean `tsc --noEmit && vite build`
- **Native Android Controller (`Android-App/`):**
  - Kotlin + Jetpack Compose (Material 3) app (`com.digitaltwin.armremote`, `minSdk 26`, `targetSdk 36`)
  - FK tab (J1–J4 + J4 Ground-Angle Lock), IK tab (XY jog pad, Z track, steppers, pitch/branch), persistent `HOME`/`STOP`
  - Transports: Wi-Fi WebSocket (`/ws/remote`), Wi-Fi HTTP (ESP32-C6), BLE NUS, Bluetooth Classic SPP
  - **Tests:** `RobotProtocolTest` (3/3), `ArmRemoteViewModelTest` (2/2), debug APK builds cleanly (APK excluded from Git)

## What's Next

- Sideload `Android-App/` onto an Android phone and test live Wi-Fi WebSocket / Bluetooth SPP control against the Digital Twin
- Confirm physical **J3 (Elbow)** & **J4 (Wrist)** gear ratios, direction signs, and mechanical angle limits (currently `provisional` CAD-derived values)
- Visually verify J1–J4 pivot arrows and directions in the browser, then mark joints/transmissions `verified`
- Develop ESP32-C6 firmware nodes for J2–J4 + ESP32-S3 master (ESP-NOW + IK)
- Semester 2: teleoperation, OpenCV vision, Cloud NLP voice

## Open Decisions

| Decision | Status | Impact |
|----------|--------|--------|
| Base joint (J1) gear ratio | **RESOLVED — 11:1** | Verified in Digital Twin (`TX_BASE`) |
| Shoulder joint (J2) gear ratio | **RESOLVED — 22:1** (2:1 GT2 × 11:1 cycloidal) | Verified in Digital Twin (`TX_SHOULDER`) |
| Elbow joint (J3) ratio / dir / limits | **PROVISIONAL — 22:1** (CAD-derived 2:1 GT2 × 11:1 cycloidal) | Awaiting user confirmation |
| Wrist joint (J4) ratio / dir / limits | **PROVISIONAL — 1:1** (CAD-derived MG996R direct drive) | Awaiting user confirmation |
