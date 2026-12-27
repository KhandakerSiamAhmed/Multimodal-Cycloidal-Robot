# PROGRESS_STATE.md

> **Read this file at the start of every session. Update it at the end.**

---

## Status

```yaml
PROJECT: Multimodal Cycloidal-Actuated Manipulator
LAST_UPDATED: 2026-12-28
CURRENT_PHASE: Semester 1 — Base/Shoulder CAD & Digital Twin v2 Complete; J3/J4 CAD Pending
```

## What's Done

- Hardware specs & BOM defined
- Joint 1 firmware prototype (`Firmware/Joint1_ESP32C6_AS5600/`: ESP32-C6 + AS5600 + TMC2209, USB Serial + Wi-Fi HTTP)
- **Base (J1, 11:1 cycloidal) & Shoulder (J2, 22:1 GT2 20T→40T × 11:1 cycloidal) CAD completed** in SolidWorks 2025 (33 part instances, 2020 extrusion output)
- **Digital Twin v2** (`Digital-Twin/`): Vite + React + TypeScript + Three.js 4-DOF viewer, interactive assembly editor, black-box transmission & pivot FK simulator, multi-revision STEP → GLB pipeline (indexed runtime GLB + manifest + catalog)
- **ESP32-C6 live hardware integration** using the existing USB Web Serial (`115200`) and Wi-Fi HTTP (`/status`, `/angle`, `/api/zero`) protocol with AS5600 diagnostics and Continuous/PID command UI
- Documentation added under `Documentation/Digital-Twin/` including `J3_J4_Integration_Guide.md`

## What's Next

- Visually verify J1 & J2 rotation directions/axes with physical hardware connected
- Design J3 & J4 in SolidWorks and export `rev_B` (see `Documentation/Digital-Twin/J3_J4_Integration_Guide.md`)
- Develop ESP32-C6 firmware nodes for additional joints + ESP32-S3 master (ESP-NOW + IK)
- Semester 2: teleoperation, OpenCV vision, Cloud NLP voice

## Open Decisions

| Decision | Status | Impact |
|----------|--------|--------|
| Base joint gear ratio | **RESOLVED — 11:1** | Configured in Digital Twin (`TX_BASE`) |
| Shoulder joint gear ratio | **RESOLVED — 22:1** (2:1 GT2 × 11:1 cycloidal) | Configured in Digital Twin (`TX_SHOULDER`) |
| J3 & J4 ratios / axes / limits | PENDING — awaiting CAD | Unconfigured slots ready in Digital Twin |
