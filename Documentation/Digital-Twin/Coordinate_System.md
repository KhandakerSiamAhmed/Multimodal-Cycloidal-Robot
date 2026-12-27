# Coordinate System

> Last updated: 2026-12-28. All verified items come from the user or parsed STEP AP214 files.

## 1. World frame (application)
| Property | Value | Status |
|---|---|---|
| Origin | Centre of the underside of `DigitalTwinbottomPlate` | verified (user, 2026-12-28) |
| Up axis | **+Z** (right-handed: +X right/front-axis, +Y depth, +Z up) | verified (user, 2026-12-28) |
| Internal length unit | **metres (m)** | final (`AGENT.md`) |
| UI length / angle units | mm (display/input where helpful), **degrees** (angles) | final (`AGENT.md`) |
| Internal angle unit | **radians (rad)** | final (`AGENT.md`) |
| Three.js camera up | `camera.up.set(0, 0, 1)` set before `OrbitControls` | implemented (Phase 1) |
| Ground grid | XY plane (`Z = 0`), 1.0 m × 1.0 m, 20 divisions (50 mm cells) | implemented (Phase 1) |

## 2. SolidWorks CAD frame → World frame
- SolidWorks exports (`CAD/Step Files/*.STEP`, AP214, SolidWorks 2025) are **Y-up** in **millimetres (mm)**.
- Top-level assembly placements in `DigitalTwinCurrent Assembly.STEP` sit roughly `(650, 900, 1390)` mm from the SolidWorks assembly origin, so an offset transform is also required to place the centre of the underside of `DigitalTwinbottomPlate` at World `(0, 0, 0)` during Phase 2 import.

Rotation mapping SW Y-up → World Z-up (`+90°` about +X, then scale `× 0.001`):

```text
World X =  0.001 * SW X
World Y = -0.001 * SW Z
World Z =  0.001 * SW Y
```

Verification check:
- SW `+Y` (up, Base Input axis) → World `+Z` (up).
- Right-handedness preserved: `X × (-Z) = +Y` matches `(1,0,0) × (0,1,0) = (0,0,1)`.

## 3. Verified joint input/output axes
| Joint / Stage | Component | Verified axis (SolidWorks frame) | Mapped World axis (before assembly placement rotation) | Reference CS origin in STEP? |
|---|---|---|---|---|
| Base (J1) input | `DigitalTwinshaft` | **Y axis** in `CS of Base Input` | **+Z / -Z** | Not exported in STEP AP214 |
| Base (J1) output | Pending confirmation | Pending | Pending | — |
| Shoulder (J2) input | `DigitalTwinGT2 20T` | **X axis** in `CS of Shoulder Input` | Rotate with Shoulder Assembly placement (`≈13.55°` about SW Y) | Not exported in STEP AP214 |
| Shoulder (J2) output | `DigitalTwin2020 mount new` (+ `DigitalTwin2020`) | **X axis** in `CS of Shoulder output` | Rotate with Shoulder Assembly placement (`≈13.55°` about SW Y) | Not exported in STEP AP214 |

> [!NOTE]
> SolidWorks STEP AP214 does **not** export named reference coordinate systems (`AXIS2_PLACEMENT_3D` names are all `'NONE'`). The exact origin points for `CS of Base Input`, `CS of Shoulder Input`, and `CS of Shoulder output` must be derived from part geometry (or entered from SolidWorks) and verified visually during Phase 4.
