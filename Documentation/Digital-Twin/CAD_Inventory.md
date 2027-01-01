# CAD Inventory: rev A

> Source: `CAD/Step Files/*.STEP` parsed on 2026-12-28 (AP214, `SwSTEP 2.0`, **SolidWorks 2025**, exported 2026-12-27, units **mm**).
> Originals: `CAD/SW file/` (Pack and Go, 5 `.SLDASM` + 30 `.SLDPRT`). Baseline hashes: [CAD_hashes_rev_A.sha256](./CAD_hashes_rev_A.sha256).

## Status of the STEP export (verified)
| Check | Result |
|---|---|
| Individual components preserved | ✅ 30 part STEP files, each with B-rep geometry |
| Names preserved | ✅ `PRODUCT` names = SolidWorks file names (prefix `DigitalTwin`) |
| Hierarchy recoverable | ✅ 5 assembly STEP files (no geometry) reference children by external file reference + `NEXT_ASSEMBLY_USAGE_OCCURRENCE` |
| Placements preserved | ✅ each usage has an `ITEM_DEFINED_TRANSFORMATION` (AXIS2_PLACEMENT_3D pair) |
| Repeated instances | ✅ distinguishable by NAUO id; 3 bearing files are shared by both gearboxes |
| Colours | Mostly 1 colour per part; bearings/motor carry more |
| Reference files complete | ✅ every external reference resolves to a file in the folder |
| Converter caveat | `occt-import-js` does **not** resolve external STEP references → converter must walk the assembly files itself and place each part (planned) |
| Named reference CS | ❌ Not exported by SW STEP AP214 (all `AXIS2_PLACEMENT_3D` are `'NONE'`); origins of `CS of Base Input` / `Shoulder Input` / `Shoulder output` must be derived from part geometry or entered from SW |

## Assembly tree (33 part instances, 30 unique part files)
```text
DigitalTwinCurrent Assembly            ← PRIMARY (total current arm)
├── DigitalTwinBase Assembly           (A: Base)
│   ├── Base mount 1, Base mount 2, bottomPlate, topPlate, midBody
│   ├── Coupler, shaft, NSK_6907 (bearing), encoderEncclosure, jstConnector
│   └── DigitalTwinFull                (B: Base cycloidal gearbox)
│       └── Base, Cover, Cycloidal Disk, Eccentric Shaft, Output Carrier,
│           6703, 68052RS, 68072RS (bearings)
└── DigitalTwinShoulder Assembly       (E: Output Assembly, placed rotated ≈13.55° about Y relative to Base Assembly)
    ├── Shoulder Gear Mount            (C: Shoulder gearbox mount, a single part)
    ├── motorAssembly                  (single part file, 5 colours)
    ├── GT2 20T, GT2 40T Shoulder      (belt pulleys, 40/20 = 2:1 by tooth count)
    ├── 2020, 2020 mount new (output), encoderEncclosureShoulder
    └── DigitalTwinShoulder Gear       (D: Shoulder cycloidal gearbox)
        └── BaseShoulder, CoverShoulder, Cycloidal DiskShoulder, Eccentric ShaftShoulder,
            Output CarrierShoulder, 6703, 68052RS, 68072RS (shared bearing files)
```

## Mapping to the five design groups in the original brief
| Group | CAD | Status |
|---|---|---|
| A Base Assembly | `DigitalTwinBase Assembly` | verified |
| B Base Cycloidal Gearbox | `DigitalTwinFull` (sub-assembly of Base) | verified |
| C Shoulder Gearbox Mount | `DigitalTwinShoulder Gear Mount` (part) | verified |
| D Shoulder Gearbox | `DigitalTwinShoulder Gear` | verified |
| E Output Assembly | `DigitalTwinShoulder Assembly` (output = `DigitalTwin2020 mount new` + `DigitalTwin2020` extrusion) | verified (user, 2026-12-28) |

## Discrepancies with the original brief
1. ~~Motor/belt location~~ **Resolved (user, 2026-12-28):** The only motor and GT2 pulleys in the CAD sit in the **Shoulder Assembly**; the base motor is not modeled in CAD.
2. ~~22:1 base ratio~~ **Resolved (user, 2026-12-28):** **11:1 is for Base**, and **22:1 is for Shoulder** (matching 2:1 GT2 20T→40T belt × 11:1 cycloidal stage).
3. Top-level placements sit ~(650, 900, 1390) mm from the Current Assembly origin → the SolidWorks origin is not a useful world origin; a world frame must be chosen (open).

## Not available / unknown (rev A)
Joint origins (named SW CS not in STEP), direction signs, limits, Base J1 rotating output confirmation, motor model, mounting interfaces between Base and Shoulder (only relative placement is known).

---

# CAD Inventory: rev B (4-DOF, Active Default)

> Source: `CAD/Step Files/*.STEP` parsed and converted on 2026-12-30 (AP214, SolidWorks 2025, units **mm**).
> Baseline hashes: [CAD_hashes_rev_B.sha256](./CAD_hashes_rev_B.sha256) (57 STEP files). `rev_A` preserved untouched.

## Summary & diff vs rev A
| Check | Result |
|---|---|
| Total STEP files | **57** (22 added, 0 removed, 0 unreferenced) |
| Assembly counts | **60 nodes, 53 part instances, 50 unique parts** (up from 38 / 33 / 30 in `rev_A`) |
| GLB output | `02_APPLICATION/public/models/current_assembly/rev_B/model.glb` (**16.44 MB**, 525,434 unique tris) |
| World bounds (`Z`-up, `bottomPlate` underside at `(0,0,0)`) | X `[-64.85, 116.63]` (181.48 mm), Y `[-379.19, 68.46]` (447.65 mm), Z `[-10.00, 404.99]` (414.99 mm) |
| Modified existing sub-assembly | `DigitalTwinShoulder Assembly` shifted ~1 m in SolidWorks origin → J2 origin MUST be derived dynamically via `computeAxisFromComponent` |

## New rev B sub-assemblies & parts (direct children of `DigitalTwinCurrent Assembly`)
```text
DigitalTwinCurrent Assembly            ← PRIMARY (rev_B, 60 nodes, 53 instances)
├── DigitalTwinBase Assembly           (Link 0 + J1 gearbox — same 11 children as rev_A)
├── DigitalTwinShoulder Assembly       (Link 1 + J2 gearbox + Link 2 2020 upper arm — same 8 children as rev_A)
├── [Link 2 — J3 drive, moves with J1 + J2]
│   ├── DigitalTwinJ3 Motor            (motor mount bracket)
│   ├── DigitalTwin J3 Motor Assembly  (6-mesh motor body)
│   ├── DigitalTwinJ3 GT2 20T          (identical STEP entity count to shoulder 20T: 3,488 lines)
│   ├── DigitalTwin J3 GT2 40T         (identical STEP entity count to shoulder 40T: 6,422 lines)
│   └── DigitalTwinJ3 Gear             (8-part J3 cycloidal gearbox sub-assembly)
│       ├── DigitalTwinJ3 Base, Cover, Eccentric Shaft, Cycloidal Disk (16,553 lines — identical to base/shoulder 11:1)
│       ├── DigitalTwinJ3 6703, 68052RS, j3 68072RS (bearings)
│       └── DigitalTwinJ3 Output Carrier (rotating output, identical geometry to shoulder carrier)
├── [Link 3 — J3 output & J4 wrist housing, moves with J1 + J2 + J3]
│   ├── DigitalTwinJ3 2020 mount       (forearm mount on J3 output carrier)
│   ├── DigitalTwinJ3 2020             (forearm 2020 extrusion)
│   ├── DigitalTwin Wrist Mount        (sub-assembly)
│   │   ├── servo holder
│   │   └── mg996R_v2                  (MG996R wrist servo)
│   ├── DigitalTwin Wrist Servo Cover
│   ├── DigitalTwin 6000ZZ             (outer wrist bearing coaxial with MG996R shaft)
│   └── DigitalTwin 6000ZZ - Inner     (inner wrist bearing coaxial with MG996R shaft)
└── [Link 4 — J4 output, moves with J1 + J2 + J3 + J4]
    └── DigitalTwin Servo Horn         (round servo horn coaxial with mg996R_v2 +Z to 0.00 mm)
```

## Derived joint axes & link lengths (`rev_B`, Yaw-Pitch-Pitch-Pitch `R⊥R∥R∥R`)
| Joint | World Origin (mm) | World Axis | Ratio | Status |
|---|---|---|---|---|
| J1 Base (Yaw) | `(-0.15, -1.90, 93.95)` | `[0, 0, 1]` | 11:1 (`TX_BASE`) | ratio verified; axis provisional |
| J2 Shoulder (Pitch) | `(0.92, -1.82, 190.75)` | `[0.997225, 0.074452, 0]` | 22:1 (`TX_SHOULDER`) | ratio verified; axis provisional |
| J3 Elbow (Pitch) | `(46.49, -214.69, 281.43)` | `[0.997225, 0.074452, 0]` (`j_3_output_carrier` `-Y`) | 22:1 (`TX_ELBOW`, 2:1 GT2 × 11:1) | CAD-derived, pending user confirmation |
| J4 Wrist (Pitch) | `(47.33, -342.81, 383.42)` | `[0.997225, 0.074452, 0]` (`servo_horn` `+Z`) | 1:1 (`TX_WRIST`, direct MG996R) | CAD-derived, pending user confirmation |

- Upper arm link length $L_1$ (J2 → J3): **≈ 233.96 mm**
- Forearm link length $L_2$ (J3 → J4): **≈ 163.52 mm**
- Pending confirmation: J3/J4 ratios, direction signs (`+1`/`-1`), and physical angle limits.

---

# CAD Inventory: rev C (4-DOF + J4 Gripper Holder, Active Default)

> Source: `CAD/Step Files/*.STEP` parsed and converted on 2027-01-01 (AP214, SolidWorks 2025, units **mm**).
> Baseline hashes: [CAD_hashes_rev_C.sha256](./CAD_hashes_rev_C.sha256) (61 STEP files). `rev_A` and `rev_B` preserved untouched.

## Summary & diff vs rev B
| Check | Result |
|---|---|
| Total STEP files | **61** (4 added, 0 removed, 0 unreferenced) |
| Assembly counts | **64 nodes, 56 part instances, 53 unique parts** (up from 60 / 53 / 50 in `rev_B`) |
| GLB output | `02_APPLICATION/public/models/current_assembly/rev_C/model.glb` (**17.20 MB**, `18,038,600` bytes, 547,272 unique tris) |
| World bounds (`Z`-up, `bottomPlate` underside at `(0,0,0)`) | X `[-64.85, 256.37]` (321.22 mm), Y `[-393.81, 67.66]` (461.47 mm), Z `[-10.00, 250.75]` (260.75 mm) |
| Updated geometry | `DigitalTwinJ3 2020` shortened (forearm $L_2 \approx 114.55\text{ mm}$); `DigitalTwin Servo Horn` updated (`1,112` tris, local `+Z` still coaxial with `mg996R_v2` and parallel to J2/J3) |

## New rev C sub-assembly & parts (direct child of `DigitalTwinCurrent Assembly`)
```text
DigitalTwinCurrent Assembly            ← PRIMARY (rev_C, 64 nodes, 56 instances)
└── [Link 4 — J4 output, moves with J1 + J2 + J3 + J4]
    ├── DigitalTwin Servo Horn         (updated, coaxial with mg996R_v2 +Z, 19.90 mm offset)
    └── DigitalTwin GripperHolder      (new sub-assembly: current_assembly/gripper_holder)
        ├── DigitalTwin GripperHolder L (white 3D-printed bracket, 2,340 tris)
        ├── DigitalTwin GripperHolder R (white 3D-printed bracket, 812 tris)
        └── Gripper mg996R              (MG996R gripper servo, 19,226 tris; local bounds match mg996R_v2)
```

## Derived joint axes & link lengths (`rev_C`, Yaw-Pitch-Pitch-Pitch `R⊥R∥R∥R`)
| Joint | World Origin (mm) | World Axis | Ratio | Status |
|---|---|---|---|---|
| J1 Base (Yaw) | `(-0.15, -1.90, 93.95)` | `[0, 0, 1]` | 11:1 (`TX_BASE`) | ratio verified; axis provisional |
| J2 Shoulder (Pitch) | `(0.76, -1.34, 190.75)` | `[0.847679, 0.530510, 0]` | 22:1 (`TX_SHOULDER`) | ratio verified; axis provisional |
| J3 Elbow (Pitch) | `(149.62, -183.41, 173.40)` | `[0.847679, 0.530510, 0]` (`j_3_output_carrier` `-Y`) | 22:1 (`TX_ELBOW`, 2:1 GT2 × 11:1) | CAD-derived, pending user confirmation |
| J4 Wrist (Pitch) | `(202.62, -284.49, 163.63)` | `[0.847679, 0.530510, 0]` (`servo_horn` `+Z`) | 1:1 (`TX_WRIST`, direct MG996R) | CAD-derived, pending user confirmation |

- Upper arm link length $L_1$ (J2 → J3): **≈ 235.82 mm**
- Forearm link length $L_2$ (J3 → J4): **≈ 114.55 mm**
- `dot(J2, J3) = 1.000000`, `dot(J2, J4) = 1.000000`, `dot(J4, mg996R_v2) = 1.000000`
- Pending confirmation: J3/J4 ratios, direction signs (`+1`/`-1`), and physical angle limits.
