# Development Log

Chronological log of completed phases and key verified events. Living project state lives in `../CONTEXT.md`.

## 2026-12-28 — Phase 0: Inspection & Context Distillation
- Inspected real SolidWorks Pack and Go collection (`CAD/SW file/`: 5 `.SLDASM`, 30 `.SLDPRT`) and STEP AP214 export (`CAD/Step Files/`: 35 files, mm, SolidWorks 2025).
- Verified hierarchy, part names, and `ITEM_DEFINED_TRANSFORMATION` placements are recoverable from the 5 assembly STEP files via external references (33 part instances, 30 unique part files; 3 bearing files shared across both gearboxes).
- Noted `occt-import-js` does not follow external STEP references, so Phase 2 converter will walk the assembly STEP files directly.
- Noted SolidWorks STEP AP214 does not export named reference coordinate systems (`CS of Base Input`, `CS of Shoulder Input`, `CS of Shoulder output`).
- Recorded SHA256 baseline for all 35 STEP files in `04_DOCUMENTATION/CAD_hashes_rev_A.sha256` (SW files were open/locked in SolidWorks; recorded size + timestamp baseline).
- Replaced the large AI-generated prompt with compact `AGENT.md`, `CONTEXT.md`, `IMPLEMENTATION_PLAN.md`, and `04_DOCUMENTATION/CAD_Inventory.md`; archived original prompt to `04_DOCUMENTATION/archive/Master_Prompt_v2.md`.
- User confirmed:
  - `DigitalTwinCurrent Assembly.SLDASM` = total arm (primary source); `DigitalTwinFull.SLDASM` = full gearbox only.
  - Base (J1) transmission ratio = **11:1**; Shoulder (J2) transmission ratio = **22:1** (2:1 GT2 20T→40T × 11:1 cycloidal).
  - `DigitalTwinShoulder Assembly` = Output Assembly; output = `DigitalTwin2020 mount new` + `DigitalTwin2020` extrusion.
  - World origin = centre of underside of `DigitalTwinbottomPlate`, **Z-up**.
  - Axes (SW frame): Base input (`DigitalTwinshaft`) = Y; Shoulder input (`DigitalTwinGT2 20T`) = X; Shoulder output (`DigitalTwin2020 mount new`) = X.

## 2026-12-28 — Phase 1: Project Initialization
- Installed Node.js LTS via `winget` (`OpenJS.NodeJS.LTS`).
- Created project directory layout (`02_APPLICATION/`, `03_CONFIGURATIONS/`, `05_BACKUPS/`) leaving `CAD/` untouched and without Git.
- Scaffolded Vite + React 18 + TypeScript 5 + Three.js + Zustand + Vitest app in `02_APPLICATION/`.
- Implemented Phase 1 shell:
  - Core types (`src/core/types/index.ts`) implementing the 4-layer data model.
  - Type-only `HardwareInterface` stub (`src/hardware/HardwareInterface.ts`).
  - Zustand store (`src/state/useAppStore.ts`) with verified `TX_BASE` (11:1) and `TX_SHOULDER` (22:1) ratios and J1–J4 marked `unconfigured`.
  - Plain Three.js `SceneManager` (`src/scene/SceneManager.ts`) configured Z-up with Perspective/Orthographic camera switching, OrbitControls, 50 mm XY grid, world axes, view presets, and ResizeObserver cleanup.
  - UI shell (`Toolbar`, `AssemblyExplorer`, `Viewport3D`, `PropertiesPanel`, `MotionPanel`) with no fabricated geometry and disabled controls for unconfigured joints.
  - Unit tests (`src/state/useAppStore.test.ts`).
- Wrote `README.md`, `04_DOCUMENTATION/Architecture.md`, `04_DOCUMENTATION/Coordinate_System.md`, `04_DOCUMENTATION/CAD_Import_Guide.md`, and this log.

## 2026-12-28 — Phase 2: CAD Import & 3D Viewer
- Added `occt-import-js` and `@gltf-transform/core` as devDependencies (`convert-cad` script).
- Implemented `02_APPLICATION/scripts/convert-step.mjs`: parses all 5 assembly STEP AP214 files, resolves whitespace-normalized external refs (e.g. double-space filenames on disk), extracts `ITEM_DEFINED_TRANSFORMATION` matrices, tessellates 30 unique parts once (shared meshes for `6703`, `68052RS`, `68072RS`), converts mm → m and SW Y-up → World Z-up, and anchors `DigitalTwinbottomPlate` underside centre to World `(0, 0, 0)`.
- Generated `public/models/current_assembly/rev_A/model.glb` (`20.67 MB`, 300,584 unique tris) and `manifest.json` (38 nodes, 33 part instances, 35 SHA256 source hashes).
- Verified World-frame alignment & scale:
  - `DigitalTwinbottomPlate`: X `[-20.86, 20.86]`, Y `[-22.91, 22.91]`, Z `[-0.00, 8.42]` mm (underside centre at `(0, 0, 0)`).
  - Total assembly: X `[-69.12, 64.90]` (134.02 mm), Y `[-180.76, 69.66]` (250.42 mm), Z `[-10.00, 250.75]` (260.75 mm).
  - Coaxial check: `shaft` centre `(-0.00, -2.05, 33.90)` mm; `output_carrier` centre `(-0.15, -1.90, 104.85)` mm.
- Implemented `src/cad/CadImportManager.ts` (manifest validation, transform decomposition, GLTFLoader, missing-asset errors) + unit tests (`src/cad/CadImportManager.test.ts`).
- Updated `useAppStore`, `SceneManager` (assembly mounting, per-instance material cloning, raycast click selection, blue emissive highlight), `Viewport3D`, `Toolbar`, `AssemblyExplorer` (collapsible real hierarchy tree), `PropertiesPanel` (read-only metadata & local mm/deg transform), and `styles/app.css`.
- Excluded `src/**/*.test.ts` from browser `tsconfig.json` so `tsc --noEmit` stays clean without adding `@types/node`.

## 2026-12-28 — Phase 3: Interactive Assembly Editor
- Added pure transform & hierarchy module `src/core/assembly/transforms.ts` (local↔world matrix math, world-preserving reparenting, cycle detection, Euler deg↔quat, quaternion-sign-safe modified check).
- Added `src/core/config/ConfigurationManager.ts` (`schemaVersion: 1` JSON serialize/parse, manifest compatibility check, partial apply, safe `localStorage` autosave and saved-config library).
- Added `parseExtraGlbFile` in `src/cad/CadImportManager.ts` and `src/scene/sceneBridge.ts`.
- Upgraded `src/scene/SceneManager.ts` with Three.js r170 `TransformControls` (via `getHelper()`), `syncFromPlacements`, `cloneSubtree`, `mountExtraComponent`, and gizmo-aware raycast selection.
- Upgraded `src/state/useAppStore.ts` with full Layer 2 placement/management actions, independent Layer 3 relationship CRUD, and configuration save/load/compatibility confirmation state.
- Built Phase 3 UI: `Toolbar` (Q/W/E modes, Local/Global X toggle, `+ GLB`, `Save`, `Configs…`), `AssemblyExplorer` (V/L toggles, inline double-click rename, modified/dup/ext badges), `PropertiesPanel` (numeric Local/Global mm/deg inputs, reparent selector, Reset/Duplicate/Delete, Layer 3 relationship editor), `ConfigDialog` (browser library, JSON export/import, compatibility warning modal), `ConfirmDialog`, `Viewport3D` (autosave restore + 300 ms debounced autosave).
- Added unit test suites: `transforms.test.ts` (5 tests), `ConfigurationManager.test.ts` (4 tests), expanded `useAppStore.test.ts` (9 tests). All 21/21 tests passing; build and HTTP probe green; 35/35 STEP hashes unchanged.

## 2026-12-28 — Phase 4: Transmission & Joint Simulation
- Added `src/core/transmission/TransmissionModel.ts` (`ITransmissionModel`, `BlackBoxTransmissionModel`, `invertOutputAngle`, `wrapAngleDeg`).
- Added `src/core/kinematics/KinematicsEngine.ts` (pure pivot-based FK supporting multi-part driven outputs, live post-FK `jointWorldAxes`, `computeAxisFromComponent`, `createRevADefaultJoints` for J1 11:1 & J2 22:1).
- Added `src/core/simulation/MotorSimulator.ts` (continuous integration, optional min/max limit clamp + auto-stop + warning).
- Upgraded `SceneManager.ts` (non-destructive FK overrides in `syncFromPlacements`, live `setJointAxes` 3D arrow overlay) and `useAppStore.ts` (simulation controls, joint editor state, `stepSimulation`).
- Built `src/ui/MotionPanel.tsx` (4-DOF cards, J1/J2 live motor/output readouts, J3/J4 clearly labelled `Unconfigured`, Joint Axes / Stop All / Home All controls) and `src/ui/JointEditorDialog.tsx` (parent/child/additional-driven checklist, pick-from-component axis tool, custom transmissions, direction/offset/limits).
- Wired FK + conditional RAF motor loop in `Viewport3D.tsx`, added Layer 4 summary in `PropertiesPanel.tsx`, mounted `JointEditorDialog` in `App.tsx`.
- Added unit tests: `TransmissionModel.test.ts` (5), `KinematicsEngine.test.ts` (4, against real `rev_A` manifest), `MotorSimulator.test.ts` (3). All 33/33 tests passing; build, HTTP probe, and 35/35 STEP hashes green.

## 2026-12-28 — Phase 4 UX Fixes & Phase 5: Progressive CAD Expansion
- Fixed stale Phase 3 autosave bypassing default J1/J2 axes (`applyDefaultRevAJointsIfUnconfigured` now fills each unconfigured slot individually); added `Reset J1/J2 Axes` (`MotionPanel`) and `Use CAD Default` (`JointEditorDialog`); wrapped toolbar for narrow screens; switched position slider/input to gearbox output (`0°–360°`, `setJointOutputAngleRad`).
- Parameterized `scripts/convert-step.mjs` (`--input`, `--root`, `--asset-id`, `--rev`, `--origin-part`, `--force`, `--help`) with overwrite guard preventing accidental modification of existing revisions and automatic `public/models/catalog.json` upsert.
- Created `public/models/catalog.json` indexing `current_assembly@rev_A`.
- Upgraded `ConfigurationManager.ts` to record `sourceHashes` per asset and report `modifiedSourceFiles` alongside revision mismatches, missing nodes, and new nodes.
- Added `loadCadCatalog` (`CadImportManager.ts`), `catalog`/`activeAssetUrl`/`selectCadRevision` (`useAppStore.ts`), automatic in-session compatibility checking on revision switch (`Viewport3D.tsx`), and Active CAD Asset & Revision switcher + modified-file warnings (`ConfigDialog.tsx`).
- Added `ProgressiveExpansion.test.ts` (3 tests verifying extra-component FK safety and `rev_A → rev_B` revision/node/hash diffing without data loss). All 38/38 tests, CLI guards, build, HTTP probe, and 35/35 STEP hashes passing.

## 2026-12-28 — ESP32-C6 Hardware Telemetry Integration & GitHub PR
- Created `04_DOCUMENTATION/J3_J4_Integration_Guide.md` (linked from `README.md` and `CONTEXT.md`).
- Integrated legacy `Multimodal-Cycloidal-Robot` ESP32-C6 protocol (`Firmware/Joint1_ESP32C6_AS5600/Joint1_ESP32C6_AS5600.ino`) into `src/hardware/HardwareInterface.ts`, `src/hardware/Esp32HardwareBridge.ts`, `src/state/useAppStore.ts`, `src/ui/HardwarePanel.tsx`, `Toolbar.tsx`, and `App.tsx`:
  - USB Web Serial (`115200` baud, DTR reset wait, `'j'` JSON stream toggle, `'z'` zero, `'t'` test, Continuous RPM & PID JSON commands)
  - Wi-Fi HTTP polling (`GET /status` with `/angle` fallback, `POST /api/zero`)
  - Live AS5600 diagnostics (angle, cumulative, RPM/cmd, raw `/4096`, AGC bar, magnet status, RSSI, Hz), Soft Zero (tare), target joint + motor/output encoder mapping.
- Optimized `scripts/convert-step.mjs` to emit indexed primitives, shrinking `model.glb` from `20.67 MB` to **`9.50 MB`** with identical bounding boxes.
- Added `Esp32HardwareBridge.test.ts` (5 tests). All 43/43 tests passing; build (`1.81 s`), no-`.git`, and 35/35 STEP hashes green.
- Uploaded 50 updated files (Digital Twin v2 app, lean `model.glb` + `manifest.json` + `catalog.json`, docs; zero `.SLDPRT`/`.SLDASM`/`.STEP`/`node_modules/`/`dist/`) to `KhandakerSiamAhmed/Multimodal-Cycloidal-Robot` branch `feat/digital-twin-v2` and opened PR #1: https://github.com/KhandakerSiamAhmed/Multimodal-Cycloidal-Robot/pull/1.
- Updated `Documentation/Project_Overview.md` (4-DOF arm, J1 `11:1`, J2 `22:1`, J3/J4 TBD, Digital Twin v2 + ESP32-C6 Serial/Wi-Fi telemetry) and added `CAD/README.md` (commit `02b1bab87c8edf0ce24cef5b7c9e817d31376c97`), then squash-merged PR #1 into `main` (`3bb58ff34cc6110f9354c93074a6bba85741f9d4`) and deleted `feat/digital-twin-v2`. Verified `main` is the only branch, required files are present, obsolete `digital_twin.html`/`nema17.glb` are gone, 0 forbidden CAD/build files exist under `Digital-Twin/`, and no local `.git` exists.

## 2026-12-28 — Inverse Kinematics (n-DOF Numerical DLS Solver & 3D Target Gizmo)
- Added pure IK types (`EndEffectorConfig`, `IkStatus`, `IkSolveResult`, `MotionPanelTab`) in `src/core/types/index.ts` keeping `AppConfiguration` (`schemaVersion: 1`) unchanged.
- Exported `computePostFkWorldMatrix` and added `computeEndEffectorWorldPose` in `src/core/kinematics/KinematicsEngine.ts`.
- Implemented `src/core/kinematics/InverseKinematicsSolver.ts`: general n-DOF Levenberg–Marquardt Damped Least Squares position-only IK solver operating directly on `computeForwardKinematics` (analytical geometric Jacobian `a_i × (e − p_i)`, partial-pivoting linear solver, multi-start fallback, joint-limit clamping, shortest-branch continuous-angle unwrapping, zero hardcoded dimensions). Drives J1–J2 in `rev_A` and automatically scales to J3–J4 when configured.
- Added `src/core/kinematics/InverseKinematicsSolver.test.ts` (7 tests: finite-difference Jacobian check on `rev_A`, FK→IK round-trip respecting 11:1 & 22:1 ratios, unreachable surface projection, limit clamping, singularity stability, synthetic 4-DOF scaling with offset/direction, non-driven/missing guards).
- Wired IK state/actions into `src/state/useAppStore.ts` (auto-stops motor simulation, snaps target to current TCP on enable so the arm never jumps, keeps Layer 2 placements immutable) and added 2 IK store tests to `src/state/useAppStore.test.ts`.
- Upgraded `src/scene/SceneManager.ts` and `src/ui/Viewport3D.tsx` with 3D IK visuals (cyan TCP crosshair, magenta draggable target sphere + halo, green/amber error line) sharing `TransformControls` safely with component placement mode.
- Added `IK Mode` toggle in `src/ui/Toolbar.tsx`, `Joints (FK)` / `Inverse Kinematics (IK)` tab switcher in `src/ui/MotionPanel.tsx`, extracted 3-column `src/ui/IkControlView.tsx`, and added dark-theme styles in `src/styles/app.css`.
- Verification: `npm.cmd test` **52/52 passed** (10 files), `npm.cmd run build` **passed** (1.75 s, `index-pHWehywB.js` 891.28 kB), dev server probe HTTP 200 (`/` and `manifest.json`), `Test-Path .git` = `False`, STEP hashes **35/35 matched**.

## 2026-12-28 — Analytical 2-DOF Inverse Kinematics (J1, J2; extendable to J3/J4)
- Per user request, added closed-form analytical 2-DOF IK solver for **J1 & J2** (`rev_A`), with roadmap context recorded to **extend to J3/J4** once Phase 6 CAD exists.
- Extended `src/core/types/index.ts` with `IkSolverMode`, `IkBranchPreference`, `Analytical2DofGeometry`, `AnalyticalIkBranch`, and optional result fields on `IkSolveResult` (`AppConfiguration` `schemaVersion: 1` unchanged).
- Implemented `src/core/kinematics/AnalyticalIk2Dof.ts`: Rodrigues decomposition directly on live CAD world transforms at output `(0, 0)` (no fabricated DH/link dimensions), exact axial & radial closed-form roots for θ2 + exact `atan2` for θ1, up to 2 canonically ordered branches, exact `atan2` alternating closest-pose & limit-clamped projection, and CAD-derived reach bounds (`extract2DofGeometry`).
- Added `src/core/kinematics/AnalyticalIk2Dof.test.ts` (8 tests: geometry extraction, exact FK→IK round-trip across 4 poses with 0 iterations and sub-0.5 mm error, dual branches & preference switching, non-zero `zeroOffset` + `direction = -1`, limit clamping, closest-pose match vs numerical DLS, axial singularity stability, unconfigured J2 guard).
- Updated `src/state/useAppStore.ts` (`ikSolverMode` defaulting to `'analytical_2dof'`, `ikBranchPreference` defaulting to `'auto'`, automatic fallback to `'numerical_dls'` when active joints ≠ `[J1, J2]`), `src/state/useAppStore.test.ts` (+1 test covering analytical default, branch switching, and numerical fallback), `src/ui/IkControlView.tsx` (solver selector, live CAD reach summary, `Auto` / `B1` / `B2` branch pills), and `src/styles/app.css`.
- Verification: `npm.cmd test` **61/61 passed** (11 files), `npm.cmd run build` **passed** (1.77 s, `index-CzQh5LHP.js` 901.47 kB), dev server probe HTTP 200, `Test-Path .git` = `False`, STEP hashes **35/35 matched**.

## 2026-12-28 — FK Motor Speed in RPM & Real-Time Collision Detection
- Switched FK motor velocity control in `src/ui/MotionPanel.tsx` from `°/s` to **RPM** using new `radPerSecToRpm` / `rpmToRadPerSec` helpers in `src/core/transmission/TransmissionModel.ts` (+1 unit test in `TransmissionModel.test.ts`).
- Added pure collision types (`PartLocalBounds`, `CollisionBehavior`, `CollisionContact`, `CollisionReport`) in `src/core/types/index.ts`.
- Implemented `src/core/collision/CollisionEngine.ts`: per-part 3D Oriented Bounding Boxes (15-axis SAT with sphere broad-phase), rigid kinematic link grouping via `getDrivingJointIds`, automatic rest-pose Allowed Collision Matrix (ACM) + rest-below-ground filtering (prevents false positives on mated gearbox parts), and optional `Z = 0` ground-plane checks.
- Extended `src/cad/CadImportManager.ts` to extract `partLocalBounds` on CAD load and `localBounds` on `+ GLB` obstacle import.
- Wired live collision checking into `src/state/useAppStore.ts` across FK position moves, `stepSimulation`, IK solving, and hardware telemetry (defaults to `Stop` blocking with a penetration-reducing escape hatch; `Warn` allows motion and highlights red; live ESP32 hardware telemetry always warns without blocking). Recomputes ACM baseline on CAD load, joint config edits, and config applies.
- Added red emissive priority highlighting (`setCollidingNodes`) in `src/scene/SceneManager.ts`, viewport top-center collision banner + `Allow (Warn)` quick toggle in `src/ui/Viewport3D.tsx`, `Collision` toggle in `src/ui/Toolbar.tsx`, `Col: Stop/Warn` & `Ground` toggles in `src/ui/MotionPanel.tsx`, and styles in `src/styles/app.css`.
- Added `src/core/collision/CollisionEngine.test.ts` (6 tests against real `rev_A` `model.glb`: rest Pose zero false positives, 360° J1 invariance, J2 = 90° self-collision detection, clear poses, ground plane, imported extra obstacle) and 3 integration tests in `src/state/useAppStore.test.ts`.
- Verification: `npm.cmd test` **71/71 passed** (12 files), `npm.cmd run build` **passed** (1.81 s, `index-BKQAS0gs.js` 912.92 kB), dev server probe HTTP 200, `Test-Path .git` = `False`, STEP hashes **35/35 matched**.


## 2026-12-30 — Phase 6: New 4-DOF CAD (`rev_B`) Analysis & Digital Twin Integration
- Analyzed 57 STEP AP214 files in `CAD/Step Files/` (read-only; 22 new files vs `rev_A`, 0 removed, 0 unreferenced). Verified 2 new sub-assemblies (`DigitalTwinJ3 Gear`, `DigitalTwin Wrist Mount`) + 20 new part instances forming a **Yaw-Pitch-Pitch-Pitch (`R⊥R∥R∥R`)** 4-DOF arm.
- Recorded `04_DOCUMENTATION/CAD_hashes_rev_B.sha256` (57 files) while preserving `rev_A` hashes and assets untouched.
- Converted `current_assembly@rev_B` via `scripts/convert-step.mjs` → `model.glb` (**16.44 MB**, 525,434 unique tris) + `manifest.json` (60 nodes, 53 part instances, 50 unique parts, 57 hashes). Anchor verified at `(0.00, -0.00, 0.00)` mm; total bounds `181.48 × 447.65 × 414.99 mm`.
- Updated `public/models/catalog.json` and `FALLBACK_CATALOG` in `src/cad/CadImportManager.ts` to default to `rev_B` while retaining `rev_A`.
- Fixed sibling-safe 4-DOF FK in `src/core/kinematics/KinematicsEngine.ts` (post-FK world matrices + maximal-root filtering + pre-joint direct-parent world inverses) so direct children of `current_assembly` move rigidly with upstream joints.
- Replaced hardcoded `rev_A` joint origins with dynamic `createDefaultJointsForAssembly` (`computeAxisFromComponent`) — fixing the ~1 m SolidWorks origin shift on `shoulder_assembly` — and added `createCadDefaultTransmissions` (`TX_ELBOW` 22:1 unverified, `TX_WRIST` 1:1 unverified).
- Added closed-form `src/core/kinematics/AnalyticalIk3Dof.ts` (`R⊥R∥R`, J1–J3, up to 4 exact branches, holds J4 for non-zero TCP offsets, limit-clamped projections, verified against FK). Updated `src/core/types/index.ts` and `InverseKinematicsSolver.ts` (`getDefaultEndEffector` prefers `current_assembly/servo_horn`; elbow-flipped multi-start seeds for `n ≥ 3`).
- Updated `src/state/useAppStore.ts`, `src/ui/MotionPanel.tsx`, `src/ui/JointEditorDialog.tsx`, and `src/ui/IkControlView.tsx` for 4-DOF `rev_B`, analytical 3-DOF/2-DOF/DLS dispatch, up to 4 branch buttons, and automatic CAD transmission loading.
- Added/updated tests: `AnalyticalIk3Dof.test.ts` (6), `KinematicsEngine.test.ts` (6), `CollisionEngine.test.ts` (9), `ProgressiveExpansion.test.ts` (4), `useAppStore.test.ts` (19).
- Verification: `npm.cmd test` **85/85 passed** (13 files, 1.95 s), `npm.cmd run build` **passed** (2.23 s, `index-DMXX98VC.js` 926.96 kB), dev server probe all HTTP 200 (`rev_B/model.glb` `17,243,040` bytes `glTF` magic), `Test-Path .git` = `False`.

## 2026-12-30 — Fix: Cross-Revision Autosave Overwrite Detaching J3/Wrist in `rev_B`
- Diagnosed detached J3/Wrist parts in user screenshot: stale `rev_A` autosave (`digital_twin.autosave.v1`) copied unmodified `rev_A` transforms (including shifted root `current_assembly`, `Δ = (-757, +1332, -840) mm`) over `rev_B` during partial apply. Verified pure `rev_B/model.glb` has **0 outliers** across all 53 mesh nodes.
- Fixed `src/core/config/ConfigurationManager.ts`: bumped `AUTOSAVE_KEY` to `digital_twin.autosave.v2` (ignoring corrupted `v1` autosave while keeping `SAVED_LIST_KEY`); in `applyConfigurationToManifest`, only keep saved transforms when `isTransformModified(saved)` (never overwriting the root on revision mismatch), and refresh CAD joint origins/axes/driven chains + merge missing CAD transmissions on revision mismatch.
- Updated `src/ui/Viewport3D.tsx` to only auto-apply startup autosave when its `assetId@revision` matches the loaded manifest.
- Extended `src/core/config/ProgressiveExpansion.test.ts` with regression assertions for root alignment, zero world-pose detachment (`< 0.1 mm`), J1 downstream inclusion, J2 shifted origin, and J3/J4 auto-configuration.
- Verification: `npm.cmd test` **85/85 passed** (13 files, 1.54 s), `npm.cmd run build` **passed** (1.82 s, `index-CZGj5-GE.js` 927.62 kB).

## 2026-12-30 — Removed Collision Detection Subsystem
- Deleted `src/core/collision/` (`CollisionEngine.ts`, `CollisionEngine.test.ts`).
- Removed collision state/actions/gating, types, bounds extraction, red emissive highlighting, toolbar `Collision` toggle, motion panel `Col: Stop/Warn` & `Ground` buttons, viewport banner, CSS styles, and store integration tests across `types/index.ts`, `CadImportManager.ts`, `SceneManager.ts`, `useAppStore.ts`, `Toolbar.tsx`, `MotionPanel.tsx`, `Viewport3D.tsx`, `app.css`, and `useAppStore.test.ts`.
- Verified `ZERO_COLLISION_REFS` across `02_APPLICATION/src/`.
- Verification: `npm.cmd test` **73/73 passed** (12 files, 1.32 s), `npm.cmd run build` **passed** (1.84 s, `index-DHSBRkC5.js` 916.46 kB).

## 2026-12-30 — Analytical 3-DOF IK Smoothness & Singularity Branch Memory
- Diagnosed the posture jump between `(327.6, -234.3, 231.7) mm` (`D = 403.3 mm`, 5.8 mm outside `maxReach = 397.5 mm`, forced singular `β = 0°`) and `(318.5, -219.6, 238.8) mm` (`D = 388.3 mm`, requires `±25.1°` elbow bend). Verified **0 branch flips** and max step **5.36° / 5 mm** across 50 random interior paths (`100 ≤ D ≤ 370 mm`, `ρ ≥ 55 mm`).
- Added `branchKey` to `AnalyticalIkBranch` (`src/core/types/index.ts`).
- Upgraded `src/core/kinematics/AnalyticalIk3Dof.ts`: proximal-inertia weighted `Auto` metric (`2.0·ΔJ1, 1.5·ΔJ2, 1.0·ΔJ3`), `preferredBranchKey` memory with `0.35 rad` hysteresis across singularities (`absBeta <= 0.08 rad` leaves memory intact), `rho < 5 mm` J1 axial dead-zone guard, and stable `0.1 mm` tolerance-band tie-breaking for `Closest Pose`.
- Persisted `ikLastBranchKey` in `src/state/useAppStore.ts` across boundary excursions (reset on `homeAllJoints`, `setIkEndEffector`, `setCadLoaded`, and switching back to `Auto`).
- Added 3 tests to `AnalyticalIk3Dof.test.ts` (interior smoothness, boundary branch memory, axial dead-zone) and 1 store test to `useAppStore.test.ts`.
- Verification: `npm.cmd test` **77/77 passed** (12 files, 1.32 s), `npm.cmd run build` **passed** (1.82 s, `index-agE4ITaK.js` 917.61 kB).

## 2026-12-31 — Precision Graphite UI/UX Redesign
- Researched modern CAD/robotics/engineering tool UI/UX patterns (Onshape, Plasticity, Blender, Foxglove, Linear) and replaced the previous dark-blue pill-heavy styling with a calm, neutral monochromatic graphite precision tool interface (`#111214`, `#16171a`, `#1d1f24`, `#131417` viewport, `1px` structural borders, `4px` orthogonal radii, tabular monospace figures, single blue accent, zero glassmorphism/glows).
- Added minimal inline SVG icon set (`src/ui/Icons.tsx`) and inline SVG favicon in `index.html`.
- Matched Three.js viewport background (`#131417`) and grid colors (`0x30343d`, `0x1d2026`) in `src/scene/SceneManager.ts`.
- Made workspace panels collapsible (`[` Explorer, `]` Inspector, `M` Motion dock) in `src/App.tsx`; Inspector starts collapsed and auto-opens on part selection; added `I` (IK toggle) and `F` (Fit view) shortcuts.
- Simplified `src/ui/Toolbar.tsx` to a single non-wrapping `40px` row and moved camera presets (`Iso`/`Top`/`Front`/`Right`/`Fit`/`Persp`/`Ortho`) and display toggles (`Grid`/`Axes`/`Joints`) to unobtrusive solid-surface floating viewport corners in `src/ui/Viewport3D.tsx`.
- Upgraded `src/ui/AssemblyExplorer.tsx` with search filtering (`Filter parts…`) and hover-revealed visibility/lock icons; cleaned up `src/ui/PropertiesPanel.tsx` (`Inspector`, clean headings, symmetrical 2×2 component actions grid); refined `src/ui/MotionPanel.tsx` (custom thin square-thumb sliders, tabular figures, quiet status dots) and 3-column `src/ui/IkControlView.tsx` (no duplicate gizmo toggle).
- Unified modal styling across `ConfigDialog.tsx`, `JointEditorDialog.tsx`, and `HardwarePanel.tsx` (including styled precision slider under Continuous RPM) and rewrote `src/styles/app.css`.
- Verification: `npm.cmd test` **77/77 passed** (12 files, 1.53 s), `npm.cmd run build` **passed** (2.08 s, `index-BJ36GRX2.js` 928.30 kB, `index-xO5dRYfq.css` 30.76 kB), browser visual inspection passed at `1440×900` and `1280×720` with zero console errors.

## 2026-12-31 — Realistic PBR Material Colors & Studio IBL
- Diagnosed uniform periwinkle color (`151,163,218`) across all 53 nodes in `rev_B/model.glb` (inherited from uniform SolidWorks STEP export `COLOUR_RGB 202,209,238`).
- Added `src/scene/PartMaterials.ts` with `classifyPartMaterial` and `applyPartMaterial`:
  - 3D-printed parts (housings, mounts, cycloidal gearboxes, covers, encoder enclosures, servo holder/horn, `j_3_motor` bracket): satin/matte white (`0xe6e9ee`, `metalness: 0.02`, `roughness: 0.54`).
  - 2020 aluminum extrusions (`2020`, `j_3_2020`): anodized carbon black (`0x1b1d22`, `metalness: 0.42`, `roughness: 0.38`).
  - Bearings (`nsk_6907`, `6703`, `68052_rs`, `68072_rs`, `6000_zz`, `6000_zz_inner`): chrome bearing metal (`0xcfd6de`, `metalness: 0.88`, `roughness: 0.22`).
  - GT2 pulleys & coupler: machined aluminum (`0xc8cfd8`, `metalness: 0.82`, `roughness: 0.28`).
  - Base separate NEMA 17 parts (`top_plate`/`bottom_plate` aluminum caps, `mid_body` black stator, `shaft` steel, `jst_connector` off-white nylon).
  - Multi-zone triangle splitting for combined meshes: `motor_assembly` / `j_3_motor_assembly` (steel shaft, brushed aluminum end-bells, matte black laminated stator, white rear encoder cap on J3) and `mg_996_r_v_2` (matte black housing + brass output spline).
- Added procedural `RoomEnvironment` IBL (`PMREMGenerator`, `environmentIntensity: 0.55`) and neutral studio lighting in `src/scene/SceneManager.ts`, disposing the PMREM target cleanly on unmount.
- Fixed selection highlight visibility on white parts under ACES Filmic tone mapping by tinting material albedo toward CAD blue (`0x3b82f6`, lerp `0.72`) alongside subtle emissive (`0x1d4ed8`, `0.35`) and restoring original albedo/emissive on deselect.
- Added `src/scene/PartMaterials.test.ts` (5 tests covering all 53 `rev_B` and 33 `rev_A` leaf parts plus multi-material geometry splitting).
- Verification: `npm.cmd test` **82/82 passed** (13 files, 1.61 s), `npm.cmd run build` **passed** (2.23 s, `index-mCK1TaHW.js` 932.84 kB), browser visual inspection passed across Iso/Front/Right/Rear orbit and selection highlight checks on both white and carbon-black parts with zero console errors.

## 2027-01-01 — Fix: IK Target Pointer Always Snaps to Live Arm Tip (TCP)
- Added `computeTcpWorld` and `syncIkTargetToTcp` helpers in `src/state/useAppStore.ts`.
- Extended `setIkTargetWorld` and `solveIkToTarget` with `snapToAchieved` (default `true`): after solving (including unreachable or limit-clamped targets), `ikTargetWorld` snaps to `[...result.achievedPositionWorld]` while preserving `ikLastResult` status/messages and `ikLastBranchKey` hysteresis. Guarded against `invalid_end_effector`.
- Updated `src/ui/Viewport3D.tsx`: `onTargetDrag` passes `snapToAchieved: false` (preventing mid-drag `TransformControlsPlane` jitter) and `onTargetCommit` passes `snapToAchieved: true` so releasing the gizmo immediately snaps the pointer back to the achieved TCP.
- Synced `ikTargetWorld` to live TCP across FK/simulation/hardware/assembly/joint/config mutations (`setJointOutputAngleRad`, `setJointMotorAngleRad`, `stepSimulation`, `homeAllJoints`, `resetRevADefaultJoints`, `applyDefaultRevAJointsIfUnconfigured`, `updateJointConfig`, `upsertTransmission`, `setComponentLocalTransform`, `setComponentWorldTransform`, `resetComponentTransform`, `resetAllTransforms`, `reparentComponent`, `deleteComponent` with fallback end-effector, `requestApplyConfig`, `confirmApplyPendingConfig`), plus `setMotionTab('ik')` and `setIkLiveSolve(true)`.
- Fixed CAD revision switch (`setCadLoaded` resets `ikEndEffector`/`ikTargetWorld`/`ikLastResult`/`ikLastBranchKey`; `initDefaultIkEndEffector` always computes fresh TCP) so switching `rev_A` → `rev_B` selects `current_assembly/servo_horn` and snaps the pointer to it.
- Added 5 unit tests in `src/state/useAppStore.test.ts` (`IK pointer snapping`).
- Verification: `npm.cmd test` **87/87 passed** (13 files, 1.54 s), `npm.cmd run build` **passed** (2.14 s, `index-DGeg05_z.js` 934.97 kB, `index-xO5dRYfq.css` 30.76 kB).

## 2027-01-01 — CAD `rev_C` Integration (J4 Gripper Holder + Gripper MG996R)
- Generated `04_DOCUMENTATION/CAD_hashes_rev_C.sha256` (61 STEP files; `rev_A` and `rev_B` baselines preserved untouched).
- Converted `DigitalTwinCurrent Assembly.STEP` → `02_APPLICATION/public/models/current_assembly/rev_C/model.glb` (`17.20 MB`, `18,038,600` bytes) + `manifest.json` (`38,527` bytes): **64 nodes, 56 part instances, 53 unique parts, 547,272 unique triangles**, `61` SHA-256 source hashes.
- Verified `rev_C` world-frame alignment (`DigitalTwinbottomPlate` centred `(0.00, -0.00)` mm, Z `[0.00, 8.42]` mm), parallel pitch axes (`dot(J2,J3) = dot(J2,J4) = dot(J4,mg996R_v2) = 1.000000`, `19.90 mm` coaxial offset along J4), shortened forearm (`L2 ≈ 114.55 mm`), and identical local mesh bounds between `Gripper mg996R` and `mg996R_v2` (brass spline split cleanly on `+Z` output shaft).
- Wired `current_assembly/gripper_holder` (`REV_C_J4_OUTPUT_ROOTS`) into J1–J4 `additionalDrivenIds` in `src/core/kinematics/KinematicsEngine.ts`, keeping `rev_A`/`rev_B` unchanged and `current_assembly/servo_horn` as default TCP.
- Promoted `rev_C` to active default in `public/models/catalog.json`, `src/cad/CadImportManager.ts` (`FALLBACK_CATALOG`), and `src/state/useAppStore.ts` (`activeAssetUrl`).
- Confirmed PBR material classification (`PartMaterials.ts`) needs no changes: `gripper_holder_l` and `gripper_holder_r` → `printed_white`; `gripper_mg_996_r` → `motor_mg996r`.
- Added/updated unit tests in `KinematicsEngine.test.ts` (Link 4 rigid-body + Link 3 stationary checks), `PartMaterials.test.ts` (56 `rev_C` leaves), `useAppStore.test.ts` (`rev_C` default + driving joints), and `ProgressiveExpansion.test.ts` (`rev_A`/`rev_B`/`rev_C` catalog).
- Verification: `npm.cmd test` **91/91 passed** (13 files, 1.54 s), `npm.cmd run build` **passed** (2.09 s, `index-DHq25A8f.js` 935.14 kB, `index-xO5dRYfq.css` 30.76 kB), `Test-Path .git` = `False`, live browser check on `http://localhost:5180` **passed** (zero console errors, `rev_C · 56 parts`, clean white printed cradle + matte black/brass MG996R servo, rigid J4 rotation verified at `+45°`).

## 2027-01-01 — Analytical 4-DOF IK Solver (`R⊥R∥R∥R`, J1–J4) + Tool Pitch Controls
- Extended `src/core/types/index.ts` with `analytical_4dof`, `IkPitchMode`, `Analytical4DofGeometry`, `geometrySummary4Dof`, and `achievedToolPitchRad`.
- Added `src/core/kinematics/AnalyticalIk4Dof.ts` implementing closed-form wrist-center decoupling for J1–J4 with `'auto'` pitch (projects current outward elevation onto exact feasible `[δ_min, δ_max]` interval + limit-aware sweep fallback) and `'fixed'` pitch (`0°` horizontal, `+90°` straight UP, `-90°` straight DOWN, custom degrees). Requires `L₃ > 1 mm` wrist lever arm (falls back cleanly to `AnalyticalIk3Dof` when TCP lies on the J4 axis like `servo_horn`).
- Updated `getDefaultEndEffector` in `src/core/kinematics/InverseKinematicsSolver.ts` to prefer `current_assembly/gripper_holder/gripper_mg_996_r` (`L₁ = 233.96 mm`, `L₂ = 114.22 mm`, `L₃ = 70.56 mm`, `dLat = -7.18 mm`) on `rev_C`.
- Wired `ikPitchMode`, `ikTargetPitchDeg`, `setIkPitchMode`, `setIkTargetPitchDeg`, and 4-DOF analytical dispatch into `src/state/useAppStore.ts`.
- Added compact Tool Pitch row (`Auto`, `0°`, `-90°`, `+90°`, custom degree input) and `L₁/L₂/L₃/Pitch` telemetry to `src/ui/IkControlView.tsx`, plus `.motion-panel:has(.ik-grid)` auto-height in `src/styles/app.css` so solved status, branch buttons, and `J1–J4` rows stay unclipped.
- Added `src/core/kinematics/AnalyticalIk4Dof.test.ts` (7 tests) and updated `src/state/useAppStore.test.ts` (`rev_B` tests both `analytical_3dof` at zero offset and `analytical_4dof` with wrist offset; `rev_C` tests default gripper TCP + `-90°` fixed pitch).
- Verification: `npm.cmd test` **98/98 passed** (14 files, 1.71 s), `npm.cmd run build` **passed**, live browser check on `http://localhost:5180` **passed** (`0` console errors, `Analytical 4-DOF`, `0.000 mm` error at `-90°` straight down and `0°` horizontal extended reach `(260, -260, 200)` mm with all 4 joints active).

## 2027-01-01 — Toggleable J4 Ground-Angle Lock (FK, Simulation, Hardware & IK)
- Added `src/core/kinematics/J4OrientationLock.ts` (`extractJ4OrientationFrame`, `computeJ4GroundPitchRad`, `solveJ4ForGroundPitch`) anchored to the real longitudinal J4 gripper body axis (`GripperHolder L` `+Y`, `+10.12°` at `rev_C` Home) so `0°` locks top/bottom faces dead-flat parallel to the ground, `-90°`/`+90°` perpendicular, and any custom angle `-180°..+180°`.
- Aligned `src/core/kinematics/AnalyticalIk4Dof.ts` to `psiBody` via exact rigid offset `link3BodyOffset = psi3 - psiBody` so TCP position remains `0.000 mm` while the gripper body holds the exact ground angle.
- Unified J4 lock state (`j4OrientationLockEnabled`, `j4LockedAngleDeg`, `setJ4OrientationLock`, `lockJ4ToCurrentAngle`) with `ikPitchMode` / `ikTargetPitchDeg` in `src/state/useAppStore.ts`, enforcing the lock across FK edits, continuous simulation, hardware telemetry, `Home All`, and Analytical 4-DOF IK. Manual J4 jog/Play are blocked while locked; unlocking leaves J4 where it is with no jump.
- Added compact header **J4 Lock** bar (`J4 Lock`, `0°`, `-90°`, `+90°`, custom degree input) plus J4 card lock icon and `Gnd` / `Lock` readout in `src/ui/MotionPanel.tsx`, and subtle Numerical DLS hint in `src/ui/IkControlView.tsx`.
- Fixed `.ik-grid` flex basis (`flex: 1 1 auto`) in `src/styles/app.css` so `.motion-panel:has(.ik-grid)` auto-expands properly beyond `176px` without clipping branch buttons or `J3`/`J4` rows.
- Added `src/core/kinematics/J4OrientationLock.test.ts` (3 tests) and updated `AnalyticalIk4Dof.test.ts` and `useAppStore.test.ts`.
- Verification: `npm.cmd test` **102/102 passed** (15 files, 1.75 s), `npm.cmd run build` **passed**, live browser check on `http://localhost:5180` (`1280×720`) **passed** (`0` console errors, `0°` dead-flat parallel during `J2/J3` jog, `-90°` straight down, `+35°` upward tilt, unlock without jump).

## 2027-01-01 — Smooth Singularity-Free IK Path Planning, Auto-Pitch Smoothing & Motion Guard
- Extended `src/core/types/index.ts` (`AppConfiguration` `schemaVersion: 1` unchanged) with `singularity_blocked` / `jump_blocked` `IkStatus` values, `SingularityKind`, branch metadata (`azimuthSide`, `elbowSign`, `elbowAngleRad`), and motion-guard fields on `IkSolveResult` (`blocked`, `warning`, `singularityKind`, `minSigmaMPerRad`, `pathType`).
- Smoothed `src/core/kinematics/AnalyticalIk4Dof.ts`: replaced discontinuous `curPhiSide` seeding with continuous link-3 angle seeding, replaced boundary-pinning auto-pitch clamping with 2-lobe singularity-aware optimization (`12°` elbow margin + 11 samples/lobe + 5 golden-section refinement steps), fixed folded-elbow `branchKey`, and added `15 mm` unreachable azimuth anti-flip guard.
- Updated `src/core/kinematics/AnalyticalIk3Dof.ts` with folded-elbow `branchKey`, branch metadata, and `15 mm` unreachable azimuth anti-flip guard.
- Updated `src/core/kinematics/InverseKinematicsSolver.ts`: exported exact Cardano `computeJacobianSingularValues`, added adaptive singularity-robust damping, and selected the closest converging seed in `multiStart`.
- Added pure `src/core/kinematics/SingularityGuard.ts` (`assessPoseSingularity`, `isEscapingSingularity`, `checkJointStepSmoothness`, `planSmoothIkMotion`): checks `22 mm` J1 base-axis clearance, `6°` elbow extension/fold clearance, Jacobian `σ_min` (`16 mm/rad` for ≥3-DOF, `12 mm/rad` for 2-DOF), subdivided Cartesian validation (`8 mm` / `12°`), smooth singularity-free joint-space arc fallback on discrete moves (preserving J4 lock when enabled), escape rule from existing singular poses (such as `rev_C` Home `β = 0°`), and hard blocking with warnings when no smooth path exists.
- Integrated `ikWarning`, `ikTrajectory`, `stepIkTrajectory` (`90°/s` max output speed), `cancelIkTrajectory`, and `clearIkWarning` into `src/state/useAppStore.ts`, routing `solveIkToTarget` through `planSmoothIkMotion` and keeping `joints` completely untouched on blocked moves.
- Wired red blocked visuals (`SceneManager.ts`), viewport alert banner + trajectory RAF playback (`Viewport3D.tsx`), status badges/warning box/animated discrete moves (`IkControlView.tsx`), and `.viewport-warning`/`.ik-warn-banner` styles (`app.css`).
- Added `src/core/kinematics/SingularityGuard.test.ts` (6 tests) and store guard/animation test in `src/state/useAppStore.test.ts`. Updated boundary-excursion test expectation in `useAppStore.test.ts` (`blocked: true`, `singularity_blocked`/`unreachable`, branch memory preserved).
- Stress-path benchmark improvements on `rev_C`:
  - Through J1 axis: `90.7°` jump / `1` flip / `σ=0.0000` → **`9.9°` / `0` flips / blocked safely (`< 22 mm`) / `σ=0.0288`**
  - Vertical overhead sweep: `36.5°` snap → **`10.5°` / `0` flips / `0` blocked / `σ=0.0424`**
  - Inner dead-zone sweep: `26.9°` snap / `σ=0.0000` → **`11.3°` / `0` flips / blocked safely / `σ=0.0274`**
  - Outer boundary sweep: `19.6°` / `σ=0.0000` → **`10.1°` / `0` flips / blocked safely / `σ=0.0392`**
  - Discrete cross-axis move: validated **`joint_space` arc (22 smooth non-singular waypoints)**.
- Verification: `npm.cmd test` **109/109 passed** (16 files, 2.36 s), `npm.cmd run build` **passed** (2.23 s), live browser check on `http://localhost:5181` **passed** (`0` console errors, 50/50 requests HTTP 200; verified healthy reach, base-axis `Singularity Blocked` hold + alert banner, smooth animated cross-axis recovery clearing alert, and `(600, 0, 300)` `Jump Blocked` hold + alert banner).


## 2027-01-01 — Android Toolchain, Anti-Slop UI Guidelines, Remote Bridge & Native Android Controller App
- Installed Android CLI (`C:\Users\siama\AppData\AndroidCLI\android.exe` v1.1.17205650), zero-UAC portable Temurin JDK 17 (`C:\Users\siama\AppData\Local\Programs\TemurinJDK17\jdk-17.0.21.1+2`), Android SDK packages (`platforms/android-35`, `platforms/android-36`, `build-tools/35.0.0`, `build-tools/36.0.0`, `platform-tools`), and official Android skills (`jetpack-compose-performance`, `adaptive`, `android-permissions-security`).
- Documented anti-AI-slop Android design tokens, ergonomics, and Compose/UDF architecture rules in `04_DOCUMENTATION/Android_UI_Guidelines.md`.
- Implemented zero-dependency Digital Twin remote bridge (`robot-remote-v1`):
  - `02_APPLICATION/scripts/remoteBridgePlugin.mjs` (RFC 6455 WebSocket relay on `/ws/remote?role=twin|controller` + CORS-enabled `/api/remote/info`, `/api/remote/state`, `/api/remote/command`).
  - `02_APPLICATION/vite.config.ts` (`host: true`, `port: 5173`).
  - `02_APPLICATION/src/hardware/RemoteControllerBridge.ts` (command validation, state snapshot builder, store dispatcher, auto-reconnecting WS + optional Chrome/Edge Web Serial Bluetooth Incoming COM port).
  - Wired into `src/App.tsx`, `src/ui/Toolbar.tsx` (`Remote` popover showing LAN IP:port & BT COM connect), `src/ui/Icons.tsx`, and `src/styles/app.css`.
  - Added `src/hardware/RemoteControllerBridge.test.ts` (7 tests). Verification: `npm.cmd test` **116/116 passed** (17 files), `npm.cmd run build` **passed**, live Vite probe HTTP 200.
- Built native Kotlin + Jetpack Compose (Material 3) Android app in `06_ANDROID_APP/` (`com.digitaltwin.armremote`, AGP 9.0.1, Kotlin 2.3.20, `compileSdk/targetSdk 36`, `minSdk 26`):
  - Unified `robot-remote-v1` protocol (`protocol/RobotProtocol.kt`) + 4 transports (`WifiWsTransport`, `WifiEsp32HttpTransport`, `BleNusTransport`, `BluetoothClassicSppTransport`) + `ConnectionPreferences` + `ArmRemoteViewModel` (30 Hz throttled drags, immediate safety bypass on E-Stop/Home/J4 Lock/steppers).
  - Precision graphite anti-AI-slop UI (`TopControlBar`, `FkControlScreen` with J1–J4 + J4 Ground-Angle Lock, `IkControlScreen` with Canvas XY jog pad + Z elevation track + 1/5/10/25 mm steppers + pitch/branch controls, `ConnectionSheet` with Wi-Fi / BLE / BT Classic tabs and empty/permission/error states).
  - Added JVM unit tests (`RobotProtocolTest.kt`, `ArmRemoteViewModelTest.kt`).
  - Verification: `.\gradlew.bat testDebugUnitTest assembleDebug --no-daemon` **BUILD SUCCESSFUL** (`42 actionable tasks: 42 executed`), generating `06_ANDROID_APP/app/build/outputs/apk/debug/app-debug.apk`.


## 2027-01-02 — Dual Wireless Android Update Pipeline (Wireless ADB + GitHub Releases OTA, v1.1.0)
- Generated persistent PKCS12 signing keystore outside the workspace (`C:\Users\siama\.android\armremote-ota.jks`, RSA-2048, 25-year validity) and local `06_ANDROID_APP/keystore.properties` (ignored via `.gitignore`).
- Added `06_ANDROID_APP/version.properties` (`VERSION_CODE=2`, `VERSION_NAME=1.1.0`) and updated `app/build.gradle.kts` to enable `buildConfig`, inject `UPDATE_REPO = "KhandakerSiamAhmed/Digital-Twin-Arm-Remote"`, and sign **both** `debug` and `release` with the unified `ota` signing config so Wireless ADB and GitHub OTA updates never hit `INSTALL_FAILED_UPDATE_INCOMPATIBLE`.
- Implemented verified in-app GitHub Releases OTA updater (`com.digitaltwin.armremote.update`):
  - `UpdateModels.kt` (`AppReleaseInfo`, `UpdateStatus`, `UpdateVersionComparator`).
  - `GitHubReleaseParser.kt` (GitHub release JSON + `update-manifest.json` + SHA-256 normalization).
  - `AppUpdateManager.kt` (OkHttp check/download, streaming SHA-256 verification before atomic rename, scoped `FileProvider` `cache-path="updates/"`, dynamic `canRequestPackageInstalls()` check).
  - Manifest updated with `REQUEST_INSTALL_PACKAGES` and non-exported `FileProvider` (`${applicationId}.updateprovider` + `res/xml/update_file_paths.xml`).
  - Wired into `ArmRemoteViewModel`, `ConnectionSheet` (scrollable + `App Update` section), and `MainActivity` (startup stale-APK cleanup, silent update check, slim graphite `UpdateBanner`, `ACTION_MANAGE_UNKNOWN_APP_SOURCES` launcher).
  - Added `AppUpdaterTest.kt` (5 unit tests).
- Created PowerShell 5.1 wireless pipeline scripts in `06_ANDROID_APP/pipeline/`: `Pair_Wireless_Device.ps1`, `Push_Wireless_Adb.ps1` (mDNS auto-discovery + `devices.json` + `android install --use-delta-install` with `adb install -r` fallback + `apksigner.bat` cert printout), `Publish_GitHub_Release.ps1` (version bump, test, release build, SHA-256 `update-manifest.json`, `gh.cmd release create`), and `Push_Update.bat`.
- Created public GitHub Releases repo `https://github.com/KhandakerSiamAhmed/Digital-Twin-Arm-Remote` (no local `.git` created in `D:\DIgital Twin`) and published initial release **`v1.1.0`** (`arm-remote-v1.1.0.apk` + `update-manifest.json`).
- Documented setup & daily usage in `04_DOCUMENTATION/Android_Wireless_Pipeline.md`.
- Verification: `gradlew.bat testDebugUnitTest assembleDebug assembleRelease --no-daemon` **PASS** (10/10 unit tests); `apksigner.bat verify --print-certs` confirmed identical SHA-256 (`e5a98e36119c579329f281f57b18e97dfe490baed11b3ff2b9257499ae80b06f`) on `debug` & `release`; `Push_Wireless_Adb.ps1 -SkipBuild -DryRun` **PASS**; GitHub Release `v1.1.0` verified with matching SHA-256 (`fcbae8910ab94a8de4edd47f60a6b7b490287858238127028e3afbcb1d626d25`); `Test-Path .git` = `False`; `CAD/Step Files/` = `61`.


## 2027-01-02 — Custom Nano Banana Logo (Web Digital Twin + Android App)
- Generated a 1:1 Precision Graphite side-profile 4-DOF robotic arm emblem via `image-generator` (Nano Banana): `#16171B` background (sampled from `(8,8)`), `#E5E7EB` base and arm links, `#7C8390` revolute joint housings, and `#3B82F6` joint pins + TCP indicator dot inside the parallel gripper (zero text, glows, or gradients).
- Exported resized PNG assets via PowerShell `System.Drawing` (`HighQualityBicubic`):
  - Web: `02_APPLICATION/public/logo.png` (`512×512`) and `02_APPLICATION/public/favicon.png` (`64×64`).
  - Android: `res/drawable-nodpi/app_logo.png` (`256×256`), `res/drawable-nodpi/ic_launcher_foreground_img.png` (`432×432`, centered `294×294` inside safe zone on `#16171B`), and `mipmap-{mdpi,hdpi,xhdpi,xxhdpi,xxxhdpi}/ic_launcher.png` & `ic_launcher_round.png` (`48`–`192` px). Removed legacy Bugdroid `.webp` mipmaps and `drawable/ic_launcher_foreground.xml`.
- Integrated into Web app (`index.html` favicon + `apple-touch-icon`, `src/ui/Toolbar.tsx` `22×22` brand mark, `src/styles/app.css` `.toolbar-logo`).
- Integrated into Android app (`res/drawable/ic_launcher_background.xml` solid `#16171B`, `res/mipmap-anydpi-v26/ic_launcher{,_round}.xml` pointing to `ic_launcher_foreground_img`, `TopControlBar.kt` `26dp` logo thumbnail, `ConnectionSheet.kt` `24dp` header emblem).
- Verification: `npm.cmd test` **116/116 passed** (17 files); `npm.cmd run build` **PASS** (2.10 s, `dist/logo.png` & `dist/favicon.png` present); live Vite probe on port 5184 returned HTTP 200 (`image/png`) for `/logo.png` & `/favicon.png` and confirmed `/favicon.png` in `/`; Android `gradlew.bat testDebugUnitTest assembleDebug --no-daemon` **PASS** (10/10 unit tests, 26 s); `Test-Path .git` = `False`; `CAD/Step Files/` = `61`.


## 2027-01-02 — Android App IK X & Y Sliders
- Added dedicated **X** and **Y** sliders (`XY SLIDERS`, `[-400, +400] mm`, matching `XY_RANGE_MM` with `XyJogPad`) to `06_ANDROID_APP/app/src/main/kotlin/com/digitaltwin/armremote/ui/components/IkControlScreen.kt` directly between the XY Jog Pad / Z Elevation Track and the Precision Stepper Matrix.
- Styled to match `FkControlScreen.kt` and `04_DOCUMENTATION/Android_UI_Guidelines.md`: axis-colored tracks/thumbs (`AxisX` `#E06C75`, `AxisY` `#73C991`), `#1D1F24` inactive track, `1dp` hairline dividers, fixed-width `64dp` tabular-nums readout, and local drag state to prevent telemetry-echo jitter and stale release commits. Uses `rememberUpdatedState(target)` so dragging one axis preserves the latest values of the other two.
- Added `ikSingleAxisUpdatesPreserveOtherAxes` unit test in `06_ANDROID_APP/app/src/test/kotlin/com/digitaltwin/armremote/viewmodel/ArmRemoteViewModelTest.kt`.
- Verification: `gradlew.bat testDebugUnitTest assembleDebug --no-daemon` **PASS** (**11/11** unit tests: `RobotProtocolTest` 3/3, `AppUpdaterTest` 5/5, `ArmRemoteViewModelTest` 3/3; BUILD SUCCESSFUL in 21 s); `Test-Path .git` = `False`; `CAD/Step Files/` = `61` (untouched).


## 2027-01-02 — Smooth C³ Pick & Place Path Generation & Web 3D Animation (+ Future Goal Recorded)
- Recorded user's future roadmap goal in `CONTEXT.md`: once gripper CAD is complete, build a full virtual-box pick-and-place robot in the Digital Twin using smooth, jerk-free paths with closed-loop encoder feedback from each joint (`J1`–`J4`).
- Implemented zero-dependency pure trajectory engine in `02_APPLICATION/src/core/trajectory/`:
  - `SmoothProfile.ts` — 7th-order septic C³ S-curve time scaling (`s(u) = 35u⁴ - 84u⁵ + 70u⁶ - 20u⁷`, zero endpoint velocity/accel/jerk), physical output-space velocity/accel/jerk duration sizing, Fritsch-Carlson monotone cubic Hermite joint splines (zero overshoot), and output-shaft arc-length parameterization.
  - `PickPlacePlanner.ts` — 8-phase Pick & Place planner (`approach_pick → descend_pick → pick_dwell → lift_pick → transit → descend_place → place_dwell → [retreat_place]`) chained via `planSmoothIkMotion` with continuous branch tracking, arched Cartesian transit (automatic singularity-free joint-space fallback near J1 base axis), J4 ground-angle lock support, and FK-verified TCP path sampling.
- Extended `src/core/types/index.ts` (`MotionPanelTab = 'fk' | 'ik' | 'path'`, Pick & Place types; `AppConfiguration` `schemaVersion: 1` untouched).
- Wired Pick & Place state, options, gizmo mutual exclusion, and RAF playback/scrub/loop actions into `src/state/useAppStore.ts`.
- Added 3D Pick & Place overlay (emerald Pick & amber Place markers with vertical drop lines, corner dots, vertex-colored TCP path curve, elapsed progress trace, and draggable world-space translation gizmos) in `src/scene/SceneManager.ts` and `src/ui/Viewport3D.tsx`.
- Built 3-column `src/ui/PickPlaceView.tsx`, added `Pick & Place` tab in `src/ui/MotionPanel.tsx`, and appended Precision Graphite `.pp-*` styles in `src/styles/app.css`.
- Added unit tests: `SmoothProfile.test.ts` (4/4), `PickPlacePlanner.test.ts` (4/4), and Pick & Place store test in `useAppStore.test.ts` (26/26).
- Verification: `npm.cmd test` **125/125 passed** (19 files); `npm.cmd run build` **PASS** (2.04 s, zero errors); live browser QA at `http://localhost:5189` **PASS** (0 console errors, 50/50 HTTP 200; default `(200, -180, 80)` → `(-180, -180, 80)` mm generated `Valid · 10.37s`, `885.2 mm · 8 phases`, animated cleanly to completion, Pick gizmo toggled `Pick Point` legend); `Test-Path .git` = `False`; `CAD/Step Files/` = `61`.


## 2027-01-02 — Fix Pick & Place with J4 Ground-Angle Lock Active
- Fixed 4 root causes when using Pick & Place with `J4 Lock`:
  1. `src/state/useAppStore.ts` — `setJ4OrientationLock`, `setIkSolverMode`, `setIkBranchPreference`, and `setIkEndEffector` now stop active Pick & Place playback and mark the plan dirty; `setJ4OrientationLock` auto-regenerates the trajectory when on the `Pick & Place` tab; `stopPickPlacePath` re-applies `applyJ4LockIfEnabled` if locked.
  2. `src/core/kinematics/SingularityGuard.ts` — Phase A `startPitchRad` now uses `computeJ4GroundPitchRad` (full `[-π, π]`) instead of `computeCurrentToolPitchRad` (which folded `|angle| > 90°` into `[-90°, +90°]` and tripped false jump blocks at `120°`, `150°`, `±180°`).
  3. `src/core/kinematics/J4OrientationLock.ts` & `SingularityGuard.ts` — `solveJ4ForGroundPitch` now accepts optional `side: 'front' | 'back' = 'front'`, and Phase B passes the candidate's actual branch side so `back:*` branches keep J4 locked accurately.
  4. `src/core/trajectory/PickPlacePlanner.ts` — enforces `solverMode = 'analytical'`, `pitchMode = 'fixed'`, and `targetPitchRad = j4LockedAngleDeg` whenever `j4LockEnabled` is true (even if UI solver mode was `numerical_dls`).
- Updated `src/ui/PickPlaceView.tsx` to display the active `J4 Lock <deg>°` badge in the `Smooth Motion & Playback` card header.
- Added regression tests in `PickPlacePlanner.test.ts` (5/5: `[0, -90, 90]°` on default points and `[120, 180, -180]°` on interior points with `numerical_dls` override) and `useAppStore.test.ts` (27/27: live J4 lock toggle stops playback, auto-regenerates, maintains `-90°` throughout playback, unlocks cleanly).
- Verification: `npm.cmd test` **127/127 passed** (19 files); `npm.cmd run build` **PASS** (2.02 s, zero errors); live browser QA at `http://localhost:5190` **PASS** (0 console errors, 50/50 HTTP 200; live J4 lock switching from unlocked `10.37s` → `-90°` `12.07s` → `0°` `13.28s` → `+90°` `11.27s` all auto-regenerated & played smoothly); `Test-Path .git` = `False`; `CAD/Step Files/` = `61`.


## 2027-01-02 — Collision-Free Safe Posture Guard (`J3 Up · J2 Back` / `back:dn`)
- Verified on live `rev_C` CAD at `(200, -180, 80) mm` (`lock -90°`) that **`back:dn`** keeps the J2 motor behind the shoulder (`d(j3_motor, j2_motor) = 175 mm`, `d(j3_gear, j2_motor) = 333 mm` vs `52–53 mm` on `front:*`) and J3 arched upside (`J3_Z = 251–413 mm`, `d(grip, j3_gear) = 180 mm` vs `80–88 mm` on `back:up` / `front:dn`).
- `src/core/kinematics/J4OrientationLock.ts` — added `detectJ4AzimuthSide` and optional `side: 'front' | 'back' = 'front'` on `computeJ4GroundPitchRad` so `back:dn` reports `0°` horizontal outward.
- `src/core/kinematics/AnalyticalIk4Dof.ts` — added `enforceSafePosture` option (default `false` in raw solver): restricts to `azimuthSide === 'back'` and `elbowSign === (zUpSign < 0 ? -1 : 1)`, seeds auto-pitch downward-outward when entering from `front`, penalizes wrist folding (`> 95°`), and unwraps `J2` over the top from Home.
- `src/core/kinematics/SingularityGuard.ts` — added `enforceSafePosture`, skips Cartesian Phase A when entering from `front` so entry uses an over-the-top joint-space arc (`extractJ4OrientationFrame().zUpSign`, `J3.z > 0.03 m`, allowing smooth overhead joint-space pass through `r_TCP = 0`), and tracks `prevLockedJ4Motor` continuously across waypoints to eliminate a ±360° J4 wrap jump discovered during verification.
- `src/core/trajectory/PickPlacePlanner.ts` — added `enforceSafePosture = true` default (forcing analytical solver).
- `src/state/useAppStore.ts`, `src/ui/MotionPanel.tsx`, `src/ui/PickPlaceView.tsx` — added `safePostureEnabled` (default `true`), `setSafePostureEnabled`, side-aware J4 lock & live ground-angle readout, and the `J3 Up · J2 Back` header toggle + telemetry label.
- Added unit tests in `PickPlacePlanner.test.ts` (6/6: asserts `detectJ4AzimuthSide === 'back'`, `p3.z > p4.z`, `p3.z > 0.08 m`, `d(J3_motor, J2_motor) > 0.12 m`, J2 motor behind shoulder, and `d(gripper, J3_gear) > 0.10 m` across `auto`, `-90°`, `0°`, and `+90°` paths) and `useAppStore.test.ts` (28/28: `safePostureEnabled` default & `0°` ground-angle check on `back:dn`).
- Verification: `npm.cmd test` **129/129 passed** (19 files); `npm.cmd run build` **PASS** (2.27 s, zero errors); live browser QA at `http://localhost:5191` **PASS** (0 console errors, 50/50 HTTP 200; confirmed `J3 Up · J2 Back` ON by default, unlocked `13.66s`, `-90°` `9.51s`, `0°` `12.81s`, visual inspection confirmed J3 upside & J2 motor in back); `Test-Path .git` = `False`; `CAD/Step Files/` = `61`.


## 2027-01-02 — Trapezoidal Motion Profile & Per-Motor Current / Min / Max RPM Telemetry
- Extended `src/core/types/index.ts` with `MotionProfileType = 'scurve' | 'trapezoidal'`, `MotorRpmStats`, `profileType`/`accelFraction` on `PickPlacePhaseSegment`, and `profileType`/`motorRpmStats` on `PickPlacePlan`.
- Extended `src/core/trajectory/SmoothProfile.ts` with `computeTrapezoidalTiming` (exact trapezoidal & triangular regimes), `evaluateTrapezoidalProfile`, and `evaluateMonotoneHermiteWithDerivative` (exact analytical spline derivative).
- Extended `src/core/trajectory/PickPlacePlanner.ts` to support `profileType: 'scurve' | 'trapezoidal'` (keeping `peakOutputJerkRadPerSec3 = 0` for trapezoidal to avoid `Infinity`), return exact instantaneous `motorRpm` from `evaluatePickPlacePlan`, and sample `motorRpmStats` (`minRpm`, `maxRpm`, `peakAbsRpm`) per joint across every motion segment (including ramp corners).
- Wired `pickPlaceProfileType`, `liveMotorRpm`, `motorRpmStats`, and `resetMotorRpmStats` into `src/state/useAppStore.ts` across Pick & Place playback, FK simulation, and IK trajectory stepping; changing `profileType` auto-regenerates Pick & Place.
- Updated `src/ui/PickPlaceView.tsx` (`S-Curve | Trapezoidal` selector + compact 4-row `Motor / Cur / Min / Max` RPM table), `src/ui/MotionPanel.tsx` (`RPM cur  min · max` line inside each configured FK joint card), and `src/styles/app.css`.
- Verification: `npm.cmd test` **133/133 passed** (19 files: `SmoothProfile.test.ts` 6/6, `PickPlacePlanner.test.ts` 7/7, `useAppStore.test.ts` 29/29); `npm.cmd run build` **PASS** (2.38 s, zero errors); live browser QA at `http://localhost:5192` **PASS** (0 console errors, 50/50 HTTP 200; S-Curve `13.66s` → Trapezoidal `8.26s`, live mid-motion RPM table verified cleanly); `Test-Path .git` = `False`; `CAD/Step Files/` = `61`.


## 2027-01-02 — Smooth Cubic Bezier Arch + Ultra-Low Jerk + Per-Motor RPM Limits
- Replaced the two-line `/\` tent transit in `src/core/trajectory/PickPlacePlanner.ts` with `planSmoothBezierLeg()` — a genuine **Cubic Bezier arch** with vertical takeoff and touchdown tangents (`P1=[P0.x,P0.y,zArch]`, `P2=[P3.x,P3.y,zArch]`), validated step-by-step with analytical IK, `checkJointStepSmoothness`, `assessPoseSingularity`, and `enforceSafePosture` (`J3 Up · J2 Back`), eliminating sharp mid-air peaks and unnecessary stops for both carry (`pick → place`) and return approach (when already in `back:dn`). Automatic fallback to `lift_pick → transit (joint_space) → descend_place` remains near the J1 base axis.
- Tuned `DEFAULT_MOTION_LIMITS` for ultra-low jerk (`maxOutputAccelRadPerSec2 = 1.8`, `maxOutputJerkRadPerSec3 = 5.0`) and added `DEFAULT_MOTOR_MAX_RPM_LIMITS` (`{ J1: 180, J2: 250, J3: 250, J4: 60 }`).
- Enforced strict per-motor RPM limits inside `buildMotionSegment()` via exact `1/T` duration scaling (with `2%` margin), keeping every motor's peak `|RPM|` strictly `<= limitRpm` while reducing accel by `1/scale²` and jerk by `1/scale³`.
- Wired `motorMaxRpmLimits` and `setMotorMaxRpmLimit` into `src/state/useAppStore.ts` (clamps FK motor velocity input & auto-regenerates Pick & Place on change).
- Upgraded `src/ui/PickPlaceView.tsx` & `src/styles/app.css` to a crisp 5-column `Motor | Cur | Min | Max | Lim` table with inline editable per-motor RPM limits and a clean single-line header (`Approach Pick · 944.5 mm / C³ S-Curve`).
- Verification: `npm.cmd test` **135/135 passed** (19 files: `PickPlacePlanner.test.ts` 8/8 including `< 20°` transit turn angle & strict tight-limit enforcement for both profiles, `useAppStore.test.ts` 30/30); `npm.cmd run build` **PASS** (2.30 s, zero errors); live browser QA at `http://localhost:5193` **PASS** (0 console errors, 50/50 HTTP 200; confirmed smooth rounded carry & return arches, changing `J2 Lim` `250 → 90` auto-regenerated `8.42s → 10.63s` holding `J2` at `-85.8 / +88.2 RPM`); `Test-Path .git` = `False`; `CAD/Step Files/` = `61`.

### 2027-01-02 — Pushed Workspace Updates to GitHub (`main`)
- Committed and fast-forwarded `KhandakerSiamAhmed/Multimodal-Cycloidal-Robot` (`main`) via the GitHub Git Data REST API (`gh.cmd`, no local `.git`): [`a2e937f1dc897b5bd20cf88a6a50b6be140fd924`](https://github.com/KhandakerSiamAhmed/Multimodal-Cycloidal-Robot/commit/a2e937f1dc897b5bd20cf88a6a50b6be140fd924).
- Changes: **67 files** (`32` added, `24` modified, `11` legacy Android Bugdroid icon files removed) across `Digital-Twin/`, `Android-App/`, and `Documentation/Digital-Twin/`.
- Security & invariants: verified `0` secret/ignored files pushed (`keystore.properties`, `pipeline/devices.json`, `local.properties`, `*.jks`, `*.keystore`, `rev_A`/`rev_B` GLBs excluded), remote-only files (`Digital-Twin/README.md`, `Digital-Twin/fetch_joint_angle.py`, `Android-App/README.md`) preserved, `Test-Path .git` = `False`, and `CAD/Step Files/` = `61`.


## 2027-01-02 — Per-Joint Angle Limits in Pick & Place Path Generation (Lower & Upper, Slider + Textbox)
- Fixed `2πk` wrapped-angle limit selection (`resolveAngleForJoint`) in `src/core/kinematics/AnalyticalIk4Dof.ts`, `AnalyticalIk3Dof.ts`, and `AnalyticalIk2Dof.ts` so valid solutions inside shifted ranges (e.g. `[0°, 360°]`) are picked accurately instead of being falsely rejected/clamped. Updated safe-posture over-the-top `J2` adjustment to respect `isWithinLimits`.
- Improved limit-failure reporting in `src/core/kinematics/SingularityGuard.ts`: reports `limit_clamped` with offending joint IDs when Phase B destinations fail limits, respects limits during the over-the-top `J2` adjustment, and blocks/reports `limit_clamped` if a waypoint or J4 lock clamps along a joint-space arc.
- Added `PathJointAngleLimit` and `JointAngleStats` in `src/core/types/index.ts` and `jointAngleStats` on `PickPlacePlan` (`AppConfiguration` `schemaVersion: 1` unchanged).
- Extended `src/core/trajectory/PickPlacePlanner.ts` with `PATH_JOINT_ANGLE_SLIDER_{MIN,MAX}_DEG` (`-360..360`), `createDefaultPathJointAngleLimits()`, `createEmptyJointAngleStats()`, `jointAngleLimits` intersection with Layer 4 `joint.limits`, pre-clamp start-pose validation, per-waypoint Bezier limit checking, and exact swept `jointAngleStats` (using `model.apply(...)`).
- Wired `pickPlaceJointAngleLimits`, `setPickPlaceJointAngleLimit` (clamps `[-360, 360]`, enforces `minDeg < maxDeg`, auto-enables on min/max edit, supports `{ regenerate: false }` during slider drags), and `resetPickPlaceJointAngleLimits` into `src/state/useAppStore.ts`.
- Added full-width `Joint Angle Limits (°)` card in `src/ui/PickPlaceView.tsx` & `src/styles/app.css` with per-joint enable checkbox, live swept angle range (`min..max°`), `Min`/`Max` range sliders + draft-buffered numeric textboxes, `Reset` button, and responsive 4-col → 2×2 grid layout.
- Added tests in `AnalyticalIk4Dof.test.ts` (shifted `[0°, 360°]` `2πk` representative), `PickPlacePlanner.test.ts` (padded valid bounds, tight block, start-pose rejection, Layer 4 conflict & intersection), and `useAppStore.test.ts` (clamping, `min < max`, deferred drag regen, auto-regen, reset).
- Verification: `npm.cmd test` **138/138 passed** (19/19 files); `npm.cmd run build` **PASS** (2.14 s, zero errors); live browser QA at `http://localhost:5194` **PASS** (0 console errors; `Generate Path` → `Valid · 12.19s` with swept ranges `J1 -259..0°`, `J2 -168..0°`, `J3 -115..0°`, `J4 -23..10°`; tightening `J1` to `[-5, 5]` auto-enabled, synced sliders, and displayed red blocked banner; slider tracked textbox; `Reset` restored `Continuous` and `Valid · 12.19s`).


## 2027-01-02 — Real-Time 3D Robot Preview for Joint Angle Limits
- Added `JointAngleLimitPreview` in `src/core/types/index.ts` and pure helper `applyJointAngleLimitPreview()` in `src/core/trajectory/PickPlacePlanner.ts` (bypasses narrow Layer 4 mechanical limits on the temporary clone and respects `ratio`/`direction`/`zeroOffset` without mutating real `state.joints`).
- Added `pickPlaceLimitPreview` and `setPickPlaceLimitPreview` in `src/state/useAppStore.ts` (pauses playback when previewing; auto-clears on tab leave, playback, stop, scrub, home, FK/IK edits, and limit reset).
- Wired `Viewport3D.tsx` to compute FK from `renderJoints = applyJointAngleLimitPreview(joints, transmissions, pickPlaceLimitPreview)` (keeps `state.joints` untouched so autosave and path start poses are unaffected) and display `Preview · Jx Min/Max <deg>°` in the viewport legend.
- Hooked both `Min`/`Max` sliders (with window `pointerup`/`pointercancel` drag cleanup + focus preview) and numeric textboxes (live preview on focus/typing) in `src/ui/PickPlaceView.tsx`, plus active row highlight styling (`.pp-limit-previewing`) in `src/styles/app.css`.
- Added unit tests in `PickPlacePlanner.test.ts` (10/10) and `useAppStore.test.ts` (32/32).
- Verification: `npm.cmd test` **140/140 passed** (19/19 files); `npm.cmd run build` **PASS** (2.09 s, zero errors); live browser QA at `http://localhost:5195` **PASS** (0 console errors; verified live textbox preview `Preview · J2 Min -90°`, live slider preview `Preview · J1 Max 60°`, row highlight, and clean restoration to Home on blur).


## 2027-01-02 — Saved Joint Angle Limit Slots (Disk + LocalStorage, Unlimited Slots, Download, Delete)
- Added `JointAngleLimitSlot` and `JointAngleLimitSlotsFile` in `src/core/types/index.ts` (`AppConfiguration` `schemaVersion: 1` unchanged).
- Added zero-dependency Vite middleware `scripts/angleLimitSlotsPlugin.mjs` (registered in `vite.config.ts`) serving `GET`/`PUT /api/config/angle-limit-slots` on both dev and preview servers, persisting directly to `03_CONFIGURATIONS/joints/path_angle_limit_slots.json`.
- Created `src/core/config/AngleLimitSlotsManager.ts` (sanitization, lowest-unused `Slot N` auto-naming, single-slot JSON export, multi-slot file serialization/parsing, safe `localStorage` fallback, and graceful disk sync).
- Wired `pickPlaceAngleLimitSlots`, `activeAngleLimitSlotId`, `hydrateAngleLimitSlotsFromDisk` (called on app startup in `App.tsx`), `addAngleLimitSlot`, `saveCurrentAngleLimitsToSlot`, `loadAngleLimitSlot`, `renameAngleLimitSlot`, and `deleteAngleLimitSlot` into `src/state/useAppStore.ts`.
- Added `IconDownload` & `IconTrash` in `src/ui/Icons.tsx`, upgraded the `Joint Angle Limits (°)` card in `src/ui/PickPlaceView.tsx` with header `Save` and `+ Slot` buttons plus a `Slots` strip (`+ Add Slot`, click-to-load, double-click inline rename, per-slot overwrite/download/delete), and added `.pp-slots-*` Precision Graphite styles in `src/styles/app.css`.
- Added `AngleLimitSlotsManager.test.ts` (4/4) and store slot CRUD test in `useAppStore.test.ts` (33/33).
- Verification: `npm.cmd test` **145/145 passed** (20/20 files); `npm.cmd run build` **PASS** (2.12 s, zero errors); live browser QA at `http://localhost:5196` **PASS** (0 console errors; saved `Slot 1`–`Slot 3`, loaded `Slot 1`, downloaded `slot_1_angle_limits.json`, deleted `Slot 3`, reloaded page and confirmed `Slot 1`/`Slot 2` persisted, cleaned up test slots); confirmed `03_CONFIGURATIONS/joints/path_angle_limit_slots.json` updated cleanly on disk (`"slots": []`).


## 2027-01-02 — Path Planning TCP (IK) Control & Last-Position Persistence
- Extended `PickPlaceGizmoTarget` in `src/core/types/index.ts` to `'none' | 'pick' | 'place' | 'tcp'`.
- Added pure helper `doMotorAnglesMatch()` in `src/core/trajectory/PickPlacePlanner.ts` (ratio-aware output-angle tolerance check).
- Added Pick & Place session persistence (`PICK_PLACE_SESSION_KEY = 'digital_twin.pick_place_session.v1'`, `PickPlaceSessionState`, `savePickPlaceSession`, `loadPickPlaceSession`, `clearPickPlaceSession` with strict validation/clamping) in `src/core/config/ConfigurationManager.ts` (`AppConfiguration` `schemaVersion: 1` unchanged).
- Updated `src/state/useAppStore.ts`:
  - Hydrates Pick/Place points and options from `loadPickPlaceSession()` in `createInitialState()`.
  - Extracted `buildActiveJointAngleLimitsMap()` shared by `generatePickPlacePath()` and loop replanning.
  - Marks `pickPlaceDirty: true, pickPlaceTimeSec: 0` on every external joint move (`resetRevADefaultJoints`, `setJointMotorAngleRad`, `setJointOutputAngleRad`, `stepSimulation`, `solveIkToTarget`, `stepIkTrajectory`, `requestApplyConfig`, `confirmApplyPendingConfig`) and auto-refreshes the Pick & Place preview when an IK trajectory finishes on the `path` tab.
  - Added `'tcp'` support to `setPickPlaceGizmoTarget()` (stays on `motionTab === 'path'`, snaps `ikTargetWorld` to live TCP without moving joints, mutually exclusive with `'pick'`/`'place'`/`ikEnabled`).
  - Updated `playPickPlacePath()` to verify `doMotorAnglesMatch` against expected start/current pose and regenerate from the arm's actual last pose instead of teleporting back to Home.
  - Updated `stepPickPlacePlayback()` so open-cycle looping seamlessly replans Cycle 2+ from the current end pose (or parks cleanly if unreachable) rather than jumping back to `t = 0`.
  - Defaulted `stopPickPlacePath(resetToStart = false)` to hold the arm at its exact current position and mark the plan dirty.
- Updated `src/ui/Viewport3D.tsx`: keeps IK visuals visible on `motionTab === 'path'`, activates the 3D IK gizmo when `pickPlaceGizmoTarget === 'tcp'` (legend `Move TCP (IK)`), forces live solving + smooth-arc commit recovery from blocked postures when dragging in `path` mode, and flushes both `saveAutosave` and `savePickPlaceSession` on debounce and `beforeunload`/`pagehide`.
- Updated `src/ui/PickPlaceView.tsx` & `src/styles/app.css`: added `Arm TCP (IK)` `.pp-point-block` (cyan dot, `Sync`, `Gizmo`, X/Y/Z mm inputs, inline IK warning) above `Pick (P1)`, wired `Stop` button to `stopPickPlacePath(false)`, added `.pp-dot-tcp`, and tuned `.motion-panel:has(.pp-grid)` max-height to `min(440px, 54vh)`.
- Added unit tests in `PickPlacePlanner.test.ts` (11/11), `ConfigurationManager.test.ts` (5/5), and `useAppStore.test.ts` (34/34).
- Verification: `npm.cmd test` **148/148 passed** (20/20 files); `npm.cmd run build` **PASS** (2.05 s, zero errors); live browser QA at `http://127.0.0.1:5197` **PASS** (12/12 steps, 0 console errors, no visual clipping; confirmed `Move TCP (IK)` gizmo, numeric TCP move to `(150.0, -200.0, 200.0)` mm, `Generate Path` `Valid · 7.15s`, `Stop` holding `(199.8, -180.0, 84.2)` mm, completion at Place Retreat `(-180.0, -180.0, 160.0)` mm, replay continuing from Place Retreat, and full reload persistence restoring `Arm TCP (-6.4, -180.0, 171.7)` mm & `Pick X = 180.0` mm); `Test-Path .git` = `False`; `CAD/Step Files/` = `61`.

### 2027-01-02 — Pushed Pick & Place Updates to GitHub (`main`)
- Committed and fast-forwarded `KhandakerSiamAhmed/Multimodal-Cycloidal-Robot` (`main`) via the GitHub Git Data REST API (`gh.cmd`, no local `.git`): [`bc33bdb532e0c32c1a44aa41b228cc71188cb5d4`](https://github.com/KhandakerSiamAhmed/Multimodal-Cycloidal-Robot/commit/bc33bdb532e0c32c1a44aa41b228cc71188cb5d4).
- Changes: **22 files** (`3` added, `19` modified, `0` removed) covering per-joint angle limits, real-time 3D limit preview, unlimited saved angle limit slots, in-tab `Arm TCP (IK)` control, last-position persistence, unit tests, and `Development_Log.md`.
- Excluded: `CAD_hashes_rev_A.sha256`, `CAD_hashes_rev_B.sha256`, `path_angle_limit_slots.json`, `CAD/`, secrets/keys/APKs/`node_modules`/`dist`. `Test-Path .git` = `False`; `CAD/Step Files/` = `61`.

## 2027-01-02 — Movable & Scalable Obstacle Cube with Scalable Safety Radius
- Extended `src/core/types/index.ts` (`PickPlaceGizmoTarget` += `'obstacle_move' | 'obstacle_scale'`, `ObstacleCubeConfig`, `ObstacleDetourStrategy`, and `obstacleActive` / `obstacleDetourStrategy` / `minObstacleClearanceM` on `PickPlacePlan`).
- Created pure `src/core/trajectory/ObstacleAvoidance.ts` (`DEFAULT_OBSTACLE_CUBE` at `(10, -180, 110)` mm, `70×70×70` mm, `35` mm safety radius; `sanitizeObstacleCube`, exact AABB `signedDistancePointToCube` / `signedDistanceSegmentToCube`, full-arm `assessArmObstacleClearance` over `upper_arm` `J2→J3`, `forearm` `J3→J4`, `wrist` `J4→TCP`, `generateObstacleDetourCurves` with `+Z` Bezier arches, outward/side swings, diagonal arches, & potential-push smoothed fallback, plus `generateJointViaCandidates`).
- Integrated full-arm obstacle avoidance into `src/core/trajectory/PickPlacePlanner.ts` (`validateCartesianCurveLeg`, `validateJointInterpolationLeg` with `allowOverheadBasePass` matching `SingularityGuard.ts`, `planObstacleAwareLeg` with shortest-arc detour selection + joint-space via & `J1`-swing fallback for tall obstacles, fail-fast checks on start pose / Pick / Place, and final sampled clearance telemetry).
- Added optional `obstacle` persistence to `PickPlaceSessionState` in `src/core/config/ConfigurationManager.ts` (backward-compatible with legacy sessions).
- Added `pickPlaceObstacle`, `setPickPlaceObstacle`, and `resetPickPlaceObstacle` in `src/state/useAppStore.ts`, gizmo mutual exclusion, auto-regeneration, and passed `obstacle` into both `generatePickPlacePath()` and seamless loop replanning in `stepPickPlacePlayback()`.
- Rendered the movable/scalable translucent coral-red cube with wireframe edges plus a **sibling** (non-distorting under `TransformControls` scale) exact Minkowski-sum rounded orange safety-radius shell, 3 orthogonal rounded-rect contour loops, and ground footprint loop in `src/scene/SceneManager.ts`, wired with throttled live regeneration in `src/ui/Viewport3D.tsx`.
- Added the `Obstacle Cube (mm)` UI card in `src/ui/PickPlaceView.tsx` and Precision Graphite styles in `src/styles/app.css` (enable checkbox, detour/clearance badge, `Move`/`Scale`/`Reset`, Position & Size X/Y/Z mm inputs, uniform scale slider, and Safety Radius slider + numeric input).
- Added tests: `ObstacleAvoidance.test.ts` (5/5), `PickPlacePlanner.test.ts` (14/14), `useAppStore.test.ts` (35/35), `ConfigurationManager.test.ts` (5/5).
- Verification: `npm.cmd test` **157/157 passed** (21/21 files); `npm.cmd run build` **PASS** (2.22 s, zero errors); live browser QA at `http://127.0.0.1:5198` **PASS** (11/11 checks, 0 console errors, 0 non-200 requests; verified 3D cube + rounded orange safety shell + footprint, `Outer Detour · +29.2 mm`, `Move`/`Scale` gizmos, safety radius expansion `35 → 55 mm`, `X = 20 mm` move, smooth playback/stop, Pick overlap red `Blocked` alert `-90.0 mm`, `Reset`, reload persistence of `48 mm`, and final reset); `Test-Path .git` = `False`; `CAD/Step Files/` = `61`.

## 2027-01-02 — Multi-Turn Road-Overtake Engine, 3D Link Safety Cylinders & Dynamic Mid-Playback Avoidance
- Extended `src/core/types/index.ts` (`linkCylinderRadiusM` on `ObstacleCubeConfig`, `ArmLinkCylinder`, expanded `ObstacleDetourStrategy` with `overtake_*`, `astar_3d`, `rrt_connect`).
- Upgraded `src/core/trajectory/ObstacleAvoidance.ts` with `DEFAULT_LINK_CYLINDER_RADIUS_M` (`22 mm`, clamped `5–60 mm`), exact cylinder-to-cube clearance (`tcpCylinderClearanceFromObstacle`, `cylinderClearanceFromObstacle`, `extractArmCylinders`, `linkClearances` on `ArmObstacleClearance`), C² `sampleClampedCubicBSpline`, multi-turn road-overtake S-bends (`generateRoadOvertakeCurves`), and cylinder-inflated fallback & joint-via generators.
- Created `src/core/trajectory/MotionPlanningEngine.ts` (zero extra backend deps): bounded 26-connected `planVoxelAStar3D` (binary min-heap, turn penalty, greedy shortcutting, clamped cubic B-spline smoothing) and deterministic `planBiRrtConnect4D` (`xorshift32`, full-arm cylinder checks, safe posture, J4 lock support, 25-pass greedy shortcutting).
- Upgraded `src/core/trajectory/PickPlacePlanner.ts` with tiered multi-turn planning (nominal → Road Overtake → 3D Voxel A\* → fallback curves → joint-space / Bi-RRT-Connect / via / `J1`-swing), `startAtPhase` for live mid-flight replanning, `isRemainingPlanClearOfObstacle`, `areMotorWaypointsClearOfObstacle`, and `planSingleObstacleAwareMove`.
- Updated `src/core/config/ConfigurationManager.ts` (persists optional `linkCylinderRadiusM` cleanly) and `src/state/useAppStore.ts` (`showLinkCylinders`, `toggleShowLinkCylinders`, **dynamic mid-playback reactive replanning** inside `setPickPlaceObstacle`, and **obstacle-aware discrete IK routing** inside `solveIkToTarget`).
- Rendered live translucent 3D safety capsules (`CapsuleGeometry` + end-cap rings, cyan clear / red violated, toggleable via `Cylinders`) in `src/scene/SceneManager.ts` and wired live link status + mid-playback drag replanning in `src/ui/Viewport3D.tsx`.
- Upgraded `src/ui/PickPlaceView.tsx` with `Cylinders` toggle, `Cyl` slider + numeric input (`5–60 mm`), combined `Total clearance` readout, and human-readable strategy labels (`Road Overtake`, `3D A* Path`, `Bi-RRT Path`, etc.).
- Added `MotionPlanningEngine.test.ts` (4/4) and expanded `ObstacleAvoidance.test.ts` (5/5), `ConfigurationManager.test.ts` (5/5), `PickPlacePlanner.test.ts` (14/14, including `22 mm` `upper_arm` cylinder overlap detection at `55 mm` safety radius), and `useAppStore.test.ts` (37/37, including mid-playback reactive replanning & obstacle-aware discrete IK).
- Verification: `npm.cmd test` **163/163 passed** (22/22 files, 11.72 s); `npm.cmd run build` **PASS** (2.22 s, zero errors); live browser QA at `http://127.0.0.1:5199` **PASS** (10/10 checks, 0 console errors, 0 HTTP >=400 requests; verified cyan link cylinders, `Road Overtake · +6.7 mm`, `Cylinders` toggle, `Cyl = 34 mm` red `upper_arm` block `-2.2 mm`, `Reset`, dynamic mid-playback replanning `Clear · +357.7 mm` → `3D A* Path · +5.2 mm` without stopping, and final `Reset` `Diag Overtake · +8.8 mm`).


## 2027-01-02 — Resizable Workspace Panels (Assembly Explorer, Inspector, Motion Dock)
- Added pure layout clamping & persistence helper `src/ui/panelLayout.ts` (`PANEL_LAYOUT_STORAGE_KEY = 'digital_twin.panel_layout.v1'`, min/max bounds for all 3 panels, minimum viewport protection `260×140 px`, proportional shrink on narrow windows, and safe `localStorage` load/save).
- Added unit tests `src/ui/panelLayout.test.ts` (7/7 covering Explorer/Inspector/Motion bounds, tight-window clamping, proportional splitting, `null` auto-fit preservation, and JSON fallback).
- Created reusable accessible `src/ui/ResizeHandle.tsx` (`role="separator"`, pointer drag with `document.body` cursor/select lock class, `pointercancel`/unmount cleanup, double-click & `Home` reset, and Arrow / Shift+Arrow keyboard stepping).
- Added optional size props to `src/ui/AssemblyExplorer.tsx`, both render branches (empty & selected) of `src/ui/PropertiesPanel.tsx`, and `src/ui/MotionPanel.tsx` (`heightPx` + `panelRef` typed as `RefObject<HTMLElement>` for React 18 `@types/react`, applying `.motion-panel-resized` to override `:has(.ik-grid)`/`:has(.pp-grid)` caps).
- Wired state, `window` `resize` clamping, drag handles, double-click resets, and `localStorage` persistence on drag end/reset/step in `src/App.tsx`.
- Added `.resize-handle` seam highlight & subtle centered grip pill styles (keeping Explorer's right-edge scrollbar unobstructed), `.panel` `min-width: 0; overflow: hidden;`, `.motion-panel-resized` overrides, and global `body.is-resizing-col` / `body.is-resizing-row` rules in `src/styles/app.css`.
- Verification: `npm.cmd test` **170/170 passed** (23/23 files); `npm.cmd run build` **PASS** (2.98 s, 0 errors); live browser QA at `http://127.0.0.1:5199` (viewport `862×722`) **PASS** (0 console errors; verified left/right/bottom drag resizing, empty & selected Inspector, FK shrinking to `111 px`, IK/Pick & Place expanding past old caps to `321 px`/`351 px`, double-click resets, reload persistence, and settled WebGL canvas sync). Note: at narrow viewport widths (`862 px`) with both sidebars widened simultaneously, viewport corner HUD bars (`Iso` / `Z-up · 50 mm grid`) can crowd each other.

## 2027-01-02 — Multi-Cube Obstacle Generator & High-Reliability Fast PoE Motion Planner
- Evaluated external planners: no clean browser-ready npm/WASM drop-in exists for OMPL/CHOMP/BIT* on custom SolidWorks kinematics (MoveIt2/OMPL requires a Python/ROS backend, `three-pathfinding` is NavMesh-only). Fixed the 7 root algorithmic bottlenecks locally in TypeScript instead while preserving the zero-backend stack rule.
- Extended `src/core/types/index.ts` (`id`/`name` on `ObstacleCubeConfig`, `ObstacleCubeItem`, `ObstacleGeneratorPreset`, `'slalom_overtake'` strategy).
- Created `src/core/kinematics/FastPoEFk.ts` (`createFastPoEFk`, `evaluateFastPoEFk`, `evaluateFastArmClearance`, `fastOutputToMotors`, `fastMotorsToOutput`, O(1) `solveFastJ4ForGroundPitch`): zero-allocation scalar Rodrigues PoE FK matching `computeForwardKinematics` within `< 0.1 mm`.
- Upgraded `src/core/trajectory/ObstacleAvoidance.ts`: multi-obstacle clearance & detour helpers, `slalom_overtake` multi-cube weaving, smart non-overlapping cube spawner (`createSmartObstacleCube`), and `generateObstaclePresetCubes('slalom' | 'gate' | 'wall' | 'random_3')` with outward `outerSign` offset so `gate` and `wall` stay clear of `rev_C` Home `upper_arm`.
- Upgraded `src/core/trajectory/MotionPlanningEngine.ts`: multi-obstacle `32×32×26` 3D Voxel A\* and multi-goal 2,000-iteration `planBiRrtConnect4D` (`FastPoEFk`, `stepRad = 16°`, widened `J1 ± π`, no false C-space singularity rejections, and OMPL-style 3-stage simplifier).
- Upgraded `src/core/trajectory/PickPlacePlanner.ts`: `obstacles[]` support, `solveClearGoalPoses` wrist-pitch sweep + `J1 ± 2π` continuous wraps, high-altitude 3D A\* tolerance, offending cube name diagnostics, and removed false C-space singularity rejections in `validateJointInterpolationLeg`.
- Updated `src/core/config/ConfigurationManager.ts` (round-trips `obstacles`, `selectedObstacleId`, `linkCylinderRadiusM` with legacy single-`obstacle` migration) and `src/state/useAppStore.ts` (multi-cube CRUD, presets, shared `linkCylinderRadiusM`, multi-cube reactive mid-playback replanning; removed redundant pre-call in `setPickPlaceObstacle` so mid-playback replanning stays active).
- Upgraded `src/scene/SceneManager.ts` (`Map<string, ObstacleVisualEntry>`, shared unit geometries, yellow-white selected edges vs unselected coral edges, `TransformControls` attach to selected cube, solid-cube raycast click selection) and `src/ui/Viewport3D.tsx` (removed unused local `pickPlaceObstacle` const, wired multi-cube visuals/selection/persistence).
- Upgraded `src/ui/PickPlaceView.tsx` (restored `MAX_LINK_CYLINDER_RADIUS_M` import, `Obstacles (enabled/total)` card with `+ Cube`, `Slalom`, `Gate`, `Random 3`, `Clear`, `Reset`, `Cylinders`, `Move`, `Scale`, cube chip strip with enable/select/delete, selected cube Position/Size/All/Rad + shared `Cyl`, and empty state) and added `.pp-obs-*` styles in `src/styles/app.css`.
- Added `src/core/kinematics/FastPoEFk.test.ts` (4/4 across `rev_A`/`rev_B`/`rev_C` + J4 lock parity) and expanded `MotionPlanningEngine.test.ts` (6/6: `slalom`/`gate`/`wall` presets + 15-scenario randomized multi-cube stress test in 1,295 ms / ~86 ms avg), `ObstacleAvoidance.test.ts` (6/6), `ConfigurationManager.test.ts` (5/5), and `useAppStore.test.ts` (38/38).
- Verification: `npm.cmd test` **178/178 passed** (24/24 files, 10.76 s); `npm.cmd run build` **PASS** (2.22 s, 0 errors); live browser QA at `http://127.0.0.1:5199` **PASS** (0 console errors; verified `Obstacles (1/1)` `Diag Overtake · +8.8 mm`, `+ Cube` `2/2` `Over Overtake · +5.2 mm`, `Slalom` `Over Overtake · +7.3 mm`, `Gate` `Over Overtake · +10.6 mm`, `Random 3` `Over Overtake · +8.9 mm`, chip selection & `Move`/`Scale` gizmos, `Rad`/`Cyl` live update & `Total clearance`, `Play`/`Stop`, `Clear`/`Reset`, reload persistence of `2/2` cubes, and final `Slalom` `Over Overtake · +1.7 mm` screenshot); `Test-Path .git` = `False`; `CAD/Step Files/` = `61`.
- Minor QA polish notes: transient top-right toast temporarily overlaps `Iso`/`Top` camera buttons; `mm` suffix sits tight against spinbutton digits in `Rad`/`Cyl` inputs; automated direct canvas clicks during QA did not switch selection away from `Cube 2` (chip selection worked reliably).

## 2027-01-02 — Mathematical 3D Safe Workspace Sphere & Flat Solid Surface Protection
- Extended `src/core/types/index.ts` with `SafeWorkspaceSphere`, `SafePointViolationKind`, `SafePointEvaluation`, and `ArmFloorClearanceResult`.
- Created pure CAD-derived module `src/core/kinematics/SafeWorkspace.ts` (zero 3D sphere mesh rendered; strictly ignores obstacles): computes `floorSurfaceZM` from manifest bounds (`-10.0 mm` underside of `encoder_encclosure` across `rev_A`/`rev_B`/`rev_C`), computes `SafeWorkspaceSphere` (`rev_C`: center `(-0.15, -1.90, 190.75) mm`, `R = 67–406 mm`, `XY ≥ 60 mm`, `TCP Z ≥ 30 mm`, `J3 Z ≥ 50 mm`, `J4 Z ≥ 28 mm`), evaluates points geometrically + kinematically (`evaluatePointInSafeWorkspace` with verified `nearestSafePoint`), checks full-arm floor clearance (`assessArmFloorClearance*`), and clamps joint moves (`clampJointMoveAboveFloor`).
- Enforced flat solid floor protection in `SingularityGuard.ts` (explicit branch, Cartesian substeps, 2-DOF, joint-space arc fallback), `MotionPlanningEngine.ts` (`planVoxelAStar3D` `minSafeZ`, `planBiRrtConnect4D` unconditional floor checks), and `PickPlacePlanner.ts` (always builds `fastFk`, fails fast on unsafe Pick/Place ignoring obstacles with phase-labelled warning, checks every leg waypoint & midpoint, elevated Bezier arch retry, final `tcpPathSamples` floor sweep).
- Wired `floorSurfaceZM`, `pickPlaceSafeZoneWarning`, guarded `setPickPointWorld`/`setPlacePointWorld` (`clampToSafe` for gizmo drags, reject + preserve for numeric/programmatic inputs), legacy autosave clamping in `initDefaultIkEndEffector`, and `clampJointMoveAboveFloor` across `setJointMotorAngleRad`, `setJointOutputAngleRad`, `stepSimulation`, and `setPickPlaceLimitPreview` in `src/state/useAppStore.ts`.
- Added solid flat graphite slab (`SolidFloorSurface`, top at `floorSurfaceZM = -10 mm`, `1.4 m × 1.4 m × 0.018 m`, `userData.isFloorSurface = true`), grid placed at `Z + 0.5 mm`, drop lines/obstacle footprints terminating on slab, and live `clampPoint` gizmo clamping in `src/scene/SceneManager.ts` & `src/ui/Viewport3D.tsx` (legend shows `Solid floor -10 mm`; NO 3D sphere mesh rendered).
- Added compact `Safe 3D Range` readout box, per-point `r <mm>` indicators, dismissible safe-zone alert banner, and snap-back `PointInputs` in `src/ui/PickPlaceView.tsx` + precision-graphite styles in `src/styles/app.css`.
- Added `src/core/kinematics/SafeWorkspace.test.ts` (4/4) and extended `SingularityGuard.test.ts` (7/7), `PickPlacePlanner.test.ts` (15/15 — updated two `+90°` straight-up wrist test points from `Z=80 mm` to `Z=120 mm` because `servo_holder` genuinely dipped below the solid floor at `Z=80 mm`), and `useAppStore.test.ts` (39/39).
- Verification: `npm.cmd test` **185/185 passed** (25/25 files); `npm.cmd run build` **PASS** (2.45 s, 0 errors); live browser QA at `http://127.0.0.1:5201` **PASS** (0 console errors; verified flat solid slab with zero 3D sphere, `Safe 3D Range` `R 67–406 mm` / `TCP Z ≥ 30 mm` / `XY ≥ 60 mm`, `Pick X = 600` & `Pick Z = 10` rejection + snap-back + warning banner, `Pick Z = 50` acceptance + `Valid · 11.92s` playback + stop, and FK `J2 = 95°` clamped at `32.9°` with `Stopped at flat solid surface` warning); `Test-Path .git` = `False`; `CAD/Step Files/` = `61`.
