# Architecture

> Last updated: 2026-12-28 (Phase 1 shell). Rules: `../AGENT.md`. Roadmap: `../IMPLEMENTATION_PLAN.md`.

## 1. Layering
Dependencies flow strictly downward:

```text
ui/ (React)   scene/ (Three.js)
        \       /
     state/ (Zustand)
        /       \
core/ (pure TS)  cad/ (GLB + manifest loader)
        \
hardware/ (HardwareInterface type only — unimplemented)
```

- `core/` has **no** React or Three.js-scene dependencies so kinematics, transmissions, transforms, and config serialization stay pure and unit-testable.
- `scene/` hosts a plain Three.js `SceneManager` (no react-three-fiber). React only mounts its container element and pushes state updates.
- `state/` (`useAppStore`) is the single source of truth shared by UI and scene.
- `hardware/` defines `HardwareInterface` only so future ESP32/WebSocket/encoder/PID code can plug in later without touching the simulator.

## 2. `02_APPLICATION/src/` module map
| Folder | Responsibility | Phase |
|---|---|---|
| `core/types/` | Shared types for layers 1–4, config schema, camera/view presets | 1 (done) |
| `core/assembly/` | Tree helpers, reparenting, fixed/revolute relationship checks | 3 |
| `core/kinematics/` | Pure joint → transform FK helpers | 4 |
| `core/transmission/` | Pure black-box model (`θ_out = s·θ_motor/R + θ₀`) behind an interface | 4 |
| `core/simulation/` | Motor simulator (time step, start/stop, velocity/position mode) | 4 |
| `core/config/` | Schema-versioned JSON save/load/validate/migrate vs manifest | 3 |
| `cad/` | Manifest + GLB loader, missing-asset error reporting | 2 |
| `scene/` | `SceneManager` (Z-up cameras, OrbitControls, grid, axes, presets); later selection & TransformControls | 1 (shell done) |
| `state/` | Zustand store (`useAppStore`) | 1 (shell done) |
| `ui/` | `Toolbar`, `AssemblyExplorer`, `Viewport3D`, `PropertiesPanel`, `MotionPanel` | 1 (shell done) |
| `hardware/` | Type-only `HardwareInterface` | 1 (stub done) |
| `styles/` | Dark engineering CSS layout | 1 (done) |

## 3. Four-layer data model
Defined in `src/core/types/index.ts`:

1. **CAD Asset (`CadAssetManifest`, `CadNodeManifest`)** — immutable GLB + manifest metadata (`assetId`, `revision`, `sourceUnits`, `sourceHashes`, `nodes[]`). Never edited by UI or gizmo.
2. **Placement (`ComponentPlacement`)** — `id`, `name`, `parentId`, `assetNodeId`, `localTransform`, `importedTransform`, `visible`, `locked`. Edited by gizmo and numeric inputs.
3. **Relationship (`AssemblyRelationship`)** — `fixed` or `revolute` link (`parentComponentId → childComponentId`) with an `origin` frame expressed in the parent frame.
4. **Simulation Joint (`JointDef`, `TransmissionDef`)** — `J1–J4` slots referencing a transmission (`TX_BASE` 11:1, `TX_SHOULDER` 22:1; J3/J4 unconfigured), `axis`, optional `limits`, `zeroOffset`, `direction`, and `status: 'unconfigured' | 'provisional' | 'verified'`.

Editing visual placement (Layer 2) never mutates or discards relationships (Layer 3) or joint definitions (Layer 4). Revolute joint kinematics insert a pivot node between parent and child:

```text
parent → joint.origin → rotate(joint.axis, θ_out) → child placement
```

Only downstream components move when a joint rotates.

## 4. Configuration persistence (Phase 3 plan)
- Browser `localStorage` autosave + explicit JSON export/import stored under `03_CONFIGURATIONS/saved_states/`.
- Schema includes `schemaVersion: 1` and asset references (`assetId@revision`).
- On load, saved component IDs are diffed against the active manifest so missing/changed parts trigger a warning instead of silent deletion.
