# CAD Import Guide

> Last updated: 2026-12-28. Details of rev A assets: [CAD_Inventory.md](./CAD_Inventory.md).

## 1. Source preservation rules
- Keep `CAD/SW file/` (Pack and Go `.SLDASM` / `.SLDPRT`) and `CAD/Step Files/` (STEP AP214 export, rev A) strictly **read-only**.
- Never move, rename, overwrite, or place build artifacts inside `CAD/`.
- Record baseline SHA256 hashes in `04_DOCUMENTATION/CAD_hashes_<rev>.sha256` before converting.
- When exporting a new CAD revision, place it in a separate revision folder (never overwrite rev A).

## 2. rev A SolidWorks STEP export settings (verified)
| Setting | Observed / Recommended |
|---|---|
| Format | STEP AP214 (`SwSTEP 2.0`, SolidWorks 2025) |
| Export assembly components as separate STEP files | Enabled (produces 5 assembly STEP files + 30 part STEP files) |
| Units | mm (`SI_UNIT (.MILLI., .METRE.)`) |
| Colours / appearances | Included (`COLOUR_RGB`, 1–23 per part) |
| Named reference coordinate systems | **Not exported** by AP214 (all placement names are `'NONE'`) |

## 3. Phase 2 conversion pipeline (implemented)
Because `occt-import-js` does not resolve external STEP file references automatically, [convert-step.mjs](../02_APPLICATION/scripts/convert-step.mjs) (run via `npm.cmd run convert-cad` in `02_APPLICATION/`) performs:

1. Parses the 5 assembly STEP files (`DigitalTwinCurrent Assembly.STEP`, `DigitalTwinBase Assembly.STEP`, `DigitalTwinFull.STEP`, `DigitalTwinShoulder Assembly.STEP`, `DigitalTwinShoulder Gear.STEP`) with whitespace-insensitive filename resolution (SolidWorks collapses double spaces inside `DOCUMENT_FILE` refs) to extract:
   - `PRODUCT` names / `SHAPE_REPRESENTATION` names
   - `NEXT_ASSEMBLY_USAGE_OCCURRENCE` parent → child edges (sorted deterministically by NAUO number)
   - `ITEM_DEFINED_TRANSFORMATION` (`AXIS2_PLACEMENT_3D` pair) → `M_child_to_parent = T(ax1) · inv(T(ax2))`
   - External `DOCUMENT_FILE` references
2. Tessellates each of the 30 unique part STEP files once using `occt-import-js` (`linearDeflectionType: 'bounding_box_ratio'`, `linearDeflection: 0.0025`, `angularDeflection: 0.35`, `linearUnit: 'millimeter'`), reading face colours where supplied.
3. Builds a single GLB with `@gltf-transform/core`:
   - Nested named nodes mirroring the real assembly tree (38 nodes total: 5 assemblies + 33 part instances)
   - Shared glTF `Mesh` objects for the 3 repeated bearing files (`6703`, `68052RS`, `68072RS`)
   - Converts units mm → m and rotates SW Y-up → World Z-up (`Rx(+90°)`), offsetting the centre of the underside of `DigitalTwinbottomPlate` to World `(0, 0, 0)`
4. Writes `02_APPLICATION/public/models/current_assembly/rev_A/model.glb` (**20.67 MB**) and `manifest.json` containing `assetId`, `revision`, `sourceUnits`, `sourceHashes` (35 files), `worldAlignment` bounds, and `nodes[]` with stable instance-path IDs, names, part file, parent ID, and imported 4×4 matrix.
5. Runs strict self-verification assertions (exact counts 38/33/30, `bottomPlate` aligned within `0.5 mm`, compact total bounding box). Fails loudly on any missing reference or tessellation failure.

> Note: The converter currently emits unindexed triangles (300,584 unique triangles → 20.67 MB GLB) and saw 1 color group per part from `occt-import-js`. Both can be tuned later if smaller file size or richer per-face bearing/motor colours are wanted.

## 4. Revision compatibility & adding future CAD (Phase 5)
`convert-step.mjs` supports CLI flags for multi-revision and multi-assembly expansion without overwriting old revisions:

```powershell
# Show all options
node scripts/convert-step.mjs --help

# Convert a new revision (e.g. rev_B with J3/J4 links added)
node scripts/convert-step.mjs --input "D:\DIgital Twin\CAD\Step Files Rev B" --root "DigitalTwinCurrent Assembly.STEP" --asset-id current_assembly --rev rev_B

# Convert a standalone sub-assembly (anchored to its own bottom centre)
node scripts/convert-step.mjs --root "DigitalTwinElbow Assembly.STEP" --asset-id elbow_assembly --rev rev_A
```

Rules enforced by the script and app:
- Refuses to overwrite an existing `<assetId>/<rev>/manifest.json` unless `--force` is passed.
- Automatically updates `02_APPLICATION/public/models/catalog.json` while keeping all earlier revisions intact.
- Saved configurations embed `assetId`, `revision`, and `sourceHashes`. When switching revisions in **Configs… → Switch Revision** (or importing a JSON config), the app diffs revision IDs, missing/new node IDs, and modified STEP SHA256 hashes, then prompts **Apply Partial (Keep Matching)** vs **Cancel** — never discarding user data silently.
