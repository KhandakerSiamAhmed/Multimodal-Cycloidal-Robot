# J3 & J4 Integration Guide (Phase 6)

> Use this checklist once the **J3** and **J4** SolidWorks designs are ready. Everything in the digital twin (multi-revision converter, catalog, compatibility diffs, 4-DOF Motion Panel, Joint Editor) is already built for this step.

---

## 1. Before You Export — Record These Mechanical Facts

Fill in what you know (leave anything uncertain blank so it stays marked *provisional* or *unconfigured*):

| Detail | J3 | J4 |
|---|---|---|
| Total reduction ratio (`motor : output`, e.g. belt × gearbox) | | |
| Stationary parent component (what the joint bolts to) | | |
| Rotating output part(s) (primary child + any rigid parts moving with it) | | |
| Concentric part for axis picking (shaft, bearing, or output carrier) | | |
| Local rotation axis of that part in SolidWorks (`X`, `Y`, or `Z`) | | |
| Positive direction (`+1` normal or `-1` inverted) | | |
| Angle limits (`min° / max°`), or **continuous** | | |

---

## 2. Export `rev_B` from SolidWorks (Keep `rev_A` Untouched)

1. Make a **Pack and Go** backup of your updated assembly into a **new** folder (e.g. `D:\DIgital Twin\CAD\SW file Rev B\`). Never overwrite `CAD\SW file\`.
2. Open the full arm assembly (`DigitalTwinCurrent Assembly.SLDASM`) in SolidWorks and run **Save As → STEP AP214** into a **new** folder: `D:\DIgital Twin\CAD\Step Files Rev B\`.
3. Use these STEP export settings:
   - Output as: **Solid/Surface geometry**
   - Units: **Millimetres (mm)**
   - **Export face/edge properties:** Enabled
   - **Split periodic faces:** Enabled
   - **Export assembly components as separate STEP files:** Enabled
   - Wireframe / 3D Curves: Disabled
4. *(Optional)* Save a SHA256 hash baseline for `rev_B`:
   ```powershell
   Get-ChildItem "D:\DIgital Twin\CAD\Step Files Rev B" -Filter *.STEP |
     Get-FileHash -Algorithm SHA256 |
     ForEach-Object { "{0}  {1}" -f $_.Hash, $_.Path.Replace('D:\DIgital Twin\','') } |
     Set-Content "D:\DIgital Twin\04_DOCUMENTATION\CAD_hashes_rev_B.sha256"
   ```

---

## 3. Convert `rev_B` to GLB + Manifest

Run in PowerShell from `D:\DIgital Twin\02_APPLICATION`:

```powershell
cd "D:\DIgital Twin\02_APPLICATION"
node scripts/convert-step.mjs --input "D:\DIgital Twin\CAD\Step Files Rev B" --root "DigitalTwinCurrent Assembly.STEP" --asset-id current_assembly --rev rev_B
```

- The script refuses to overwrite old revisions automatically, so `rev_A` stays safe.
- Check the terminal output:
  - No missing STEP file references or tessellation errors.
  - `bottomPlate` underside centre is at World `(0, 0, 0)` (within `0.5 mm`).
  - Total assembly bounding box (in mm) matches your real SolidWorks arm size.
  - `public/models/catalog.json` is automatically updated with `current_assembly@rev_B`.

*(If converting a **standalone** sub-assembly instead of the full arm, change `--root`, `--asset-id`, and `--rev`; it will anchor to the bottom-centre of that sub-assembly.)*

---

## 4. Load `rev_B` in the App Without Losing J1 / J2

1. Start the app (if not already running):
   ```powershell
   cd "D:\DIgital Twin\02_APPLICATION"
   npm.cmd run dev
   ```
2. Open `http://localhost:5173`.
3. Click **`Configs…`** in the toolbar.
4. Under **Active CAD Asset & Revision**, pick **`current_assembly@rev_B`** and click **`Switch Revision`**.
5. The **Compatibility Warning** modal will list revision changes, added J3/J4 parts, any removed parts, and any modified STEP file hashes.
6. Click **`Apply Partial (Keep Matching)`** — your existing **J1 (11:1)**, **J2 (22:1)**, renamed labels, and relationships carry over automatically, and the new J3/J4 parts load at their exact SolidWorks positions.

---

## 5. Configure J3 & J4 in the Joint Editor

In the bottom **Motion Control** panel, click **`Configure`** on **J3** (and then **J4**):

1. **Name & Status:** Enter a name (e.g. `Elbow`, `Wrist`) and start with **`Provisional`**.
2. **Transmission:** Click **`+`** next to the Transmission dropdown, enter the name and total reduction ratio (e.g. `Elbow 15:1`, ratio `15`), and select it.
   - *(New custom ratios default to `unverified` until you confirm them against your final hardware.)*
3. **Parent & Driven Parts:**
   - **Parent Component:** the stationary link/housing the joint mounts to.
   - **Primary Driven Child:** the rotating output link/assembly.
   - **Additional Driven Parts:** check any sibling parts that must rotate rigidly with the output.
   - **Important kinematic chain tip:** To make downstream joints follow upstream motion automatically, either:
     - **Option A (fastest):** In **J2 → Edit**, check the new **J3 & J4 assemblies/parts** under *Additional Driven Parts* (and in **J3 → Edit**, check J4's parts), **or**
     - **Option B (cleanest hierarchy):** In the right-side **Properties** panel, reparent J3's sub-assembly under `DigitalTwin2020` (J2's output extrusion) and J4's sub-assembly under J3's output link. World pose is preserved automatically.
4. **Origin & Axis (Read This Tip!):**
   - Use **Pick Origin & Axis from Component** with a **concentric part** (such as a shaft, bearing, or output carrier) and click `Local X`, `Local Y`, or `Local Z`.
   - **Avoid picking a sub-assembly node** as the origin reference — SolidWorks sub-assembly origins are often offset from the shaft centreline (the issue we saw with J1).
5. **Direction & Limits:**
   - Leave **Enable Angle Limits** unchecked for continuous rotation, or check it and enter the real mechanical `Min°` / `Max°` hard stops.
6. Click **`Save Joint`**.

---

## 6. Validate Full 4-DOF Motion

1. Turn on **`Joint Axes`** in the Motion Control header and confirm all 4 pivot arrows sit cleanly through their shaft centrelines.
2. Test each joint individually with the **`0°–360°` gearbox output slider** (and **`Start / Stop`**):
   - Only downstream parts move; upstream/stationary housings stay still.
   - Output angle matches expected motor angle (`motorDeg = s × ratio × (outputDeg - offset)`).
   - If a joint rotates opposite your intended positive direction, open **`Edit`** and flip **Direction Sign (`s`)** between `+1` and `-1`.
   - Verify hard-stop limits (if enabled) stop the motor and show the warning message.
3. Compare combined multi-joint poses (`J1 + J2 + J3 + J4`) against reference poses in SolidWorks.
4. Switch J3 & J4 status from **`Provisional`** to **`Verified`** once confirmed.
5. Click **`Save`** in the toolbar, then **`Configs… → Export JSON`** and save a backup into `03_CONFIGURATIONS/saved_states/`.

---

## 7. Optional: Continuing With an AI Session Later

When your `rev_B` STEP files are in `CAD/Step Files Rev B/`, open this workspace and paste:

> Read `AGENT.md`, `CONTEXT.md`, and `04_DOCUMENTATION/J3_J4_Integration_Guide.md`. I exported `rev_B` into `CAD/Step Files Rev B/`. Here are J3 and J4's ratios, parent/child parts, axes, and limits: `[paste your table from §1]`. Please convert `rev_B`, update `CONTEXT.md`, and help validate full 4-DOF motion.
