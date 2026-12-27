# CAD Directory (Legacy Reference Only)

The files in this directory (`Body.SLDPRT`, `nema17.SLDASM`, `nema17.STEP`, `shaft.SLDPRT`) are **legacy single-joint NEMA 17 test files** from the initial prototype.

## Where Is the Current 4-DOF Arm CAD?

* **Source SolidWorks 2025 & STEP Archives:** Full `.SLDASM`, `.SLDPRT`, and `.STEP` files for the current Base (J1, 11:1) and Shoulder (J2, 22:1) assemblies are intentionally **kept local outside Git** to avoid bloating the repository with large binary CAD files.
* **Runtime 3D Model (in this repo):** The lean, indexed GLB asset used by Digital Twin v2 lives in [`Digital-Twin/public/models/`](../Digital-Twin/public/models/):
  * `catalog.json` — multi-revision asset index (`current_assembly@rev_A`)
  * `current_assembly/rev_A/model.glb` — indexed geometry (`9.50 MB`, 33 part instances, 30 unique parts)
  * `current_assembly/rev_A/manifest.json` — assembly hierarchy, transforms, and SHA256 hashes of the source STEP files
* **Regenerating or Adding Revisions:** Run `Digital-Twin/scripts/convert-step.mjs` locally against exported STEP AP214 files. See [`Documentation/Digital-Twin/J3_J4_Integration_Guide.md`](../Documentation/Digital-Twin/J3_J4_Integration_Guide.md) for adding future J3/J4 revisions (`rev_B`).