# CAD Directory (Legacy Reference Only)

The files in this directory (`Body.SLDPRT`, `nema17.SLDASM`, `nema17.STEP`, `shaft.SLDPRT`) are **legacy single-joint NEMA 17 test files** from the initial prototype.

## Where Is the Current 4-DOF Arm CAD?

* **Source SolidWorks 2025 & STEP Archives:** Full `.SLDASM`, `.SLDPRT`, and `.STEP` files for the `rev_C` 4-DOF assembly (J1–J4 + gripper holder) are intentionally **kept local outside Git** to avoid bloating the repository with large binary CAD files.
* **Runtime 3D Model (in this repo):** The active indexed GLB asset used by the Digital Twin lives in [`Digital-Twin/public/models/`](../Digital-Twin/public/models/):
  * `catalog.json` — multi-revision asset index (default: `current_assembly@rev_C`)
  * `current_assembly/rev_C/model.glb` — active geometry (`17.20 MB`, 56 part instances, 53 unique parts, 64 nodes)
  * `current_assembly/rev_C/manifest.json` — assembly hierarchy, transforms, and SHA256 hashes of all 61 source STEP files
* **Superseded GLBs & Retained Manifests:** `rev_A/model.glb` (`9.50 MB`) and `rev_B/model.glb` (`16.44 MB`) are excluded from Git to keep the repo lean; their lightweight `manifest.json` files (~58 KB total) remain committed so the Digital Twin unit tests and migration checks pass out of the box.
* **Source Integrity Baseline:** [`Documentation/Digital-Twin/CAD_hashes_rev_C.sha256`](../Documentation/Digital-Twin/CAD_hashes_rev_C.sha256) records the SHA256 checksums for all 61 `rev_C` STEP exports.
* **Regenerating or Adding Revisions:** Run `Digital-Twin/scripts/convert-step.mjs` locally against exported STEP AP214 files. See [`Documentation/Digital-Twin/J3_J4_Integration_Guide.md`](../Documentation/Digital-Twin/J3_J4_Integration_Guide.md).
