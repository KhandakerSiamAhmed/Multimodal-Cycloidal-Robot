import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import * as THREE from 'three';
import { describe, expect, it } from 'vitest';
import {
  applyPartMaterial,
  classifyPartMaterial,
  MATERIAL_PARAMS,
  type PartMaterialKind,
} from './PartMaterials';

interface ManifestNode {
  id: string;
  partFile: string | null;
}

function loadManifestLeafIds(rev: string): string[] {
  const __dirname = path.dirname(fileURLToPath(import.meta.url));
  const manifestPath = path.resolve(
    __dirname,
    `../../public/models/current_assembly/${rev}/manifest.json`,
  );
  const raw = JSON.parse(fs.readFileSync(manifestPath, 'utf8')) as { nodes: ManifestNode[] };
  return raw.nodes.filter((n) => n.partFile !== null).map((n) => n.id);
}

function makeTriangleMesh(triangles: Array<[number, number, number]>): THREE.Mesh {
  const positions: number[] = [];
  const indices: number[] = [];
  for (let t = 0; t < triangles.length; t++) {
    const [x, y, z] = triangles[t];
    positions.push(x, y, z, x + 0.001, y, z, x, y, z + 0.001);
    indices.push(t * 3, t * 3 + 1, t * 3 + 2);
  }
  const geom = new THREE.BufferGeometry();
  geom.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  geom.setIndex(indices);
  return new THREE.Mesh(geom, new THREE.MeshStandardMaterial({ color: 0xff00ff }));
}

describe('classifyPartMaterial', () => {
  it('classifies every leaf part in rev_B manifest accurately', () => {
    const leaves = loadManifestLeafIds('rev_B');
    expect(leaves.length).toBe(53);

    const expectedByLeaf: Record<string, PartMaterialKind> = {
      // Bearings
      nsk_6907: 'bearing_metal',
      '6703': 'bearing_metal',
      '68052_rs': 'bearing_metal',
      '68072_rs': 'bearing_metal',
      j_3_6703: 'bearing_metal',
      j_3_68052_rs: 'bearing_metal',
      j_3_68072_rs: 'bearing_metal',
      '6000_zz': 'bearing_metal',
      '6000_zz_inner': 'bearing_metal',
      // 2020 extrusions
      '2020': 'extrusion_carbon_black',
      j_3_2020: 'extrusion_carbon_black',
      // Combined motors
      motor_assembly: 'motor_nema_combined',
      j_3_motor_assembly: 'motor_nema_combined',
      mg_996_r_v_2: 'motor_mg996r',
      // Separate base NEMA 17 parts
      bottom_plate: 'motor_nema_cap',
      top_plate: 'motor_nema_cap',
      mid_body: 'motor_nema_stator',
      shaft: 'motor_shaft_steel',
      jst_connector: 'motor_jst_connector',
      // Machined aluminum pulleys & coupler
      gt_2_20_t: 'aluminum_hardware',
      gt_2_40_t_shoulder: 'aluminum_hardware',
      j_3_gt_2_20_t: 'aluminum_hardware',
      j_3_gt_2_40_t: 'aluminum_hardware',
      coupler: 'aluminum_hardware',
    };

    for (const id of leaves) {
      const leaf = id.split('/').pop()!;
      const expected = expectedByLeaf[leaf] ?? 'printed_white';
      expect(classifyPartMaterial(id), `node ${id}`).toBe(expected);
    }

    // Explicitly check tricky look-alike names
    expect(classifyPartMaterial('current_assembly/j_3_motor')).toBe('printed_white');
    expect(classifyPartMaterial('current_assembly/shoulder_assembly/2020_mount_new')).toBe('printed_white');
    expect(classifyPartMaterial('current_assembly/j_3_2020_mount')).toBe('printed_white');
    expect(classifyPartMaterial('current_assembly/base_assembly/full/eccentric_shaft')).toBe('printed_white');
    expect(classifyPartMaterial('current_assembly/servo_horn')).toBe('printed_white');
    expect(classifyPartMaterial('current_assembly/wrist_mount/servo_holder')).toBe('printed_white');
  });

  it('classifies every leaf part in rev_C manifest accurately including J4 gripper parts', () => {
    const leaves = loadManifestLeafIds('rev_C');
    expect(leaves.length).toBe(56);

    const expectedByLeaf: Record<string, PartMaterialKind> = {
      nsk_6907: 'bearing_metal',
      '6703': 'bearing_metal',
      '68052_rs': 'bearing_metal',
      '68072_rs': 'bearing_metal',
      j_3_6703: 'bearing_metal',
      j_3_68052_rs: 'bearing_metal',
      j_3_68072_rs: 'bearing_metal',
      '6000_zz': 'bearing_metal',
      '6000_zz_inner': 'bearing_metal',
      '2020': 'extrusion_carbon_black',
      j_3_2020: 'extrusion_carbon_black',
      motor_assembly: 'motor_nema_combined',
      j_3_motor_assembly: 'motor_nema_combined',
      mg_996_r_v_2: 'motor_mg996r',
      gripper_mg_996_r: 'motor_mg996r',
      bottom_plate: 'motor_nema_cap',
      top_plate: 'motor_nema_cap',
      mid_body: 'motor_nema_stator',
      shaft: 'motor_shaft_steel',
      jst_connector: 'motor_jst_connector',
      gt_2_20_t: 'aluminum_hardware',
      gt_2_40_t_shoulder: 'aluminum_hardware',
      j_3_gt_2_20_t: 'aluminum_hardware',
      j_3_gt_2_40_t: 'aluminum_hardware',
      coupler: 'aluminum_hardware',
    };

    for (const id of leaves) {
      const leaf = id.split('/').pop()!;
      const expected = expectedByLeaf[leaf] ?? 'printed_white';
      expect(classifyPartMaterial(id), `node ${id}`).toBe(expected);
    }

    expect(classifyPartMaterial('current_assembly/gripper_holder/gripper_holder_l')).toBe('printed_white');
    expect(classifyPartMaterial('current_assembly/gripper_holder/gripper_holder_r')).toBe('printed_white');
    expect(classifyPartMaterial('current_assembly/gripper_holder/gripper_mg_996_r')).toBe('motor_mg996r');
  });

  it('classifies every leaf part in rev_A manifest accurately', () => {
    const leaves = loadManifestLeafIds('rev_A');
    expect(leaves.length).toBe(33);

    for (const id of leaves) {
      const leaf = id.split('/').pop()!;
      if (/(6703|68052|68072|6907|nsk)/i.test(leaf)) {
        expect(classifyPartMaterial(id)).toBe('bearing_metal');
      } else if (leaf === '2020') {
        expect(classifyPartMaterial(id)).toBe('extrusion_carbon_black');
      } else if (leaf === 'motor_assembly') {
        expect(classifyPartMaterial(id)).toBe('motor_nema_combined');
      }
    }
  });
});

describe('applyPartMaterial', () => {
  it('assigns single PBR material for white printed, bearing metal, and carbon-black extrusion parts', () => {
    const printed = makeTriangleMesh([[0, 0, 0]]);
    applyPartMaterial(printed, 'current_assembly/servo_horn');
    expect(Array.isArray(printed.material)).toBe(false);
    const pMat = printed.material as THREE.MeshStandardMaterial;
    expect(pMat.color.getHex()).toBe(MATERIAL_PARAMS.printed_white.color);
    expect(pMat.metalness).toBe(MATERIAL_PARAMS.printed_white.metalness);

    const bearing = makeTriangleMesh([[0, 0, 0]]);
    applyPartMaterial(bearing, 'current_assembly/6000_zz');
    const bMat = bearing.material as THREE.MeshStandardMaterial;
    expect(bMat.color.getHex()).toBe(MATERIAL_PARAMS.bearing_metal.color);
    expect(bMat.metalness).toBe(MATERIAL_PARAMS.bearing_metal.metalness);

    const ext = makeTriangleMesh([[0, 0, 0]]);
    applyPartMaterial(ext, 'current_assembly/j_3_2020');
    const eMat = ext.material as THREE.MeshStandardMaterial;
    expect(eMat.color.getHex()).toBe(MATERIAL_PARAMS.extrusion_carbon_black.color);
    expect(eMat.metalness).toBe(MATERIAL_PARAMS.extrusion_carbon_black.metalness);
  });

  it('splits combined NEMA 17 motor into shaft, aluminum caps, black stator, and rear encoder cap groups', () => {
    // Tip at y = 0.075 (maxY), distances from tip: 0.005 (shaft), 0.030 (front cap), 0.045 (stator), 0.060 (rear cap), 0.070 (encoder cap)
    const mesh = makeTriangleMesh([
      [0, 0.075, 0], // dist 0.000 -> shaft
      [0, 0.045, 0], // dist 0.030 -> front cap
      [0, 0.030, 0], // dist 0.045 -> stator
      [0, 0.015, 0], // dist 0.060 -> rear cap
      [0, 0.005, 0], // dist 0.070 -> printed encoder cap
    ]);
    const origGeom = mesh.geometry;
    applyPartMaterial(mesh, 'current_assembly/j_3_motor_assembly');

    expect(mesh.geometry).not.toBe(origGeom);
    expect(Array.isArray(mesh.material)).toBe(true);
    const mats = mesh.material as THREE.MeshStandardMaterial[];
    expect(mats.length).toBe(4);
    expect(mats.map((m) => m.color.getHex())).toEqual([
      MATERIAL_PARAMS.motor_shaft_steel.color,
      MATERIAL_PARAMS.motor_nema_cap.color,
      MATERIAL_PARAMS.motor_nema_stator.color,
      MATERIAL_PARAMS.printed_white.color,
    ]);
    expect(mesh.geometry.groups.length).toBe(4);
    const totalCount = mesh.geometry.groups.reduce((acc, g) => acc + g.count, 0);
    expect(totalCount).toBe(15);
  });

  it('splits MG996R servo into brass output spline and matte black body groups', () => {
    // Top at z = 0.015 -> triangle at z = 0.014 (dist 0.001, brass spline) and z = 0.000 (dist 0.015, black body)
    const mesh = makeTriangleMesh([
      [0, 0, 0.014],
      [0, 0, 0.0],
    ]);
    applyPartMaterial(mesh, 'current_assembly/wrist_mount/mg_996_r_v_2');

    expect(Array.isArray(mesh.material)).toBe(true);
    const mats = mesh.material as THREE.MeshStandardMaterial[];
    expect(mats.length).toBe(2);
    expect(mats.map((m) => m.color.getHex())).toEqual([
      MATERIAL_PARAMS.servo_brass_spline.color,
      MATERIAL_PARAMS.servo_body.color,
    ]);
    expect(mesh.geometry.groups.length).toBe(2);
  });
});
