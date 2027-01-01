import * as THREE from 'three';

export type PartMaterialKind =
  | 'printed_white'
  | 'extrusion_carbon_black'
  | 'bearing_metal'
  | 'aluminum_hardware'
  | 'motor_nema_cap'
  | 'motor_nema_stator'
  | 'motor_shaft_steel'
  | 'motor_jst_connector'
  | 'motor_nema_combined'
  | 'motor_mg996r';

interface MaterialParams {
  color: number;
  metalness: number;
  roughness: number;
}

export const MATERIAL_PARAMS: Record<
  Exclude<PartMaterialKind, 'motor_nema_combined' | 'motor_mg996r'> | 'servo_body' | 'servo_brass_spline',
  MaterialParams
> = {
  printed_white: { color: 0xe6e9ee, metalness: 0.02, roughness: 0.54 },
  extrusion_carbon_black: { color: 0x1b1d22, metalness: 0.42, roughness: 0.38 },
  bearing_metal: { color: 0xcfd6de, metalness: 0.88, roughness: 0.22 },
  aluminum_hardware: { color: 0xc8cfd8, metalness: 0.82, roughness: 0.28 },
  motor_nema_cap: { color: 0xc5cbd3, metalness: 0.78, roughness: 0.32 },
  motor_nema_stator: { color: 0x1c1e22, metalness: 0.28, roughness: 0.62 },
  motor_shaft_steel: { color: 0xd8dee6, metalness: 0.90, roughness: 0.18 },
  motor_jst_connector: { color: 0xeceae2, metalness: 0.0, roughness: 0.56 },
  servo_body: { color: 0x1d2025, metalness: 0.08, roughness: 0.50 },
  servo_brass_spline: { color: 0xc9ae6b, metalness: 0.85, roughness: 0.28 },
};

function makeStandardMaterial(params: MaterialParams): THREE.MeshStandardMaterial {
  return new THREE.MeshStandardMaterial({
    color: params.color,
    metalness: params.metalness,
    roughness: params.roughness,
  });
}

function disposeExistingMaterials(material: THREE.Material | THREE.Material[] | undefined): void {
  if (!material) return;
  if (Array.isArray(material)) {
    for (const m of material) m?.dispose();
  } else {
    material.dispose();
  }
}

export function classifyPartMaterial(nodeId: string): PartMaterialKind {
  const leaf = (nodeId.split('/').pop() ?? nodeId).toLowerCase();

  // 1. Bearings
  if (/(6703|68052|68072|6907|6000|nsk|bearing)/i.test(leaf)) {
    return 'bearing_metal';
  }

  // 2. 2020 extrusions (excluding 3D-printed 2020 mounts)
  if (/2020/i.test(leaf) && !/mount/i.test(leaf)) {
    return 'extrusion_carbon_black';
  }

  // 3. Combined NEMA 17 motor assemblies (do NOT match bare `j_3_motor` bracket)
  if (/motor_assembly$/i.test(leaf)) {
    return 'motor_nema_combined';
  }

  // 4. MG996R wrist servo
  if (/mg_?996/i.test(leaf)) {
    return 'motor_mg996r';
  }

  // 5. Separate Base NEMA 17 components
  if (leaf === 'bottom_plate' || leaf === 'top_plate') {
    return 'motor_nema_cap';
  }
  if (leaf === 'mid_body') {
    return 'motor_nema_stator';
  }
  if (leaf === 'shaft') {
    return 'motor_shaft_steel';
  }
  if (leaf === 'jst_connector') {
    return 'motor_jst_connector';
  }

  // 6. Machined aluminum pulleys & shaft coupler
  if (/(gt_?2|coupler)/i.test(leaf)) {
    return 'aluminum_hardware';
  }

  // 7. Everything else: 3D-printed white parts
  return 'printed_white';
}

function splitGeometryByCentroid(
  mesh: THREE.Mesh,
  axis: 'x' | 'y' | 'z',
  bucketSpecs: MaterialParams[],
  pickBucket: (distFromMax: number) => number,
): void {
  const sourceGeom = mesh.geometry;
  const geom = sourceGeom.clone();
  const posAttr = geom.getAttribute('position');
  if (!posAttr || posAttr.count === 0) {
    geom.dispose();
    return;
  }

  if (!geom.boundingBox) {
    geom.computeBoundingBox();
  }
  const bbox = geom.boundingBox;
  const maxVal = bbox ? bbox.max[axis] : 0;

  const axisIdx = axis === 'x' ? 0 : axis === 'y' ? 1 : 2;
  const srcIndex = geom.getIndex();
  const triCount = srcIndex ? Math.floor(srcIndex.count / 3) : Math.floor(posAttr.count / 3);

  const buckets: number[][] = bucketSpecs.map(() => []);
  const getCoord = (vertIdx: number): number => {
    if (axisIdx === 0) return posAttr.getX(vertIdx);
    if (axisIdx === 1) return posAttr.getY(vertIdx);
    return posAttr.getZ(vertIdx);
  };

  for (let t = 0; t < triCount; t++) {
    const i0 = srcIndex ? srcIndex.getX(t * 3) : t * 3;
    const i1 = srcIndex ? srcIndex.getX(t * 3 + 1) : t * 3 + 1;
    const i2 = srcIndex ? srcIndex.getX(t * 3 + 2) : t * 3 + 2;
    const centroid = (getCoord(i0) + getCoord(i1) + getCoord(i2)) / 3;
    const distFromMax = maxVal - centroid;
    const bIdx = Math.max(0, Math.min(buckets.length - 1, pickBucket(distFromMax)));
    buckets[bIdx].push(i0, i1, i2);
  }

  const totalIndices = triCount * 3;
  const useUint32 = posAttr.count > 65535;
  const packedIndices = useUint32 ? new Uint32Array(totalIndices) : new Uint16Array(totalIndices);

  geom.clearGroups();
  const materials: THREE.MeshStandardMaterial[] = [];
  let cursor = 0;

  for (let b = 0; b < buckets.length; b++) {
    const list = buckets[b];
    if (list.length === 0) continue;
    for (let k = 0; k < list.length; k++) {
      packedIndices[cursor + k] = list[k];
    }
    const matIdx = materials.length;
    materials.push(makeStandardMaterial(bucketSpecs[b]));
    geom.addGroup(cursor, list.length, matIdx);
    cursor += list.length;
  }

  geom.setIndex(new THREE.BufferAttribute(packedIndices, 1));
  disposeExistingMaterials(mesh.material);
  mesh.geometry = geom;
  mesh.material = materials.length === 1 ? materials[0] : materials;
}

export function applyPartMaterial(mesh: THREE.Mesh, nodeId: string): void {
  const kind = classifyPartMaterial(nodeId);

  if (kind === 'motor_nema_combined') {
    splitGeometryByCentroid(
      mesh,
      'y',
      [
        MATERIAL_PARAMS.motor_shaft_steel,
        MATERIAL_PARAMS.motor_nema_cap,
        MATERIAL_PARAMS.motor_nema_stator,
        MATERIAL_PARAMS.printed_white,
      ],
      (distFromTip) => {
        if (distFromTip < 0.0245) return 0; // Steel shaft
        if (distFromTip < 0.0347) return 1; // Front brushed aluminum end-bell
        if (distFromTip < 0.0566) return 2; // Matte black laminated stator stack
        if (distFromTip < 0.0650) return 1; // Rear brushed aluminum end-bell
        return 3; // Rear 3D-printed encoder cap (present on J3 motor assembly)
      },
    );
    return;
  }

  if (kind === 'motor_mg996r') {
    splitGeometryByCentroid(
      mesh,
      'z',
      [MATERIAL_PARAMS.servo_brass_spline, MATERIAL_PARAMS.servo_body],
      (distFromTop) => (distFromTop < 0.005 ? 0 : 1),
    );
    return;
  }

  disposeExistingMaterials(mesh.material);
  mesh.material = makeStandardMaterial(MATERIAL_PARAMS[kind]);
}
