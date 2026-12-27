import * as THREE from 'three';
import type { ComponentPlacement, LocalTransform, Quat, Vec3 } from '../types';

const IDENTITY_SCALE = new THREE.Vector3(1, 1, 1);

export function composeLocalMatrix(t: LocalTransform): THREE.Matrix4 {
  const pos = new THREE.Vector3(t.position[0], t.position[1], t.position[2]);
  const quat = new THREE.Quaternion(t.rotation[0], t.rotation[1], t.rotation[2], t.rotation[3]).normalize();
  return new THREE.Matrix4().compose(pos, quat, IDENTITY_SCALE);
}

export function decomposeToLocalTransform(m: THREE.Matrix4): LocalTransform {
  const pos = new THREE.Vector3();
  const quat = new THREE.Quaternion();
  const scale = new THREE.Vector3();
  m.decompose(pos, quat, scale);
  quat.normalize();
  return {
    position: [pos.x, pos.y, pos.z],
    rotation: [quat.x, quat.y, quat.z, quat.w],
  };
}

export function computeWorldMatrix(
  id: string,
  placements: Record<string, ComponentPlacement>,
): THREE.Matrix4 {
  const chain: ComponentPlacement[] = [];
  const visited = new Set<string>();
  let currId: string | null = id;
  while (currId !== null) {
    if (visited.has(currId)) {
      throw new Error(`Cycle detected in component hierarchy at "${currId}".`);
    }
    visited.add(currId);
    const node: ComponentPlacement | undefined = placements[currId];
    if (!node) break;
    chain.push(node);
    currId = node.parentId;
  }
  const world = new THREE.Matrix4().identity();
  for (let i = chain.length - 1; i >= 0; i--) {
    world.multiply(composeLocalMatrix(chain[i].localTransform));
  }
  return world;
}

export function localToWorldTransform(
  id: string,
  placements: Record<string, ComponentPlacement>,
): LocalTransform {
  return decomposeToLocalTransform(computeWorldMatrix(id, placements));
}

export function worldToLocalTransform(
  parentId: string | null,
  worldTransform: LocalTransform,
  placements: Record<string, ComponentPlacement>,
): LocalTransform {
  const worldMat = composeLocalMatrix(worldTransform);
  if (!parentId || !placements[parentId]) {
    return decomposeToLocalTransform(worldMat);
  }
  const parentWorldInv = computeWorldMatrix(parentId, placements).invert();
  const localMat = new THREE.Matrix4().multiplyMatrices(parentWorldInv, worldMat);
  return decomposeToLocalTransform(localMat);
}

export function wouldCreateCycle(
  nodeId: string,
  newParentId: string | null,
  placements: Record<string, ComponentPlacement>,
): boolean {
  if (newParentId === null) return false;
  if (newParentId === nodeId) return true;
  const visited = new Set<string>();
  let curr: string | null = newParentId;
  while (curr !== null) {
    if (curr === nodeId) return true;
    if (visited.has(curr)) return true;
    visited.add(curr);
    curr = placements[curr]?.parentId ?? null;
  }
  return false;
}

export function computeReparentLocalTransform(
  nodeId: string,
  newParentId: string | null,
  placements: Record<string, ComponentPlacement>,
): LocalTransform {
  const currentWorld = localToWorldTransform(nodeId, placements);
  return worldToLocalTransform(newParentId, currentWorld, placements);
}

export function eulerDegToQuat(deg: Vec3): Quat {
  const euler = new THREE.Euler(
    THREE.MathUtils.degToRad(deg[0]),
    THREE.MathUtils.degToRad(deg[1]),
    THREE.MathUtils.degToRad(deg[2]),
    'XYZ',
  );
  const q = new THREE.Quaternion().setFromEuler(euler).normalize();
  return [q.x, q.y, q.z, q.w];
}

export function quatToEulerDeg(q: Quat): Vec3 {
  const quat = new THREE.Quaternion(q[0], q[1], q[2], q[3]).normalize();
  const euler = new THREE.Euler().setFromQuaternion(quat, 'XYZ');
  return [
    THREE.MathUtils.radToDeg(euler.x),
    THREE.MathUtils.radToDeg(euler.y),
    THREE.MathUtils.radToDeg(euler.z),
  ];
}

export function rebuildChildrenMap(placements: Record<string, ComponentPlacement>): {
  rootIds: string[];
  childrenByParent: Record<string, string[]>;
} {
  const rootIds: string[] = [];
  const childrenByParent: Record<string, string[]> = {};
  for (const id of Object.keys(placements)) {
    const p = placements[id];
    if (p.parentId === null || !placements[p.parentId]) {
      rootIds.push(id);
    } else {
      if (!childrenByParent[p.parentId]) childrenByParent[p.parentId] = [];
      childrenByParent[p.parentId].push(id);
    }
  }
  return { rootIds, childrenByParent };
}

export function collectSubtreeIds(
  rootId: string,
  childrenByParent: Record<string, string[]>,
): string[] {
  const result: string[] = [];
  const visited = new Set<string>();
  const visit = (id: string) => {
    if (visited.has(id)) return;
    visited.add(id);
    result.push(id);
    for (const cid of childrenByParent[id] ?? []) visit(cid);
  };
  visit(rootId);
  return result;
}

export function isTransformModified(
  placement: ComponentPlacement,
  posEps = 1e-6,
  rotEps = 1e-5,
): boolean {
  const a = placement.localTransform;
  const b = placement.importedTransform;
  for (let i = 0; i < 3; i++) {
    if (Math.abs(a.position[i] - b.position[i]) > posEps) return true;
  }
  // Handle double-cover quaternion sign equivalence (q === -q)
  const dot =
    a.rotation[0] * b.rotation[0] +
    a.rotation[1] * b.rotation[1] +
    a.rotation[2] * b.rotation[2] +
    a.rotation[3] * b.rotation[3];
  return 1 - Math.min(1, Math.abs(dot)) > rotEps;
}
