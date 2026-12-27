import * as THREE from 'three';
import { getDrivingJointIds } from '../kinematics/InverseKinematicsSolver';
import {
  computeForwardKinematics,
  computePostFkWorldMatrix,
} from '../kinematics/KinematicsEngine';
import { defaultTransmissionModel } from '../transmission/TransmissionModel';
import type {
  CollisionContact,
  CollisionReport,
  ComponentPlacement,
  JointDef,
  JointId,
  LocalTransform,
  PartLocalBounds,
  TransmissionDef,
} from '../types';

export const EMPTY_COLLISION_REPORT: CollisionReport = {
  hasCollision: false,
  contacts: [],
  collidingComponentIds: [],
  checkedPairCount: 0,
};

export interface WorldObb {
  center: THREE.Vector3;
  half: THREE.Vector3;
  axes: [THREE.Vector3, THREE.Vector3, THREE.Vector3];
  radius: number;
}

export interface CollisionBaseline {
  allowedPairs: Set<string>;
  restBelowGroundIds: Set<string>;
}

export interface DetectCollisionsParams {
  placements: Record<string, ComponentPlacement>;
  localBounds: Record<string, PartLocalBounds>;
  joints: Record<JointId, JointDef>;
  transmissions: Record<string, TransmissionDef>;
  allowedPairs: Set<string>;
  restBelowGroundIds?: Set<string>;
  effectiveLocalTransforms?: Record<string, LocalTransform>;
  checkGroundPlane?: boolean;
  groundZ?: number;
  clearanceM?: number;
  penetrationThresholdM?: number;
}

const DEFAULT_PENETRATION_THRESHOLD_M = 0.0005; // 0.5 mm
const REST_ACM_MARGIN_M = 0.0005; // 0.5 mm tolerance for mated interfaces at rest
const SAT_EPS = 1e-6;

export function canonicalPairKey(idA: string, idB: string): string {
  return idA < idB ? `${idA}||${idB}` : `${idB}||${idA}`;
}

export function totalPenetration(report: CollisionReport): number {
  let sum = 0;
  for (const c of report.contacts) sum += c.penetrationM;
  return sum;
}

/**
 * Extracts a node's local-frame bounding box from its Three.js mesh geometry.
 * - `recursive = false`: manifest part nodes (own mesh + direct mesh children)
 * - `recursive = true`: imported extra GLB wrappers (all descendant meshes)
 */
export function extractLocalBoundsForNode(
  obj: THREE.Object3D,
  recursive = false,
): PartLocalBounds | null {
  const unionBox = new THREE.Box3();
  const tempBox = new THREE.Box3();
  const tempCorner = new THREE.Vector3();

  if (!recursive) {
    const addMesh = (mesh: THREE.Mesh) => {
      if (!mesh.geometry) return;
      if (!mesh.geometry.boundingBox) mesh.geometry.computeBoundingBox();
      const bb = mesh.geometry.boundingBox;
      if (!bb || bb.isEmpty()) return;
      if (mesh === obj) {
        unionBox.union(bb);
      } else {
        mesh.updateMatrix();
        tempBox.copy(bb).applyMatrix4(mesh.matrix);
        unionBox.union(tempBox);
      }
    };
    if (obj instanceof THREE.Mesh) {
      addMesh(obj);
    } else {
      for (const child of obj.children) {
        if (child instanceof THREE.Mesh) addMesh(child);
      }
    }
  } else {
    obj.updateMatrixWorld(true);
    const invRoot = obj.matrixWorld.clone().invert();
    const relMat = new THREE.Matrix4();
    obj.traverse((child) => {
      if (!(child instanceof THREE.Mesh) || !child.geometry) return;
      if (!child.geometry.boundingBox) child.geometry.computeBoundingBox();
      const bb = child.geometry.boundingBox;
      if (!bb || bb.isEmpty()) return;
      relMat.multiplyMatrices(invRoot, child.matrixWorld);
      const xs = [bb.min.x, bb.max.x];
      const ys = [bb.min.y, bb.max.y];
      const zs = [bb.min.z, bb.max.z];
      for (const x of xs) {
        for (const y of ys) {
          for (const z of zs) {
            tempCorner.set(x, y, z).applyMatrix4(relMat);
            unionBox.expandByPoint(tempCorner);
          }
        }
      }
    });
  }

  if (unionBox.isEmpty()) return null;
  const center = new THREE.Vector3();
  const size = new THREE.Vector3();
  unionBox.getCenter(center);
  unionBox.getSize(size);
  if (
    !Number.isFinite(center.x) ||
    !Number.isFinite(center.y) ||
    !Number.isFinite(center.z) ||
    !Number.isFinite(size.x) ||
    !Number.isFinite(size.y) ||
    !Number.isFinite(size.z)
  ) {
    return null;
  }

  return {
    center: [center.x, center.y, center.z],
    halfExtents: [size.x * 0.5, size.y * 0.5, size.z * 0.5],
  };
}

function isPlacementHierarchyVisible(
  id: string,
  placements: Record<string, ComponentPlacement>,
): boolean {
  const visited = new Set<string>();
  let curr: string | null = id;
  while (curr !== null) {
    if (visited.has(curr)) return false;
    visited.add(curr);
    const node: ComponentPlacement | undefined = placements[curr];
    if (!node) return false;
    if (!node.visible) return false;
    curr = node.parentId;
  }
  return true;
}

/**
 * Groups components into rigid kinematic links based on their driving joint chain.
 * Parts with identical signatures move rigidly together and never self-collide.
 */
export function computeLinkSignatureMap(
  placements: Record<string, ComponentPlacement>,
  joints: Record<JointId, JointDef>,
  transmissions: Record<string, TransmissionDef>,
): Record<string, string> {
  const map: Record<string, string> = {};
  for (const id of Object.keys(placements)) {
    const driving = getDrivingJointIds(id, placements, joints, transmissions);
    if (driving.length > 0) {
      map[id] = driving.join('+');
    } else if (placements[id].sourceType === 'imported_extra') {
      map[id] = `EXTRA:${id}`;
    } else {
      map[id] = 'BASE';
    }
  }
  return map;
}

function buildWorldObb(bounds: PartLocalBounds, worldMat: THREE.Matrix4): WorldObb {
  const center = new THREE.Vector3(
    bounds.center[0],
    bounds.center[1],
    bounds.center[2],
  ).applyMatrix4(worldMat);

  const ax0 = new THREE.Vector3();
  const ax1 = new THREE.Vector3();
  const ax2 = new THREE.Vector3();
  worldMat.extractBasis(ax0, ax1, ax2);
  ax0.normalize();
  ax1.normalize();
  ax2.normalize();

  const half = new THREE.Vector3(
    bounds.halfExtents[0],
    bounds.halfExtents[1],
    bounds.halfExtents[2],
  );
  const radius = half.length();

  return { center, half, axes: [ax0, ax1, ax2], radius };
}

function computeObbMinZ(obb: WorldObb): number {
  return (
    obb.center.z -
    (Math.abs(obb.axes[0].z) * obb.half.x +
      Math.abs(obb.axes[1].z) * obb.half.y +
      Math.abs(obb.axes[2].z) * obb.half.z)
  );
}

/**
 * 3D Oriented Bounding Box overlap test using the 15-axis Separating Axis Theorem.
 * Returns positive penetration depth (metres) when overlapping, or `-1` when separated.
 */
export function testObbOverlap(a: WorldObb, b: WorldObb, marginM = 0): number {
  const maxReach = a.radius + b.radius + marginM;
  if (a.center.distanceToSquared(b.center) > maxReach * maxReach) {
    return -1;
  }

  const halfPad = marginM * 0.5;
  const ah = [a.half.x + halfPad, a.half.y + halfPad, a.half.z + halfPad];
  const bh = [b.half.x + halfPad, b.half.y + halfPad, b.half.z + halfPad];

  const tx = b.center.x - a.center.x;
  const ty = b.center.y - a.center.y;
  const tz = b.center.z - a.center.z;

  const tA = [
    tx * a.axes[0].x + ty * a.axes[0].y + tz * a.axes[0].z,
    tx * a.axes[1].x + ty * a.axes[1].y + tz * a.axes[1].z,
    tx * a.axes[2].x + ty * a.axes[2].y + tz * a.axes[2].z,
  ];

  const R: [[number, number, number], [number, number, number], [number, number, number]] = [
    [0, 0, 0],
    [0, 0, 0],
    [0, 0, 0],
  ];
  const AbsR: [[number, number, number], [number, number, number], [number, number, number]] = [
    [0, 0, 0],
    [0, 0, 0],
    [0, 0, 0],
  ];

  for (let i = 0; i < 3; i++) {
    for (let j = 0; j < 3; j++) {
      const dot = a.axes[i].dot(b.axes[j]);
      R[i][j] = dot;
      AbsR[i][j] = Math.abs(dot) + SAT_EPS;
    }
  }

  let minPen = Infinity;

  // 3 face axes of A
  for (let i = 0; i < 3; i++) {
    const ra = ah[i];
    const rb = bh[0] * AbsR[i][0] + bh[1] * AbsR[i][1] + bh[2] * AbsR[i][2];
    const pen = ra + rb - Math.abs(tA[i]);
    if (pen < 0) return -1;
    if (pen < minPen) minPen = pen;
  }

  // 3 face axes of B
  for (let j = 0; j < 3; j++) {
    const ra = ah[0] * AbsR[0][j] + ah[1] * AbsR[1][j] + ah[2] * AbsR[2][j];
    const rb = bh[j];
    const dist = Math.abs(tA[0] * R[0][j] + tA[1] * R[1][j] + tA[2] * R[2][j]);
    const pen = ra + rb - dist;
    if (pen < 0) return -1;
    if (pen < minPen) minPen = pen;
  }

  // 9 edge-edge cross-product axes A_i × B_j
  for (let i = 0; i < 3; i++) {
    for (let j = 0; j < 3; j++) {
      const i1 = (i + 1) % 3;
      const i2 = (i + 2) % 3;
      const j1 = (j + 1) % 3;
      const j2 = (j + 2) % 3;
      const ra = ah[i1] * AbsR[i2][j] + ah[i2] * AbsR[i1][j];
      const rb = bh[j1] * AbsR[i][j2] + bh[j2] * AbsR[i][j1];
      const dist = Math.abs(tA[i2] * R[i1][j] - tA[i1] * R[i2][j]);
      if (dist > ra + rb) return -1;
    }
  }

  return Number.isFinite(minPen) && minPen > 0 ? minPen : 0;
}

/**
 * Builds the automatic rest-pose Allowed Collision Matrix (ACM) and records parts
 * already at/below the Z = 0 floor at rest so bolted/mated gearbox interfaces do not
 * generate false collision alarms.
 */
export function buildCollisionBaseline(
  placements: Record<string, ComponentPlacement>,
  localBounds: Record<string, PartLocalBounds>,
  joints: Record<JointId, JointDef>,
  transmissions: Record<string, TransmissionDef>,
  marginM = REST_ACM_MARGIN_M,
): CollisionBaseline {
  const restPlacements: Record<string, ComponentPlacement> = {};
  for (const [id, p] of Object.entries(placements)) {
    const restT =
      p.sourceType === 'manifest' ? p.importedTransform : p.localTransform;
    restPlacements[id] = {
      ...p,
      localTransform: {
        position: [...restT.position],
        rotation: [...restT.rotation],
      },
    };
  }

  const zeroJoints: Record<JointId, JointDef> = { ...joints };
  for (const jid of ['J1', 'J2', 'J3', 'J4'] as JointId[]) {
    const j = joints[jid];
    const tx = j.transmissionId ? transmissions[j.transmissionId] : undefined;
    if (j.status !== 'unconfigured' && tx && tx.ratio > 0) {
      zeroJoints[jid] = {
        ...j,
        limits: null,
        motorAngleRad: defaultTransmissionModel.invertOutputAngle(0, {
          ratio: tx.ratio,
          direction: j.direction,
          zeroOffsetRad: j.zeroOffset,
        }),
      };
    }
  }

  const fk = computeForwardKinematics(restPlacements, zeroJoints, transmissions);
  const linkSig = computeLinkSignatureMap(restPlacements, zeroJoints, transmissions);

  const items: Array<{ id: string; sig: string; obb: WorldObb }> = [];
  const restBelowGroundIds = new Set<string>();

  for (const id of Object.keys(restPlacements)) {
    const bounds = localBounds[id];
    if (!bounds) continue;
    const worldMat = computePostFkWorldMatrix(id, restPlacements, fk.effectiveLocalTransforms);
    const obb = buildWorldObb(bounds, worldMat);
    items.push({ id, sig: linkSig[id], obb });
    if (computeObbMinZ(obb) < 0.001) {
      restBelowGroundIds.add(id);
    }
  }

  const allowedPairs = new Set<string>();
  for (let i = 0; i < items.length; i++) {
    for (let j = i + 1; j < items.length; j++) {
      if (items[i].sig === items[j].sig) continue;
      if (testObbOverlap(items[i].obb, items[j].obb, marginM) >= 0) {
        allowedPairs.add(canonicalPairKey(items[i].id, items[j].id));
      }
    }
  }

  return { allowedPairs, restBelowGroundIds };
}

/**
 * Checks all visible cross-link part pairs (excluding `allowedPairs`) and optionally
 * moving parts against the world ground plane (`Z = groundZ`).
 */
export function detectCollisions(params: DetectCollisionsParams): CollisionReport {
  const {
    placements,
    localBounds,
    joints,
    transmissions,
    allowedPairs,
    restBelowGroundIds,
    checkGroundPlane = true,
    groundZ = 0,
    clearanceM = 0,
    penetrationThresholdM = DEFAULT_PENETRATION_THRESHOLD_M,
  } = params;

  const effectiveLocalTransforms =
    params.effectiveLocalTransforms ??
    computeForwardKinematics(placements, joints, transmissions).effectiveLocalTransforms;

  const linkSig = computeLinkSignatureMap(placements, joints, transmissions);

  const items: Array<{ id: string; name: string; sig: string; obb: WorldObb }> = [];
  for (const [id, p] of Object.entries(placements)) {
    const bounds = localBounds[id];
    if (!bounds) continue;
    if (!isPlacementHierarchyVisible(id, placements)) continue;
    const worldMat = computePostFkWorldMatrix(id, placements, effectiveLocalTransforms);
    items.push({
      id,
      name: p.name,
      sig: linkSig[id],
      obb: buildWorldObb(bounds, worldMat),
    });
  }

  const contacts: CollisionContact[] = [];
  const collidingSet = new Set<string>();
  let checkedPairCount = 0;

  for (let i = 0; i < items.length; i++) {
    const a = items[i];
    for (let j = i + 1; j < items.length; j++) {
      const b = items[j];
      if (a.sig === b.sig) continue;
      const key = canonicalPairKey(a.id, b.id);
      if (allowedPairs.has(key)) continue;

      checkedPairCount++;
      const pen = testObbOverlap(a.obb, b.obb, clearanceM);
      if (pen > penetrationThresholdM) {
        contacts.push({
          id: key,
          kind: 'part_pair',
          componentAId: a.id,
          componentAName: a.name,
          componentBId: b.id,
          componentBName: b.name,
          penetrationM: pen,
        });
        collidingSet.add(a.id);
        collidingSet.add(b.id);
      }
    }

    if (
      checkGroundPlane &&
      a.sig !== 'BASE' &&
      !a.sig.startsWith('EXTRA:') &&
      !(restBelowGroundIds?.has(a.id))
    ) {
      const minZ = computeObbMinZ(a.obb);
      const limitZ = groundZ + clearanceM;
      const pen = limitZ - minZ;
      if (pen > penetrationThresholdM) {
        contacts.push({
          id: `${a.id}||GROUND`,
          kind: 'ground',
          componentAId: a.id,
          componentAName: a.name,
          componentBId: null,
          componentBName: 'Ground Plane (Z=0)',
          penetrationM: pen,
        });
        collidingSet.add(a.id);
      }
    }
  }

  contacts.sort((x, y) => y.penetrationM - x.penetrationM);

  return {
    hasCollision: contacts.length > 0,
    contacts,
    collidingComponentIds: Array.from(collidingSet),
    checkedPairCount,
  };
}
