import * as THREE from 'three';
import {
  composeLocalMatrix,
  computeWorldMatrix,
  decomposeToLocalTransform,
} from '../assembly/transforms';
import {
  defaultTransmissionModel,
  type ITransmissionModel,
} from '../transmission/TransmissionModel';
import type {
  ComponentPlacement,
  EndEffectorConfig,
  JointDef,
  JointId,
  JointWorldAxis,
  LocalTransform,
  Quat,
  TransmissionDef,
  Vec3,
} from '../types';

export const JOINT_ORDER: JointId[] = ['J1', 'J2', 'J3', 'J4'];

export interface JointComputedState {
  jointId: JointId;
  configured: boolean;
  ratio: number | null;
  outputAngleRad: number;
  outputVelocityRadPerSec: number;
  clampedToLimit: 'min' | 'max' | null;
}

export interface ForwardKinematicsResult {
  jointStates: Record<JointId, JointComputedState>;
  effectiveLocalTransforms: Record<string, LocalTransform>;
  jointWorldAxes: JointWorldAxis[];
}

function normalizeVec3(v: Vec3): Vec3 | null {
  const len = Math.hypot(v[0], v[1], v[2]);
  if (!Number.isFinite(len) || len < 1e-8) return null;
  return [v[0] / len, v[1] / len, v[2] / len];
}

export function isJointConfigured(
  joint: JointDef,
  transmissions: Record<string, TransmissionDef>,
): boolean {
  if (joint.status === 'unconfigured') return false;
  if (!joint.parentComponentId || !joint.childComponentId) return false;
  if (!joint.axis || !normalizeVec3(joint.axis)) return false;
  const tx = joint.transmissionId ? transmissions[joint.transmissionId] : undefined;
  return Boolean(tx && Number.isFinite(tx.ratio) && tx.ratio > 0);
}

export function computeJointOutput(
  joint: JointDef,
  transmissions: Record<string, TransmissionDef>,
  model: ITransmissionModel = defaultTransmissionModel,
): JointComputedState {
  const tx = joint.transmissionId ? transmissions[joint.transmissionId] : undefined;
  const configured = isJointConfigured(joint, transmissions);

  if (!configured || !tx) {
    return {
      jointId: joint.id,
      configured: false,
      ratio: tx ? tx.ratio : null,
      outputAngleRad: 0,
      outputVelocityRadPerSec: 0,
      clampedToLimit: null,
    };
  }

  const raw = model.apply({
    motorAngleRad: joint.motorAngleRad,
    motorVelocityRadPerSec: joint.motorVelocityRadPerSec,
    ratio: tx.ratio,
    direction: joint.direction,
    zeroOffsetRad: joint.zeroOffset,
  });

  let outputAngleRad = raw.outputAngleRad;
  let clampedToLimit: 'min' | 'max' | null = null;

  if (joint.limits != null) {
    if (outputAngleRad < joint.limits.min) {
      outputAngleRad = joint.limits.min;
      clampedToLimit = 'min';
    } else if (outputAngleRad > joint.limits.max) {
      outputAngleRad = joint.limits.max;
      clampedToLimit = 'max';
    }
  }

  return {
    jointId: joint.id,
    configured: true,
    ratio: tx.ratio,
    outputAngleRad,
    outputVelocityRadPerSec: raw.outputVelocityRadPerSec,
    clampedToLimit,
  };
}

function buildPivotMatrix(originPos: Vec3, unitAxis: Vec3, angleRad: number): THREE.Matrix4 {
  const tPos = new THREE.Matrix4().makeTranslation(originPos[0], originPos[1], originPos[2]);
  const tNeg = new THREE.Matrix4().makeTranslation(-originPos[0], -originPos[1], -originPos[2]);
  const rot = new THREE.Matrix4().makeRotationAxis(
    new THREE.Vector3(unitAxis[0], unitAxis[1], unitAxis[2]),
    angleRad,
  );
  return tPos.multiply(rot).multiply(tNeg);
}

export function computePostFkWorldMatrix(
  id: string,
  placements: Record<string, ComponentPlacement>,
  effectiveLocalTransforms: Record<string, LocalTransform>,
): THREE.Matrix4 {
  const chain: Array<{ id: string; transform: LocalTransform }> = [];
  const visited = new Set<string>();
  let curr: string | null = id;
  while (curr !== null) {
    if (visited.has(curr)) break;
    visited.add(curr);
    const p: ComponentPlacement | undefined = placements[curr];
    if (!p) break;
    chain.push({
      id: curr,
      transform: effectiveLocalTransforms[curr] ?? p.localTransform,
    });
    curr = p.parentId;
  }
  const world = new THREE.Matrix4().identity();
  for (let i = chain.length - 1; i >= 0; i--) {
    world.multiply(composeLocalMatrix(chain[i].transform));
  }
  return world;
}

export function computeEndEffectorWorldPose(
  placements: Record<string, ComponentPlacement>,
  effectiveLocalTransforms: Record<string, LocalTransform>,
  endEffector: EndEffectorConfig | null,
): { position: Vec3; rotation: Quat } | null {
  if (!endEffector || !placements[endEffector.componentId]) return null;
  const worldMat = computePostFkWorldMatrix(
    endEffector.componentId,
    placements,
    effectiveLocalTransforms,
  );
  const pos = new THREE.Vector3(
    endEffector.localOffset[0],
    endEffector.localOffset[1],
    endEffector.localOffset[2],
  ).applyMatrix4(worldMat);
  const quat = new THREE.Quaternion().setFromRotationMatrix(worldMat).normalize();
  return {
    position: [pos.x, pos.y, pos.z],
    rotation: [quat.x, quat.y, quat.z, quat.w],
  };
}

export function computeForwardKinematics(
  placements: Record<string, ComponentPlacement>,
  joints: Record<JointId, JointDef>,
  transmissions: Record<string, TransmissionDef>,
  model: ITransmissionModel = defaultTransmissionModel,
): ForwardKinematicsResult {
  const effectiveLocalTransforms: Record<string, LocalTransform> = {};
  const jointStates = {} as Record<JointId, JointComputedState>;

  for (const jid of JOINT_ORDER) {
    const joint = joints[jid];
    const state = computeJointOutput(joint, transmissions, model);
    jointStates[jid] = state;

    if (!state.configured || !joint.parentComponentId || !joint.childComponentId || !joint.axis) {
      continue;
    }
    const parentId = joint.parentComponentId;
    if (!placements[parentId]) continue;

    const unitAxis = normalizeVec3(joint.axis);
    if (!unitAxis) continue;

    const originPos: Vec3 = joint.origin?.position ?? [0, 0, 0];
    const pivotMat = buildPivotMatrix(originPos, unitAxis, state.outputAngleRad);
    const parentPostFkWorld = computePostFkWorldMatrix(
      parentId,
      placements,
      effectiveLocalTransforms,
    );

    const rawDrivenSet = new Set<string>([
      joint.childComponentId,
      ...(joint.additionalDrivenIds ?? []),
    ]);

    // Filter to maximal roots so an assembly and its descendant are never double-rotated
    const drivenIds: string[] = [];
    for (const candidateId of rawDrivenSet) {
      if (!placements[candidateId]) continue;
      let hasDrivenAncestor = false;
      const visited = new Set<string>([candidateId]);
      let curr: string | null = placements[candidateId].parentId;
      while (curr !== null && !visited.has(curr)) {
        visited.add(curr);
        if (rawDrivenSet.has(curr)) {
          hasDrivenAncestor = true;
          break;
        }
        curr = placements[curr]?.parentId ?? null;
      }
      if (!hasDrivenAncestor) {
        drivenIds.push(candidateId);
      }
    }

    // Snapshot pre-joint direct-parent post-FK world inverses before mutating effectiveLocalTransforms
    const directParentWorldInvs = new Map<string, THREE.Matrix4>();
    for (const drivenId of drivenIds) {
      const directParentId = placements[drivenId].parentId;
      const inv =
        directParentId && placements[directParentId]
          ? computePostFkWorldMatrix(directParentId, placements, effectiveLocalTransforms).invert()
          : new THREE.Matrix4().identity();
      directParentWorldInvs.set(drivenId, inv);
    }

    for (const drivenId of drivenIds) {
      const drivenPlacement = placements[drivenId];
      const directParentPostFkWorldInv = directParentWorldInvs.get(drivenId)!;

      // Transform from joint parent frame P (post-FK) into driven node's direct parent frame p(c) (post-FK)
      const mToDirectParent = new THREE.Matrix4().multiplyMatrices(
        directParentPostFkWorldInv,
        parentPostFkWorld,
      );
      const mToDirectParentInv = mToDirectParent.clone().invert();

      const curLocal = effectiveLocalTransforms[drivenId] ?? drivenPlacement.localTransform;
      const curLocalMat = composeLocalMatrix(curLocal);

      const newLocalMat = new THREE.Matrix4()
        .multiplyMatrices(mToDirectParent, pivotMat)
        .multiply(mToDirectParentInv)
        .multiply(curLocalMat);

      effectiveLocalTransforms[drivenId] = decomposeToLocalTransform(newLocalMat);
    }
  }

  // Compute live world-space joint axes after FK (so J2's axis turns with J1)
  const jointWorldAxes: JointWorldAxis[] = [];
  for (const jid of JOINT_ORDER) {
    const joint = joints[jid];
    if (
      !jointStates[jid].configured ||
      !joint.parentComponentId ||
      !joint.axis ||
      !placements[joint.parentComponentId]
    ) {
      continue;
    }
    const unitAxis = normalizeVec3(joint.axis);
    if (!unitAxis) continue;

    const parentWorld = computePostFkWorldMatrix(
      joint.parentComponentId,
      placements,
      effectiveLocalTransforms,
    );
    const originPos = joint.origin?.position ?? [0, 0, 0];
    const originWorld = new THREE.Vector3(originPos[0], originPos[1], originPos[2]).applyMatrix4(
      parentWorld,
    );
    const axisWorld = new THREE.Vector3(unitAxis[0], unitAxis[1], unitAxis[2])
      .transformDirection(parentWorld)
      .normalize();

    jointWorldAxes.push({
      jointId: jid,
      originWorld: [originWorld.x, originWorld.y, originWorld.z],
      axisWorld: [axisWorld.x, axisWorld.y, axisWorld.z],
      status: joint.status,
    });
  }

  return { jointStates, effectiveLocalTransforms, jointWorldAxes };
}

/**
 * Derive a joint's origin & axis (expressed in `parentId` frame) from a reference
 * component's imported/current pose and one of its local axes.
 */
export function computeAxisFromComponent(
  parentId: string,
  sourceNodeId: string,
  localAxis: Vec3,
  placements: Record<string, ComponentPlacement>,
): { origin: LocalTransform; axis: Vec3 } | null {
  if (!placements[parentId] || !placements[sourceNodeId]) return null;
  const normLocal = normalizeVec3(localAxis);
  if (!normLocal) return null;

  const mParentInv = computeWorldMatrix(parentId, placements).invert();
  const mSource = computeWorldMatrix(sourceNodeId, placements);
  const mRel = new THREE.Matrix4().multiplyMatrices(mParentInv, mSource);
  const pos = new THREE.Vector3().setFromMatrixPosition(mRel);
  const axis = new THREE.Vector3(normLocal[0], normLocal[1], normLocal[2])
    .transformDirection(mRel)
    .normalize();

  return {
    origin: {
      position: [pos.x, pos.y, pos.z],
      rotation: [0, 0, 0, 1],
    },
    axis: [axis.x, axis.y, axis.z],
  };
}

const REV_B_LINK2_ROOTS = [
  'current_assembly/j_3_motor',
  'current_assembly/j_3_motor_assembly',
  'current_assembly/j_3_gt_2_20_t',
  'current_assembly/j_3_gt_2_40_t',
  'current_assembly/j_3_gear',
];

const REV_B_LINK3_ROOTS = [
  'current_assembly/j_3_2020_mount',
  'current_assembly/j_3_2020',
];

const REV_B_WRIST_ROOTS = [
  'current_assembly/wrist_mount',
  'current_assembly/wrist_servo_cover',
  'current_assembly/6000_zz',
  'current_assembly/6000_zz_inner',
  'current_assembly/servo_horn',
];

const REV_C_J4_OUTPUT_ROOTS = [
  'current_assembly/gripper_holder',
];

function round6(n: number): number {
  const r = Math.round(n * 1e6) / 1e6;
  return r === 0 ? 0 : r;
}

function roundVec6(v: Vec3): Vec3 {
  return [round6(v[0]), round6(v[1]), round6(v[2])];
}

/**
 * Returns CAD-derived default transmissions for J3/J4 when their parts are present.
 * Marked `verified: false` until confirmed by the user.
 */
export function createCadDefaultTransmissions(
  placements: Record<string, ComponentPlacement>,
): Record<string, TransmissionDef> {
  const result: Record<string, TransmissionDef> = {};

  const hasJ3 =
    placements['current_assembly/j_3_gear'] &&
    placements['current_assembly/j_3_gear/j_3_output_carrier'] &&
    placements['current_assembly/j_3_2020_mount'] &&
    placements['current_assembly/j_3_2020'];

  if (hasJ3) {
    result.TX_ELBOW = {
      id: 'TX_ELBOW',
      name: 'Elbow GT2 + Cycloidal (22:1, CAD-derived)',
      ratio: 22,
      verified: false,
    };
  }

  const hasJ4 =
    placements['current_assembly/wrist_mount/mg_996_r_v_2'] &&
    placements['current_assembly/servo_horn'];

  if (hasJ4) {
    result.TX_WRIST = {
      id: 'TX_WRIST',
      name: 'Wrist MG996R Direct (1:1, CAD-derived)',
      ratio: 1,
      verified: false,
    };
  }

  return result;
}

/**
 * Dynamically derives default joint definitions (origins, axes, and full kinematic
 * sibling chains) directly from the loaded assembly placements via `computeAxisFromComponent`:
 *  - J1 (Base, 11:1, continuous): drives shoulder_assembly + base output_carrier + rev_B downstream
 *  - J2 (Shoulder, 22:1, continuous): drives 2020_mount_new + 2020 + output_carrier_shoulder + rev_B downstream
 *  - J3 (Elbow, 22:1 CAD-derived, continuous): drives j_3_2020_mount + j_3_output_carrier + j_3_2020 + wrist
 *  - J4 (Wrist, 1:1 CAD-derived, continuous): drives servo_horn
 * All start `provisional` until the user visually confirms motion in the browser.
 */
export function createDefaultJointsForAssembly(
  placements: Record<string, ComponentPlacement>,
): Partial<Record<JointId, JointDef>> {
  const result: Partial<Record<JointId, JointDef>> = {};

  const existingLink2 = REV_B_LINK2_ROOTS.filter((id) => Boolean(placements[id]));
  const existingLink3 = REV_B_LINK3_ROOTS.filter((id) => Boolean(placements[id]));
  const existingWrist = REV_B_WRIST_ROOTS.filter((id) => Boolean(placements[id]));
  const existingJ4Output = REV_C_J4_OUTPUT_ROOTS.filter((id) => Boolean(placements[id]));

  const hasJ1 =
    placements['current_assembly/base_assembly'] &&
    placements['current_assembly/shoulder_assembly'] &&
    placements['current_assembly/base_assembly/full/output_carrier'];

  if (hasJ1) {
    const derived = computeAxisFromComponent(
      'current_assembly/base_assembly',
      'current_assembly/base_assembly/full/output_carrier',
      [0, 1, 0],
      placements,
    );
    if (derived) {
      result.J1 = {
        id: 'J1',
        name: 'Base',
        status: 'provisional',
        parentComponentId: 'current_assembly/base_assembly',
        childComponentId: 'current_assembly/shoulder_assembly',
        additionalDrivenIds: [
          'current_assembly/base_assembly/full/output_carrier',
          ...existingLink2,
          ...existingLink3,
          ...existingWrist,
          ...existingJ4Output,
        ],
        origin: { position: roundVec6(derived.origin.position), rotation: [0, 0, 0, 1] },
        axis: roundVec6(derived.axis),
        limits: null,
        zeroOffset: 0,
        direction: 1,
        transmissionId: 'TX_BASE',
        motorAngleRad: 0,
        motorVelocityRadPerSec: Math.PI / 2,
      };
    }
  }

  const hasJ2 =
    placements['current_assembly/shoulder_assembly'] &&
    placements['current_assembly/shoulder_assembly/2020_mount_new'] &&
    placements['current_assembly/shoulder_assembly/2020'] &&
    placements['current_assembly/shoulder_assembly/shoulder_gear/output_carrier_shoulder'];

  if (hasJ2) {
    const derived = computeAxisFromComponent(
      'current_assembly/shoulder_assembly',
      'current_assembly/shoulder_assembly/shoulder_gear/output_carrier_shoulder',
      [0, 1, 0],
      placements,
    );
    if (derived) {
      result.J2 = {
        id: 'J2',
        name: 'Shoulder',
        status: 'provisional',
        parentComponentId: 'current_assembly/shoulder_assembly',
        childComponentId: 'current_assembly/shoulder_assembly/2020_mount_new',
        additionalDrivenIds: [
          'current_assembly/shoulder_assembly/2020',
          'current_assembly/shoulder_assembly/shoulder_gear/output_carrier_shoulder',
          ...existingLink2,
          ...existingLink3,
          ...existingWrist,
          ...existingJ4Output,
        ],
        origin: { position: roundVec6(derived.origin.position), rotation: [0, 0, 0, 1] },
        axis: roundVec6(derived.axis),
        limits: null,
        zeroOffset: 0,
        direction: 1,
        transmissionId: 'TX_SHOULDER',
        motorAngleRad: 0,
        motorVelocityRadPerSec: Math.PI / 2,
      };
    }
  }

  const hasJ3 =
    placements['current_assembly/j_3_gear'] &&
    placements['current_assembly/j_3_gear/j_3_output_carrier'] &&
    placements['current_assembly/j_3_2020_mount'] &&
    placements['current_assembly/j_3_2020'];

  if (hasJ3) {
    const derived = computeAxisFromComponent(
      'current_assembly/j_3_gear',
      'current_assembly/j_3_gear/j_3_output_carrier',
      [0, -1, 0],
      placements,
    );
    if (derived) {
      result.J3 = {
        id: 'J3',
        name: 'Elbow',
        status: 'provisional',
        parentComponentId: 'current_assembly/j_3_gear',
        childComponentId: 'current_assembly/j_3_2020_mount',
        additionalDrivenIds: [
          'current_assembly/j_3_gear/j_3_output_carrier',
          'current_assembly/j_3_2020',
          ...existingWrist,
          ...existingJ4Output,
        ],
        origin: { position: roundVec6(derived.origin.position), rotation: [0, 0, 0, 1] },
        axis: roundVec6(derived.axis),
        limits: null,
        zeroOffset: 0,
        direction: 1,
        transmissionId: 'TX_ELBOW',
        motorAngleRad: 0,
        motorVelocityRadPerSec: Math.PI / 2,
      };
    }
  }

  const hasJ4 =
    placements['current_assembly/wrist_mount/mg_996_r_v_2'] &&
    placements['current_assembly/servo_horn'];

  if (hasJ4) {
    const derived = computeAxisFromComponent(
      'current_assembly/wrist_mount/mg_996_r_v_2',
      'current_assembly/servo_horn',
      [0, 0, 1],
      placements,
    );
    if (derived) {
      result.J4 = {
        id: 'J4',
        name: 'Wrist',
        status: 'provisional',
        parentComponentId: 'current_assembly/wrist_mount/mg_996_r_v_2',
        childComponentId: 'current_assembly/servo_horn',
        additionalDrivenIds: [...existingJ4Output],
        origin: { position: roundVec6(derived.origin.position), rotation: [0, 0, 0, 1] },
        axis: roundVec6(derived.axis),
        limits: null,
        zeroOffset: 0,
        direction: 1,
        transmissionId: 'TX_WRIST',
        motorAngleRad: 0,
        motorVelocityRadPerSec: Math.PI / 4,
      };
    }
  }

  return result;
}

export const createRevADefaultJoints = createDefaultJointsForAssembly;
