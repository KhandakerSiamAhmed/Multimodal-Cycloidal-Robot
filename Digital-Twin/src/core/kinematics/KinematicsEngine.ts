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
    const parentBaseWorld = computeWorldMatrix(parentId, placements);

    const drivenSet = new Set<string>([
      joint.childComponentId,
      ...(joint.additionalDrivenIds ?? []),
    ]);

    for (const drivenId of drivenSet) {
      const drivenPlacement = placements[drivenId];
      if (!drivenPlacement) continue;

      const directParentId = drivenPlacement.parentId;
      const directParentBaseWorldInv =
        directParentId && placements[directParentId]
          ? computeWorldMatrix(directParentId, placements).invert()
          : new THREE.Matrix4().identity();

      // Transform from joint parent frame P into driven node's direct parent frame p(c)
      const mToDirectParent = new THREE.Matrix4().multiplyMatrices(
        directParentBaseWorldInv,
        parentBaseWorld,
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

/**
 * Default J1 & J2 definitions derived from rev_A STEP geometry and user confirmations:
 *  - J1 (Base, 11:1, continuous): drives shoulder_assembly + base output_carrier
 *  - J2 (Shoulder, 22:1, continuous): drives 2020_mount_new + 2020 + output_carrier_shoulder
 * Both start `provisional` until the user visually confirms motion in the browser.
 */
export function createRevADefaultJoints(
  placements: Record<string, ComponentPlacement>,
): Partial<Record<JointId, JointDef>> {
  const result: Partial<Record<JointId, JointDef>> = {};

  const hasJ1 =
    placements['current_assembly/base_assembly'] &&
    placements['current_assembly/shoulder_assembly'] &&
    placements['current_assembly/base_assembly/full/output_carrier'];

  if (hasJ1) {
    result.J1 = {
      id: 'J1',
      name: 'Base',
      status: 'provisional',
      parentComponentId: 'current_assembly/base_assembly',
      childComponentId: 'current_assembly/shoulder_assembly',
      additionalDrivenIds: ['current_assembly/base_assembly/full/output_carrier'],
      origin: { position: [0.039606, 0.044582, 0.000836], rotation: [0, 0, 0, 1] },
      axis: [0, 1, 0],
      limits: null,
      zeroOffset: 0,
      direction: 1,
      transmissionId: 'TX_BASE',
      motorAngleRad: 0,
      motorVelocityRadPerSec: Math.PI / 2,
    };
  }

  const hasJ2 =
    placements['current_assembly/shoulder_assembly'] &&
    placements['current_assembly/shoulder_assembly/2020_mount_new'] &&
    placements['current_assembly/shoulder_assembly/2020'] &&
    placements['current_assembly/shoulder_assembly/shoulder_gear/output_carrier_shoulder'];

  if (hasJ2) {
    result.J2 = {
      id: 'J2',
      name: 'Shoulder',
      status: 'provisional',
      parentComponentId: 'current_assembly/shoulder_assembly',
      childComponentId: 'current_assembly/shoulder_assembly/2020_mount_new',
      additionalDrivenIds: [
        'current_assembly/shoulder_assembly/2020',
        'current_assembly/shoulder_assembly/shoulder_gear/output_carrier_shoulder',
      ],
      origin: { position: [0.034578, 0.135002, 0.014117], rotation: [0, 0, 0, 1] },
      axis: [0.997073, 0, -0.076454],
      limits: null,
      zeroOffset: 0,
      direction: 1,
      transmissionId: 'TX_SHOULDER',
      motorAngleRad: 0,
      motorVelocityRadPerSec: Math.PI / 2,
    };
  }

  return result;
}
