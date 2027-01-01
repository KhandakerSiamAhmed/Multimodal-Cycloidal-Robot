import * as THREE from 'three';
import {
  computeForwardKinematics,
  computePostFkWorldMatrix,
  isJointConfigured,
} from './KinematicsEngine';
import {
  defaultTransmissionModel,
  type ITransmissionModel,
} from '../transmission/TransmissionModel';
import type {
  ComponentPlacement,
  JointDef,
  JointId,
  TransmissionDef,
  Vec3,
} from '../types';

export interface J4OrientationFrame {
  p1: THREE.Vector3;
  a1: THREE.Vector3;
  nHat: THREE.Vector3;
  e1: THREE.Vector3;
  e2: THREE.Vector3;
  zUpSign: 1 | -1;
  s3: 1 | -1;
  s4: 1 | -1;
  psiBody: number;
}

export interface J4LockSolution {
  motorAngleRad: number;
  outputAngleRad: number;
  achievedGroundPitchRad: number;
  clampedToLimit: 'min' | 'max' | null;
}

const REFERENCE_BODY_AXES: Array<{ id: string; localForward: Vec3 }> = [
  { id: 'current_assembly/gripper_holder/gripper_holder_l', localForward: [0, 1, 0] },
  { id: 'current_assembly/gripper_holder/gripper_mg_996_r', localForward: [0, 0, 1] },
  { id: 'current_assembly/servo_horn', localForward: [-1, 0, 0] },
];

export function wrapPi(angle: number): number {
  return Math.atan2(Math.sin(angle), Math.cos(angle));
}

function unwrapNear(angle: number, reference: number): number {
  return reference + wrapPi(angle - reference);
}

export function elevToPlanarPhi(
  elevRad: number,
  side: 'front' | 'back',
  zUpSign: 1 | -1,
): number {
  return side === 'front' ? zUpSign * elevRad : Math.PI - zUpSign * elevRad;
}

export function planarPhiToElev(
  phi: number,
  side: 'front' | 'back',
  zUpSign: 1 | -1,
): number {
  return side === 'front' ? wrapPi(zUpSign * phi) : wrapPi(zUpSign * (Math.PI - phi));
}

function vec3ToThree(v: Vec3): THREE.Vector3 {
  return new THREE.Vector3(v[0], v[1], v[2]);
}

/**
 * Extracts the pitch-plane reference frame and longitudinal J4 body angle `psiBody`
 * directly from live CAD world transforms at output angles `(0, 0, 0, 0)`.
 *
 * Returns `null` when J1–J4 are not all configured in a perpendicular-yaw /
 * parallel-pitch (`R⊥R∥R∥R`) chain.
 */
export function extractJ4OrientationFrame(
  placements: Record<string, ComponentPlacement>,
  joints: Record<JointId, JointDef>,
  transmissions: Record<string, TransmissionDef>,
  model: ITransmissionModel = defaultTransmissionModel,
): J4OrientationFrame | null {
  const j1 = joints.J1;
  const j2 = joints.J2;
  const j3 = joints.J3;
  const j4 = joints.J4;
  if (
    !isJointConfigured(j1, transmissions) ||
    !isJointConfigured(j2, transmissions) ||
    !isJointConfigured(j3, transmissions) ||
    !isJointConfigured(j4, transmissions)
  ) {
    return null;
  }

  const tx1 = transmissions[j1.transmissionId!];
  const tx2 = transmissions[j2.transmissionId!];
  const tx3 = transmissions[j3.transmissionId!];
  const tx4 = transmissions[j4.transmissionId!];

  const zeroJoints: Record<JointId, JointDef> = {
    ...joints,
    J1: {
      ...j1,
      limits: null,
      motorAngleRad: model.invertOutputAngle(0, {
        ratio: tx1.ratio,
        direction: j1.direction,
        zeroOffsetRad: j1.zeroOffset,
      }),
    },
    J2: {
      ...j2,
      limits: null,
      motorAngleRad: model.invertOutputAngle(0, {
        ratio: tx2.ratio,
        direction: j2.direction,
        zeroOffsetRad: j2.zeroOffset,
      }),
    },
    J3: {
      ...j3,
      limits: null,
      motorAngleRad: model.invertOutputAngle(0, {
        ratio: tx3.ratio,
        direction: j3.direction,
        zeroOffsetRad: j3.zeroOffset,
      }),
    },
    J4: {
      ...j4,
      limits: null,
      motorAngleRad: model.invertOutputAngle(0, {
        ratio: tx4.ratio,
        direction: j4.direction,
        zeroOffsetRad: j4.zeroOffset,
      }),
    },
  };

  const fk0 = computeForwardKinematics(placements, zeroJoints, transmissions, model);
  const ax1 = fk0.jointWorldAxes.find((a) => a.jointId === 'J1');
  const ax2 = fk0.jointWorldAxes.find((a) => a.jointId === 'J2');
  const ax3 = fk0.jointWorldAxes.find((a) => a.jointId === 'J3');
  const ax4 = fk0.jointWorldAxes.find((a) => a.jointId === 'J4');
  if (!ax1 || !ax2 || !ax3 || !ax4) return null;

  const p1 = vec3ToThree(ax1.originWorld);
  const a1 = vec3ToThree(ax1.axisWorld).normalize();
  const a2 = vec3ToThree(ax2.axisWorld).normalize();
  const a3 = vec3ToThree(ax3.axisWorld).normalize();
  const a4 = vec3ToThree(ax4.axisWorld).normalize();

  // Require yaw ⊥ pitch and J2 ∥ J3 ∥ J4
  if (Math.abs(a1.dot(a2)) >= 0.05) return null;
  if (Math.abs(a2.dot(a3)) <= 0.995) return null;
  if (Math.abs(a2.dot(a4)) <= 0.995) return null;

  const s3: 1 | -1 = a2.dot(a3) >= 0 ? 1 : -1;
  const s4: 1 | -1 = a2.dot(a4) >= 0 ? 1 : -1;

  const zHat = a1.clone();
  const nRaw = a2.clone().addScaledVector(zHat, -a2.dot(zHat));
  if (nRaw.length() < 1e-6) return null;
  const nHat = nRaw.normalize();
  const uHat = new THREE.Vector3().crossVectors(nHat, zHat).normalize();
  const e1 = uHat.clone();
  const e2 = new THREE.Vector3().crossVectors(nHat, uHat).normalize();
  const zUpSign: 1 | -1 = e2.dot(zHat) >= 0 ? 1 : -1;

  // Pick the first present J4 longitudinal body reference axis
  let refId: string | null = null;
  let refLocal: Vec3 = [1, 0, 0];
  for (const cand of REFERENCE_BODY_AXES) {
    if (placements[cand.id]) {
      refId = cand.id;
      refLocal = cand.localForward;
      break;
    }
  }
  if (!refId && j4.childComponentId && placements[j4.childComponentId]) {
    refId = j4.childComponentId;
    refLocal = [1, 0, 0];
  }
  if (!refId) return null;

  const refWorldMat = computePostFkWorldMatrix(refId, placements, fk0.effectiveLocalTransforms);
  const refFwd = new THREE.Vector3(refLocal[0], refLocal[1], refLocal[2])
    .transformDirection(refWorldMat)
    .normalize();

  const fx = refFwd.dot(e1);
  const fy = refFwd.dot(e2);
  if (Math.hypot(fx, fy) < 1e-6) return null;

  const psiBody = Math.atan2(fy, fx);

  return {
    p1,
    a1,
    nHat,
    e1,
    e2,
    zUpSign,
    s3,
    s4,
    psiBody,
  };
}

/**
 * Detects whether the arm is currently configured in the `'front'` or `'back'`
 * azimuth half-plane relative to the J1-unrotated pitch-plane basis `e1`.
 * Returns `'front'` when J1–J4 are unconfigured or at CAD Home `(0, 0, 0, 0)`.
 */
export function detectJ4AzimuthSide(
  placements: Record<string, ComponentPlacement>,
  joints: Record<JointId, JointDef>,
  transmissions: Record<string, TransmissionDef>,
  model: ITransmissionModel = defaultTransmissionModel,
): 'front' | 'back' {
  const frame = extractJ4OrientationFrame(placements, joints, transmissions, model);
  if (!frame) return 'front';
  const fk = computeForwardKinematics(placements, joints, transmissions, model);
  const ax1 = fk.jointWorldAxes.find((a) => a.jointId === 'J1');
  const ax2 = fk.jointWorldAxes.find((a) => a.jointId === 'J2');
  const ax3 = fk.jointWorldAxes.find((a) => a.jointId === 'J3');
  const ax4 = fk.jointWorldAxes.find((a) => a.jointId === 'J4');
  if (!ax1 || !ax2) return 'front';
  const p2 = vec3ToThree(ax2.originWorld);
  const pDistal = ax4
    ? vec3ToThree(ax4.originWorld)
    : ax3
      ? vec3ToThree(ax3.originWorld)
      : p2;
  const v = pDistal.sub(p2);
  if (v.lengthSq() < 1e-8) return 'front';
  const t1 = fk.jointStates.J1.outputAngleRad;
  v.applyAxisAngle(frame.a1, -t1);
  return v.dot(frame.e1) < -1e-4 ? 'back' : 'front';
}

/**
 * Computes the live J4 body elevation relative to the ground plane:
 *   0°   = parallel to ground (horizontal outward)
 *  -90°  = perpendicular straight down (-Z)
 *  +90°  = perpendicular straight up (+Z)
 *  ±180° = parallel to ground (facing backward)
 */
export function computeJ4GroundPitchRad(
  placements: Record<string, ComponentPlacement>,
  joints: Record<JointId, JointDef>,
  transmissions: Record<string, TransmissionDef>,
  model: ITransmissionModel = defaultTransmissionModel,
  side: 'front' | 'back' = 'front',
): number | null {
  const frame = extractJ4OrientationFrame(placements, joints, transmissions, model);
  if (!frame) return null;
  const fk = computeForwardKinematics(placements, joints, transmissions, model);
  const t2 = fk.jointStates.J2.outputAngleRad;
  const t3 = fk.jointStates.J3.outputAngleRad;
  const t4 = fk.jointStates.J4.outputAngleRad;
  const phiBody = wrapPi(frame.psiBody + t2 + frame.s3 * t3 + frame.s4 * t4);
  return planarPhiToElev(phiBody, side, frame.zUpSign);
}

/**
 * Computes the exact J4 angle required to lock the J4 body at `targetAngleRad`
 * relative to the ground plane given the current `(J2, J3)` pose.
 */
export function solveJ4ForGroundPitch(
  placements: Record<string, ComponentPlacement>,
  joints: Record<JointId, JointDef>,
  transmissions: Record<string, TransmissionDef>,
  targetAngleRad: number,
  model: ITransmissionModel = defaultTransmissionModel,
  side: 'front' | 'back' = 'front',
): J4LockSolution | null {
  const frame = extractJ4OrientationFrame(placements, joints, transmissions, model);
  if (!frame) return null;

  const j4 = joints.J4;
  const tx4 = j4.transmissionId ? transmissions[j4.transmissionId] : undefined;
  if (!tx4) return null;

  const fk = computeForwardKinematics(placements, joints, transmissions, model);
  const t2 = fk.jointStates.J2.outputAngleRad;
  const t3 = fk.jointStates.J3.outputAngleRad;
  const curT4 = fk.jointStates.J4.outputAngleRad;

  const phiTarget = elevToPlanarPhi(targetAngleRad, side, frame.zUpSign);
  const rawT4 = frame.s4 * (phiTarget - frame.psiBody - t2 - frame.s3 * t3);

  let outputAngleRad: number;
  let clampedToLimit: 'min' | 'max' | null = null;

  if (j4.limits == null) {
    outputAngleRad = unwrapNear(rawT4, curT4);
  } else {
    const base = wrapPi(rawT4);
    const { min, max } = j4.limits;
    const inRange: number[] = [];
    for (const k of [-1, 0, 1]) {
      const cand = base + k * 2 * Math.PI;
      if (cand >= min - 1e-6 && cand <= max + 1e-6) {
        inRange.push(cand);
      }
    }
    if (inRange.length > 0) {
      outputAngleRad = inRange.reduce((best, cand) =>
        Math.abs(cand - curT4) < Math.abs(best - curT4) ? cand : best,
      );
      outputAngleRad = Math.max(min, Math.min(max, outputAngleRad));
    } else {
      const unwrapped = unwrapNear(rawT4, curT4);
      if (unwrapped < min) {
        outputAngleRad = min;
        clampedToLimit = 'min';
      } else {
        outputAngleRad = max;
        clampedToLimit = 'max';
      }
    }
  }

  const motorAngleRad = model.invertOutputAngle(outputAngleRad, {
    ratio: tx4.ratio,
    direction: j4.direction,
    zeroOffsetRad: j4.zeroOffset,
  });

  const achievedPhi = wrapPi(frame.psiBody + t2 + frame.s3 * t3 + frame.s4 * outputAngleRad);
  const achievedGroundPitchRad = planarPhiToElev(achievedPhi, side, frame.zUpSign);

  return {
    motorAngleRad,
    outputAngleRad,
    achievedGroundPitchRad,
    clampedToLimit,
  };
}
