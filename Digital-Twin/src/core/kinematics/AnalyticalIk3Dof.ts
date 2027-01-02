import * as THREE from 'three';
import {
  computeEndEffectorWorldPose,
  computeForwardKinematics,
  isJointConfigured,
} from './KinematicsEngine';
import { getDrivingJointIds } from './InverseKinematicsSolver';
import {
  defaultTransmissionModel,
  type ITransmissionModel,
} from '../transmission/TransmissionModel';
import type {
  Analytical3DofGeometry,
  AnalyticalIkBranch,
  ComponentPlacement,
  EndEffectorConfig,
  IkBranchPreference,
  IkSolveResult,
  IkStatus,
  JointDef,
  JointId,
  TransmissionDef,
  Vec3,
} from '../types';

export interface Analytical3DofOptions {
  jointTriple?: [JointId, JointId, JointId];
  branchPreference?: IkBranchPreference;
  preferredBranchKey?: string | null;
  positionToleranceM?: number;
  model?: ITransmissionModel;
}

export interface Analytical3DofParams {
  placements: Record<string, ComponentPlacement>;
  joints: Record<JointId, JointDef>;
  transmissions: Record<string, TransmissionDef>;
  endEffector: EndEffectorConfig;
  targetPositionWorld: Vec3;
  options?: Analytical3DofOptions;
}

interface Extracted3DofInternal {
  summary: Analytical3DofGeometry;
  p1: THREE.Vector3;
  a1: THREE.Vector3;
  p2: THREE.Vector3;
  a2: THREE.Vector3;
  p3: THREE.Vector3;
  a3: THREE.Vector3;
  e0: THREE.Vector3;
  zHat: THREE.Vector3;
  nHat: THREE.Vector3;
  uHat: THREE.Vector3;
  e1: THREE.Vector3;
  e2: THREE.Vector3;
  s3: 1 | -1;
  dLat: number;
  L1: number;
  L2: number;
  psi1: number;
  psi2: number;
  v1x: number;
  v1y: number;
  v2x: number;
  v2y: number;
}

const DEFAULT_TOLERANCE_M = 0.0005; // 0.5 mm
const LIMIT_EPS_RAD = 1e-4;
const DEDUP_ANGLE_RAD = 0.03;
const SINGULAR_ELBOW_RAD = 0.08; // ~4.6° threshold for remembering non-singular elbow side
const AXIAL_DEADZONE_M = 0.005; // 5 mm radius around J1 axis to prevent yaw whipping
const ERROR_BAND_M = 0.0001; // 0.1 mm band for stable tie-breaking
const UNREACHABLE_AZIMUTH_ERR_MARGIN_M = 0.015; // 15 mm band to prevent 178° unreachable yaw flips
const BRANCH_HYSTERESIS_RAD = 0.35; // weighted hysteresis favoring remembered branch near singularities

function weightedSmoothnessCost(
  a: [number, number, number],
  b: [number, number, number],
): number {
  const d0 = Math.atan2(Math.sin(a[0] - b[0]), Math.cos(a[0] - b[0]));
  const d1 = Math.atan2(Math.sin(a[1] - b[1]), Math.cos(a[1] - b[1]));
  const d2 = Math.atan2(Math.sin(a[2] - b[2]), Math.cos(a[2] - b[2]));
  // Proximal inertia weights: keep heavy base yaw & shoulder steady over light elbow
  return Math.hypot(2.0 * d0, 1.5 * d1, 1.0 * d2);
}

function wrapToPi(rad: number): number {
  const m = ((rad + Math.PI) % (2 * Math.PI) + 2 * Math.PI) % (2 * Math.PI);
  return m - Math.PI;
}

function unwrapNear(angle: number, reference: number): number {
  return reference + Math.atan2(Math.sin(angle - reference), Math.cos(angle - reference));
}

function resolveAngleForJoint(rawAngle: number, curAngle: number, joint: JointDef): number {
  if (joint.limits == null) return unwrapNear(rawAngle, curAngle);
  const base = wrapToPi(rawAngle);
  const { min, max } = joint.limits;
  const twoPi = 2 * Math.PI;
  const kMin = Math.floor((min - base) / twoPi) - 1;
  const kMax = Math.ceil((max - base) / twoPi) + 1;

  let bestInRange: number | null = null;
  let bestInRangeDist = Infinity;
  let bestOut = base;
  let bestOutGap = Infinity;
  let bestOutDist = Infinity;

  for (let k = kMin; k <= kMax; k++) {
    const cand = base + k * twoPi;
    const distToCur = Math.abs(cand - curAngle);
    if (cand >= min - 1e-6 && cand <= max + 1e-6) {
      if (distToCur < bestInRangeDist) {
        bestInRange = cand;
        bestInRangeDist = distToCur;
      }
    } else {
      const gap = Math.max(0, min - cand, cand - max);
      if (gap < bestOutGap - 1e-9 || (Math.abs(gap - bestOutGap) <= 1e-9 && distToCur < bestOutDist)) {
        bestOut = cand;
        bestOutGap = gap;
        bestOutDist = distToCur;
      }
    }
  }

  return bestInRange !== null ? bestInRange : bestOut;
}

function clamp(val: number, min: number, max: number): number {
  return Math.max(min, Math.min(max, val));
}

function clampAngle(angle: number, joint: JointDef): number {
  if (joint.limits == null) return angle;
  return clamp(angle, joint.limits.min, joint.limits.max);
}

function isAtLimit(angle: number, joint: JointDef): boolean {
  if (joint.limits == null) return false;
  return (
    angle <= joint.limits.min + LIMIT_EPS_RAD ||
    angle >= joint.limits.max - LIMIT_EPS_RAD
  );
}

function isWithinLimits(angle: number, joint: JointDef): boolean {
  if (joint.limits == null) return true;
  return angle >= joint.limits.min - 1e-6 && angle <= joint.limits.max + 1e-6;
}

function wrappedTripleDist(
  a: [number, number, number],
  b: [number, number, number],
): number {
  const d0 = Math.atan2(Math.sin(a[0] - b[0]), Math.cos(a[0] - b[0]));
  const d1 = Math.atan2(Math.sin(a[1] - b[1]), Math.cos(a[1] - b[1]));
  const d2 = Math.atan2(Math.sin(a[2] - b[2]), Math.cos(a[2] - b[2]));
  return Math.hypot(d0, d1, d2);
}

function dist3(a: Vec3, b: Vec3): number {
  return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

function vec3ToThree(v: Vec3): THREE.Vector3 {
  return new THREE.Vector3(v[0], v[1], v[2]);
}

function extract3DofInternal(
  placements: Record<string, ComponentPlacement>,
  joints: Record<JointId, JointDef>,
  transmissions: Record<string, TransmissionDef>,
  endEffector: EndEffectorConfig,
  jointTriple: [JointId, JointId, JointId] = ['J1', 'J2', 'J3'],
  model: ITransmissionModel = defaultTransmissionModel,
): Extracted3DofInternal | null {
  const [j1Id, j2Id, j3Id] = jointTriple;
  if (!placements[endEffector.componentId]) return null;
  const j1 = joints[j1Id];
  const j2 = joints[j2Id];
  const j3 = joints[j3Id];
  if (
    !isJointConfigured(j1, transmissions) ||
    !isJointConfigured(j2, transmissions) ||
    !isJointConfigured(j3, transmissions)
  ) {
    return null;
  }

  const drivingIds = getDrivingJointIds(
    endEffector.componentId,
    placements,
    joints,
    transmissions,
  );
  if (
    !drivingIds.includes(j1Id) ||
    !drivingIds.includes(j2Id) ||
    !drivingIds.includes(j3Id)
  ) {
    return null;
  }

  const tx1 = transmissions[j1.transmissionId!];
  const tx2 = transmissions[j2.transmissionId!];
  const tx3 = transmissions[j3.transmissionId!];

  // Evaluate live CAD reference pose at output angles (θ1 = 0, θ2 = 0, θ3 = 0),
  // holding any downstream joint (e.g. J4) at its current motor angle so TCP offsets are respected.
  const zeroJoints: Record<JointId, JointDef> = {
    ...joints,
    [j1Id]: {
      ...j1,
      limits: null,
      motorAngleRad: model.invertOutputAngle(0, {
        ratio: tx1.ratio,
        direction: j1.direction,
        zeroOffsetRad: j1.zeroOffset,
      }),
    },
    [j2Id]: {
      ...j2,
      limits: null,
      motorAngleRad: model.invertOutputAngle(0, {
        ratio: tx2.ratio,
        direction: j2.direction,
        zeroOffsetRad: j2.zeroOffset,
      }),
    },
    [j3Id]: {
      ...j3,
      limits: null,
      motorAngleRad: model.invertOutputAngle(0, {
        ratio: tx3.ratio,
        direction: j3.direction,
        zeroOffsetRad: j3.zeroOffset,
      }),
    },
  };

  const fk0 = computeForwardKinematics(placements, zeroJoints, transmissions, model);
  const ax1 = fk0.jointWorldAxes.find((a) => a.jointId === j1Id);
  const ax2 = fk0.jointWorldAxes.find((a) => a.jointId === j2Id);
  const ax3 = fk0.jointWorldAxes.find((a) => a.jointId === j3Id);
  const pose0 = computeEndEffectorWorldPose(
    placements,
    fk0.effectiveLocalTransforms,
    endEffector,
  );
  if (!ax1 || !ax2 || !ax3 || !pose0) return null;

  const p1 = vec3ToThree(ax1.originWorld);
  const a1 = vec3ToThree(ax1.axisWorld).normalize();
  const p2 = vec3ToThree(ax2.originWorld);
  const a2 = vec3ToThree(ax2.axisWorld).normalize();
  const p3 = vec3ToThree(ax3.originWorld);
  const a3 = vec3ToThree(ax3.axisWorld).normalize();
  const e0 = vec3ToThree(pose0.position);

  // Geometric eligibility: yaw perpendicular to pitch, shoulder & elbow pitch parallel
  if (Math.abs(a1.dot(a2)) >= 0.05) return null;
  if (Math.abs(a2.dot(a3)) <= 0.995) return null;
  const s3: 1 | -1 = a2.dot(a3) >= 0 ? 1 : -1;

  // Orthonormal basis at θ1 = 0: right-handed (nHat, e1, e2) so +θ around +nHat rotates e1 -> e2
  const zHat = a1.clone();
  const nRaw = a2.clone().addScaledVector(zHat, -a2.dot(zHat));
  if (nRaw.length() < 1e-6) return null;
  const nHat = nRaw.normalize();
  const uHat = new THREE.Vector3().crossVectors(nHat, zHat).normalize();
  const e1 = uHat.clone();
  const e2 = new THREE.Vector3().crossVectors(nHat, uHat).normalize();

  const dLat = e0.clone().sub(p1).dot(nHat);

  const l1Vec = p3.clone().sub(p2);
  const v1x = l1Vec.dot(e1);
  const v1y = l1Vec.dot(e2);
  const L1 = Math.hypot(v1x, v1y);
  const psi1 = Math.atan2(v1y, v1x);

  const l2Vec = e0.clone().sub(p3);
  const v2x = l2Vec.dot(e1);
  const v2y = l2Vec.dot(e2);
  const L2 = Math.hypot(v2x, v2y);
  const psi2 = Math.atan2(v2y, v2x);

  if (L1 < 1e-6 || L2 < 1e-6) return null;

  const minReachM = Math.abs(L1 - L2);
  const maxReachM = L1 + L2;
  const zMinWorldM = p2.z - maxReachM;
  const zMaxWorldM = p2.z + maxReachM;

  return {
    summary: {
      jointIds: [j1Id, j2Id, j3Id],
      link1LengthM: L1,
      link2LengthM: L2,
      lateralOffsetM: dLat,
      minReachM,
      maxReachM,
      zMinWorldM,
      zMaxWorldM,
    },
    p1,
    a1,
    p2,
    a2,
    p3,
    a3,
    e0,
    zHat,
    nHat,
    uHat,
    e1,
    e2,
    s3,
    dLat,
    L1,
    L2,
    psi1,
    psi2,
    v1x,
    v1y,
    v2x,
    v2y,
  };
}

/**
 * Extracts exact 3-DOF Yaw-Pitch-Pitch (R⊥R∥R) reachability geometry directly from
 * live CAD transforms. Returns null when the joint triple does not satisfy the
 * analytical geometry conditions (so callers can fall back to 2-DOF or numerical DLS).
 */
export function extract3DofGeometry(
  placements: Record<string, ComponentPlacement>,
  joints: Record<JointId, JointDef>,
  transmissions: Record<string, TransmissionDef>,
  endEffector: EndEffectorConfig | null,
  jointTriple: [JointId, JointId, JointId] = ['J1', 'J2', 'J3'],
  model: ITransmissionModel = defaultTransmissionModel,
): Analytical3DofGeometry | null {
  if (!endEffector) return null;
  const internal = extract3DofInternal(
    placements,
    joints,
    transmissions,
    endEffector,
    jointTriple,
    model,
  );
  return internal ? internal.summary : null;
}

interface Raw3DofCandidate {
  t1: number;
  t2: number;
  t3: number;
  motor1: number;
  motor2: number;
  motor3: number;
  achieved: Vec3;
  errM: number;
  withinLimits: boolean;
  clampedJointIds: JointId[];
  angularDistanceRad: number;
  smoothnessCost: number;
  azimuthSide: 'front' | 'back';
  elbowSign: 1 | -1;
  elbowAngleRad: number;
  branchKey?: string;
}

/**
 * Closed-form analytical Inverse Kinematics solver for 3 revolute joints forming a
 * Yaw-Pitch-Pitch (`R⊥R∥R`) manipulator (e.g. J1, J2, J3).
 *
 * All link lengths, lateral offset, and reference angles are extracted directly from
 * live CAD world transforms at `(0, 0, 0)`. Up to 4 exact branches are found in closed
 * form (Front/Back azimuth × Elbow Up/Down) and verified against `computeForwardKinematics`.
 */
export function solveAnalytical3DofIk(params: Analytical3DofParams): IkSolveResult {
  const { placements, joints, transmissions, endEffector, targetPositionWorld, options } = params;
  const jointTriple: [JointId, JointId, JointId] = options?.jointTriple ?? ['J1', 'J2', 'J3'];
  const [j1Id, j2Id, j3Id] = jointTriple;
  const branchPreference: IkBranchPreference = options?.branchPreference ?? 'auto';
  const preferredBranchKey = options?.preferredBranchKey ?? null;
  const positionToleranceM = options?.positionToleranceM ?? DEFAULT_TOLERANCE_M;
  const model = options?.model ?? defaultTransmissionModel;

  if (!placements[endEffector.componentId]) {
    return {
      status: 'invalid_end_effector',
      reachable: false,
      activeJointIds: [],
      solvedOutputAnglesRad: {},
      solvedMotorAnglesRad: {},
      achievedPositionWorld: [0, 0, 0],
      targetPositionWorld: [...targetPositionWorld],
      positionErrorM: Infinity,
      iterations: 0,
      clampedJointIds: [],
      message: `End-effector component "${endEffector.componentId}" does not exist in the assembly.`,
      solverUsed: 'analytical_3dof',
    };
  }

  const baseFk = computeForwardKinematics(placements, joints, transmissions, model);
  const basePose = computeEndEffectorWorldPose(
    placements,
    baseFk.effectiveLocalTransforms,
    endEffector,
  );
  const basePos: Vec3 = basePose?.position ?? [0, 0, 0];

  const geom = extract3DofInternal(
    placements,
    joints,
    transmissions,
    endEffector,
    jointTriple,
    model,
  );
  if (!geom) {
    return {
      status: 'no_driving_joints',
      reachable: false,
      activeJointIds: [],
      solvedOutputAnglesRad: {},
      solvedMotorAnglesRad: {},
      achievedPositionWorld: basePos,
      targetPositionWorld: [...targetPositionWorld],
      positionErrorM: dist3(basePos, targetPositionWorld),
      iterations: 0,
      clampedJointIds: [],
      message: `${j1Id}, ${j2Id}, ${j3Id} must be configured in a perpendicular-yaw / parallel-pitch (R⊥R∥R) chain driving the end-effector.`,
      solverUsed: 'analytical_3dof',
    };
  }

  const j1 = joints[j1Id];
  const j2 = joints[j2Id];
  const j3 = joints[j3Id];
  const tx1 = transmissions[j1.transmissionId!];
  const tx2 = transmissions[j2.transmissionId!];
  const tx3 = transmissions[j3.transmissionId!];

  const curT1 = baseFk.jointStates[j1Id].outputAngleRad;
  const curT2 = baseFk.jointStates[j2Id].outputAngleRad;
  const curT3 = baseFk.jointStates[j3Id].outputAngleRad;

  const { p1, a1, p2, nHat, uHat, e1, e2, s3, dLat, L1, L2, psi1, psi2, v1x, v1y, v2x, v2y } = geom;
  const w = vec3ToThree(targetPositionWorld).sub(p1);
  const wu = w.dot(uHat);
  const wn = w.dot(nHat);
  const rho = Math.hypot(wu, wn);

  const solvePlanarForAzimuth = (
    t1: number,
  ): Array<{ t1: number; t2: number; t3: number; elbowSign: 1 | -1; absBeta: number }> => {
    const wLocal = w.clone().applyAxisAngle(a1, -t1);
    const q = p1.clone().add(wLocal).sub(p2);
    const qx = q.dot(e1);
    const qy = q.dot(e2);
    const D = Math.hypot(qx, qy);

    const cosB = clamp((D * D - L1 * L1 - L2 * L2) / (2 * L1 * L2), -1, 1);
    const absB = Math.acos(cosB);
    const out: Array<{ t1: number; t2: number; t3: number; elbowSign: 1 | -1; absBeta: number }> = [];
    const betas: Array<{ beta: number; elbowSign: 1 | -1 }> =
      absB > 1e-5
        ? [
            { beta: absB, elbowSign: 1 },
            { beta: -absB, elbowSign: -1 },
          ]
        : [{ beta: 0, elbowSign: 1 }];

    for (const { beta, elbowSign } of betas) {
      const t3 = s3 * (beta - (psi2 - psi1));
      const t2 = Math.atan2(qy, qx) - Math.atan2(L2 * Math.sin(beta), L1 + L2 * Math.cos(beta)) - psi1;
      out.push({ t1, t2, t3, elbowSign, absBeta: absB });
    }
    return out;
  };

  // Helper: given a fixed t3, solve the resulting rigid 2-DOF (t1, t2) pose analytically
  const solveForFixedT3 = (fixedT3: number): Array<[number, number, number]> => {
    const beta = (psi2 - psi1) + s3 * fixedT3;
    const rel = beta - (psi2 - psi1);
    const cb = Math.cos(rel);
    const sb = Math.sin(rel);
    const effX = v1x + v2x * cb - v2y * sb;
    const effY = v1y + v2x * sb + v2y * cb;
    const Leff = Math.hypot(effX, effY);
    const psiEff = Math.atan2(effY, effX);
    const results: Array<[number, number, number]> = [];
    for (const az of azimuthSeeds) {
      const wLocal = w.clone().applyAxisAngle(a1, -az.t1);
      const q = p1.clone().add(wLocal).sub(p2);
      const qx = q.dot(e1);
      const qy = q.dot(e2);
      if (Leff > 1e-6 && Math.hypot(qx, qy) > 1e-6) {
        results.push([az.t1, Math.atan2(qy, qx) - psiEff, fixedT3]);
      }
    }
    return results;
  };

  // Helper: given a fixed t2, solve the resulting (t1, t3) pose analytically
  const solveForFixedT2 = (fixedT2: number): Array<[number, number, number]> => {
    const c2 = Math.cos(fixedT2);
    const s2 = Math.sin(fixedT2);
    const p3x = v1x * c2 - v1y * s2;
    const p3y = v1x * s2 + v1y * c2;
    const results: Array<[number, number, number]> = [];
    for (const az of azimuthSeeds) {
      const wLocal = w.clone().applyAxisAngle(a1, -az.t1);
      const q = p1.clone().add(wLocal).sub(p2);
      const dx = q.dot(e1) - p3x;
      const dy = q.dot(e2) - p3y;
      if (Math.hypot(dx, dy) > 1e-6) {
        const t3 = s3 * (Math.atan2(dy, dx) - psi2 - fixedT2);
        results.push([az.t1, fixedT2, t3]);
      }
    }
    return results;
  };

  const evaluateTriple = (
    rawT1: number,
    rawT2: number,
    rawT3: number,
    azimuthSide: 'front' | 'back',
    elbowSign: 1 | -1,
    absBeta = Math.PI,
  ): Raw3DofCandidate => {
    const u1 = resolveAngleForJoint(rawT1, curT1, j1);
    const u2 = resolveAngleForJoint(rawT2, curT2, j2);
    const u3 = resolveAngleForJoint(rawT3, curT3, j3);

    const rawWithinLimits =
      isWithinLimits(u1, j1) && isWithinLimits(u2, j2) && isWithinLimits(u3, j3);
    const t1 = clampAngle(u1, j1);
    const t2 = clampAngle(u2, j2);
    const t3 = clampAngle(u3, j3);

    const motor1 = model.invertOutputAngle(t1, {
      ratio: tx1.ratio,
      direction: j1.direction,
      zeroOffsetRad: j1.zeroOffset,
    });
    const motor2 = model.invertOutputAngle(t2, {
      ratio: tx2.ratio,
      direction: j2.direction,
      zeroOffsetRad: j2.zeroOffset,
    });
    const motor3 = model.invertOutputAngle(t3, {
      ratio: tx3.ratio,
      direction: j3.direction,
      zeroOffsetRad: j3.zeroOffset,
    });

    const evalJoints: Record<JointId, JointDef> = {
      ...joints,
      [j1Id]: { ...j1, motorAngleRad: motor1 },
      [j2Id]: { ...j2, motorAngleRad: motor2 },
      [j3Id]: { ...j3, motorAngleRad: motor3 },
    };
    const fk = computeForwardKinematics(placements, evalJoints, transmissions, model);
    const pose = computeEndEffectorWorldPose(placements, fk.effectiveLocalTransforms, endEffector);
    const achieved = pose?.position ?? basePos;
    const errM = dist3(achieved, targetPositionWorld);

    const clampedJointIds: JointId[] = [];
    if (isAtLimit(t1, j1)) clampedJointIds.push(j1Id);
    if (isAtLimit(t2, j2)) clampedJointIds.push(j2Id);
    if (isAtLimit(t3, j3)) clampedJointIds.push(j3Id);

    const angularDistanceRad = wrappedTripleDist([t1, t2, t3], [curT1, curT2, curT3]);
    const smoothnessCost = weightedSmoothnessCost([t1, t2, t3], [curT1, curT2, curT3]);
    const elbowClear = Math.min(absBeta, Math.PI - absBeta);
    const branchKey =
      elbowClear > SINGULAR_ELBOW_RAD
        ? `${azimuthSide}:${elbowSign >= 0 ? 'up' : 'dn'}`
        : undefined;

    return {
      t1,
      t2,
      t3,
      motor1,
      motor2,
      motor3,
      achieved,
      errM,
      withinLimits: rawWithinLimits,
      clampedJointIds,
      angularDistanceRad,
      smoothnessCost,
      azimuthSide,
      elbowSign,
      elbowAngleRad: absBeta,
      branchKey,
    };
  };

  // ---------------- Step A: Exact azimuth roots ----------------
  const azimuthSeeds: Array<{ t1: number; side: 'front' | 'back' }> = [];
  if (rho < AXIAL_DEADZONE_M) {
    azimuthSeeds.push({ t1: curT1, side: 'front' });
    azimuthSeeds.push({ t1: curT1 + Math.PI, side: 'back' });
  } else {
    const alpha = Math.atan2(wu, wn);
    const ratio = clamp(dLat / rho, -1, 1);
    const delta = Math.acos(ratio);
    // Two azimuth roots satisfy wn*cos(t1) - wu*sin(t1) = dLat
    const t1a = -alpha + delta;
    const t1b = -alpha - delta;
    const pA = solvePlanarForAzimuth(t1a);
    const qA = p1.clone().add(w.clone().applyAxisAngle(a1, -t1a)).sub(p2);
    const frontIsA = qA.dot(e1) >= 0;
    azimuthSeeds.push({ t1: t1a, side: frontIsA ? 'front' : 'back' });
    if (delta > 1e-5) {
      azimuthSeeds.push({ t1: t1b, side: frontIsA ? 'back' : 'front' });
    }
    void pA;
  }

  // ---------------- Step B: Exact planar 2R roots ----------------
  const candidates: Raw3DofCandidate[] = [];
  const pushDedup = (cand: Raw3DofCandidate) => {
    const existingIdx = candidates.findIndex(
      (c) =>
        wrappedTripleDist([c.t1, c.t2, c.t3], [cand.t1, cand.t2, cand.t3]) < DEDUP_ANGLE_RAD,
    );
    if (existingIdx < 0) {
      candidates.push(cand);
    } else if (cand.errM < candidates[existingIdx].errM - 1e-7) {
      candidates[existingIdx] = cand;
    }
  };

  for (const az of azimuthSeeds) {
    const planarSols = solvePlanarForAzimuth(az.t1);
    for (const s of planarSols) {
      pushDedup(evaluateTriple(s.t1, s.t2, s.t3, az.side, s.elbowSign, s.absBeta));
    }
  }

  // ---------------- Step C: Limit-clamped analytical projections ----------------
  const hasExactWithinLimits = candidates.some(
    (c) => c.withinLimits && c.errM <= positionToleranceM,
  );
  if (!hasExactWithinLimits) {
    if (j1.limits != null) {
      for (const b1 of [j1.limits.min, j1.limits.max]) {
        for (const s of solvePlanarForAzimuth(b1)) {
          pushDedup(evaluateTriple(s.t1, s.t2, s.t3, 'front', s.elbowSign, s.absBeta));
        }
      }
    }
    if (j3.limits != null) {
      for (const b3 of [j3.limits.min, j3.limits.max]) {
        for (const [t1, t2, t3] of solveForFixedT3(b3)) {
          pushDedup(evaluateTriple(t1, t2, t3, 'front', b3 >= 0 ? 1 : -1));
        }
      }
    }
    if (j2.limits != null) {
      for (const b2 of [j2.limits.min, j2.limits.max]) {
        for (const [t1, t2, t3] of solveForFixedT2(b2)) {
          pushDedup(evaluateTriple(t1, t2, t3, 'front', 1));
        }
      }
    }
  }

  // ---------------- Step D: Canonical branch ordering & selection ----------------
  const exactBranches = candidates
    .filter((c) => c.withinLimits && c.errM <= positionToleranceM)
    .sort((a, b) => {
      if (a.azimuthSide !== b.azimuthSide) return a.azimuthSide === 'front' ? -1 : 1;
      return b.elbowSign - a.elbowSign;
    });

  let ordered: Raw3DofCandidate[];
  if (exactBranches.length > 0) {
    ordered = exactBranches.slice(0, 4);
  } else {
    ordered = [...candidates]
      .sort((a, b) => {
        if (Math.abs(a.errM - b.errM) <= UNREACHABLE_AZIMUTH_ERR_MARGIN_M) {
          if (Math.abs(a.smoothnessCost - b.smoothnessCost) > 1e-6) {
            return a.smoothnessCost - b.smoothnessCost;
          }
          if (a.azimuthSide !== b.azimuthSide) {
            return a.azimuthSide === 'front' ? -1 : 1;
          }
        }
        return a.errM - b.errM;
      })
      .slice(0, 4);
  }

  if (ordered.length === 0) {
    ordered = [evaluateTriple(curT1, curT2, curT3, 'front', 1, 0)];
  }

  const branchLabel = (c: Raw3DofCandidate, idx: number): string => {
    if (exactBranches.length === 0) {
      return idx === 0 ? 'Closest Pose' : `Alt ${idx + 1}`;
    }
    const side = c.azimuthSide === 'front' ? 'Front' : 'Back';
    const elbow = c.elbowSign >= 0 ? 'Up' : 'Dn';
    return `${side} ${elbow}`;
  };

  const branches: AnalyticalIkBranch[] = ordered.map((c, idx) => ({
    branchIndex: idx,
    label: branchLabel(c, idx),
    branchKey: c.branchKey,
    azimuthSide: c.azimuthSide,
    elbowSign: c.elbowSign,
    elbowAngleRad: c.elbowAngleRad,
    outputAnglesRad: { [j1Id]: c.t1, [j2Id]: c.t2, [j3Id]: c.t3 },
    motorAnglesRad: { [j1Id]: c.motor1, [j2Id]: c.motor2, [j3Id]: c.motor3 },
    achievedPositionWorld: c.achieved,
    positionErrorM: c.errM,
    withinLimits: c.withinLimits,
    clampedJointIds: c.clampedJointIds,
    angularDistanceRad: c.angularDistanceRad,
  }));

  const selectionErrBand =
    exactBranches.length > 0 ? ERROR_BAND_M : UNREACHABLE_AZIMUTH_ERR_MARGIN_M;
  let selectedBranchIndex = 0;
  if (
    branchPreference !== 'auto' &&
    branches[branchPreference] !== undefined
  ) {
    selectedBranchIndex = branchPreference;
  } else {
    for (let i = 1; i < branches.length; i++) {
      const best = ordered[selectedBranchIndex];
      const cand = ordered[i];
      if (cand.errM < best.errM - selectionErrBand) {
        selectedBranchIndex = i;
      } else if (Math.abs(cand.errM - best.errM) <= selectionErrBand) {
        const bestMatchesPref = Boolean(
          preferredBranchKey && best.branchKey === preferredBranchKey,
        );
        const candMatchesPref = Boolean(
          preferredBranchKey && cand.branchKey === preferredBranchKey,
        );
        if (candMatchesPref && !bestMatchesPref) {
          if (cand.smoothnessCost - best.smoothnessCost <= BRANCH_HYSTERESIS_RAD) {
            selectedBranchIndex = i;
          }
        } else if (bestMatchesPref && !candMatchesPref) {
          if (best.smoothnessCost - cand.smoothnessCost > BRANCH_HYSTERESIS_RAD) {
            selectedBranchIndex = i;
          }
        } else if (cand.smoothnessCost < best.smoothnessCost) {
          selectedBranchIndex = i;
        }
      }
    }
  }

  const chosen = branches[selectedBranchIndex];
  const errMm = chosen.positionErrorM * 1000;
  let status: IkStatus;
  let reachable = false;
  let message: string;

  if (chosen.positionErrorM <= positionToleranceM) {
    status = 'reached';
    reachable = true;
    message = `Analytical 3-DOF (${j1Id}, ${j2Id}, ${j3Id}) — ${exactBranches.length} exact branch${exactBranches.length === 1 ? '' : 'es'} (${errMm.toFixed(3)} mm).`;
  } else if (chosen.clampedJointIds.length > 0) {
    status = 'limit_clamped';
    message = `Analytical 3-DOF clamped at joint limit (${chosen.clampedJointIds.join(', ')}), residual ${errMm.toFixed(1)} mm.`;
  } else {
    status = 'unreachable';
    message = `Analytical 3-DOF outside reachable workspace (${errMm.toFixed(1)} mm away); showing closest pose.`;
  }

  return {
    status,
    reachable,
    activeJointIds: [j1Id, j2Id, j3Id],
    solvedOutputAnglesRad: chosen.outputAnglesRad,
    solvedMotorAnglesRad: chosen.motorAnglesRad,
    achievedPositionWorld: chosen.achievedPositionWorld,
    targetPositionWorld: [...targetPositionWorld],
    positionErrorM: chosen.positionErrorM,
    iterations: 0,
    clampedJointIds: chosen.clampedJointIds,
    message,
    solverUsed: 'analytical_3dof',
    branches,
    selectedBranchIndex,
    geometrySummary3Dof: geom.summary,
  };
}
