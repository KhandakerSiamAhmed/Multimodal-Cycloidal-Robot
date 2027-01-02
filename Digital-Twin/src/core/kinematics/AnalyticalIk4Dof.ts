import * as THREE from 'three';
import {
  computeEndEffectorWorldPose,
  computeForwardKinematics,
  isJointConfigured,
} from './KinematicsEngine';
import { getDrivingJointIds } from './InverseKinematicsSolver';
import {
  elevToPlanarPhi,
  extractJ4OrientationFrame,
  planarPhiToElev,
  wrapPi,
} from './J4OrientationLock';
import {
  defaultTransmissionModel,
  type ITransmissionModel,
} from '../transmission/TransmissionModel';
import type {
  Analytical4DofGeometry,
  AnalyticalIkBranch,
  ComponentPlacement,
  EndEffectorConfig,
  IkBranchPreference,
  IkPitchMode,
  IkSolveResult,
  IkStatus,
  JointDef,
  JointId,
  TransmissionDef,
  Vec3,
} from '../types';

export interface Analytical4DofOptions {
  jointQuad?: [JointId, JointId, JointId, JointId];
  branchPreference?: IkBranchPreference;
  preferredBranchKey?: string | null;
  pitchMode?: IkPitchMode;
  targetPitchRad?: number;
  positionToleranceM?: number;
  enforceSafePosture?: boolean;
  model?: ITransmissionModel;
}

export interface Analytical4DofParams {
  placements: Record<string, ComponentPlacement>;
  joints: Record<JointId, JointDef>;
  transmissions: Record<string, TransmissionDef>;
  endEffector: EndEffectorConfig;
  targetPositionWorld: Vec3;
  options?: Analytical4DofOptions;
}

interface Extracted4DofInternal {
  summary: Analytical4DofGeometry;
  p1: THREE.Vector3;
  a1: THREE.Vector3;
  p2: THREE.Vector3;
  a2: THREE.Vector3;
  p3: THREE.Vector3;
  a3: THREE.Vector3;
  p4: THREE.Vector3;
  a4: THREE.Vector3;
  e0: THREE.Vector3;
  zHat: THREE.Vector3;
  nHat: THREE.Vector3;
  uHat: THREE.Vector3;
  e1: THREE.Vector3;
  e2: THREE.Vector3;
  zUpSign: 1 | -1;
  s3: 1 | -1;
  s4: 1 | -1;
  dLat: number;
  L1: number;
  L2: number;
  L3: number;
  psi1: number;
  psi2: number;
  psi3: number;
  psiBody: number;
  link3BodyOffset: number;
}

const DEFAULT_TOLERANCE_M = 0.0005; // 0.5 mm
const MIN_WRIST_LEVER_M = 0.001; // 1.0 mm minimum L3 for 4-DOF wrist decoupling
const LIMIT_EPS_RAD = 1e-4;
const DEDUP_ANGLE_RAD = 0.03;
const SINGULAR_ELBOW_RAD = 0.08; // ~4.6° threshold for remembering non-singular elbow side
const AXIAL_DEADZONE_M = 0.005; // 5 mm radius around J1 axis to prevent yaw whipping
const ERROR_BAND_M = 0.0001; // 0.1 mm band for stable tie-breaking
const UNREACHABLE_AZIMUTH_ERR_MARGIN_M = 0.015; // 15 mm band to prevent 178° unreachable yaw flips
const BRANCH_HYSTERESIS_RAD = 0.35; // weighted hysteresis favoring remembered branch
const AUTO_ELBOW_MARGIN_RAD = (12 * Math.PI) / 180; // keep auto-pitch away from elbow singularities
const AUTO_ELBOW_PENALTY_START_RAD = (15 * Math.PI) / 180;
const AUTO_LOBE_SAMPLES = 11;
const AUTO_REFINE_ITERS = 5;
const PHI_INV = (Math.sqrt(5) - 1) / 2;

function unwrapNear(angle: number, reference: number): number {
  return reference + wrapPi(angle - reference);
}

function resolveAngleForJoint(rawAngle: number, curAngle: number, joint: JointDef): number {
  if (joint.limits == null) return unwrapNear(rawAngle, curAngle);
  const base = wrapPi(rawAngle);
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

function wrappedQuadDist(
  a: [number, number, number, number],
  b: [number, number, number, number],
): number {
  const d0 = wrapPi(a[0] - b[0]);
  const d1 = wrapPi(a[1] - b[1]);
  const d2 = wrapPi(a[2] - b[2]);
  const d3 = wrapPi(a[3] - b[3]);
  return Math.hypot(d0, d1, d2, d3);
}

function weightedSmoothnessCost(
  a: [number, number, number, number],
  b: [number, number, number, number],
): number {
  const d0 = wrapPi(a[0] - b[0]);
  const d1 = wrapPi(a[1] - b[1]);
  const d2 = wrapPi(a[2] - b[2]);
  const d3 = wrapPi(a[3] - b[3]);
  // Proximal inertia weights: prefer moving light wrist/elbow over heavy base/shoulder
  return Math.hypot(2.0 * d0, 1.5 * d1, 1.0 * d2, 0.7 * d3);
}

function dist3(a: Vec3, b: Vec3): number {
  return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

function vec3ToThree(v: Vec3): THREE.Vector3 {
  return new THREE.Vector3(v[0], v[1], v[2]);
}

function extract4DofInternal(
  placements: Record<string, ComponentPlacement>,
  joints: Record<JointId, JointDef>,
  transmissions: Record<string, TransmissionDef>,
  endEffector: EndEffectorConfig,
  jointQuad: [JointId, JointId, JointId, JointId] = ['J1', 'J2', 'J3', 'J4'],
  model: ITransmissionModel = defaultTransmissionModel,
): Extracted4DofInternal | null {
  const [j1Id, j2Id, j3Id, j4Id] = jointQuad;
  if (!placements[endEffector.componentId]) return null;
  const j1 = joints[j1Id];
  const j2 = joints[j2Id];
  const j3 = joints[j3Id];
  const j4 = joints[j4Id];
  if (
    !isJointConfigured(j1, transmissions) ||
    !isJointConfigured(j2, transmissions) ||
    !isJointConfigured(j3, transmissions) ||
    !isJointConfigured(j4, transmissions)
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
    !drivingIds.includes(j3Id) ||
    !drivingIds.includes(j4Id)
  ) {
    return null;
  }

  const tx1 = transmissions[j1.transmissionId!];
  const tx2 = transmissions[j2.transmissionId!];
  const tx3 = transmissions[j3.transmissionId!];
  const tx4 = transmissions[j4.transmissionId!];

  // Evaluate live CAD zero reference pose at output angles (0, 0, 0, 0)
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
    [j4Id]: {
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
  const ax1 = fk0.jointWorldAxes.find((a) => a.jointId === j1Id);
  const ax2 = fk0.jointWorldAxes.find((a) => a.jointId === j2Id);
  const ax3 = fk0.jointWorldAxes.find((a) => a.jointId === j3Id);
  const ax4 = fk0.jointWorldAxes.find((a) => a.jointId === j4Id);
  const pose0 = computeEndEffectorWorldPose(
    placements,
    fk0.effectiveLocalTransforms,
    endEffector,
  );
  if (!ax1 || !ax2 || !ax3 || !ax4 || !pose0) return null;

  const p1 = vec3ToThree(ax1.originWorld);
  const a1 = vec3ToThree(ax1.axisWorld).normalize();
  const p2 = vec3ToThree(ax2.originWorld);
  const a2 = vec3ToThree(ax2.axisWorld).normalize();
  const p3 = vec3ToThree(ax3.originWorld);
  const a3 = vec3ToThree(ax3.axisWorld).normalize();
  const p4 = vec3ToThree(ax4.originWorld);
  const a4 = vec3ToThree(ax4.axisWorld).normalize();
  const e0 = vec3ToThree(pose0.position);

  // Geometric eligibility: yaw ⊥ pitch, J2 ∥ J3 ∥ J4
  if (Math.abs(a1.dot(a2)) >= 0.05) return null;
  if (Math.abs(a2.dot(a3)) <= 0.995) return null;
  if (Math.abs(a2.dot(a4)) <= 0.995) return null;
  const s3: 1 | -1 = a2.dot(a3) >= 0 ? 1 : -1;
  const s4: 1 | -1 = a2.dot(a4) >= 0 ? 1 : -1;

  // Orthonormal basis at θ1 = 0: right-handed (nHat, e1, e2) so +θ around +nHat rotates e1 -> e2
  const zHat = a1.clone();
  const nRaw = a2.clone().addScaledVector(zHat, -a2.dot(zHat));
  if (nRaw.length() < 1e-6) return null;
  const nHat = nRaw.normalize();
  const uHat = new THREE.Vector3().crossVectors(nHat, zHat).normalize();
  const e1 = uHat.clone();
  const e2 = new THREE.Vector3().crossVectors(nHat, uHat).normalize();
  const zUpSign: 1 | -1 = e2.dot(zHat) >= 0 ? 1 : -1;

  const dLat = e0.clone().sub(p1).dot(nHat);

  const l1Vec = p3.clone().sub(p2);
  const v1x = l1Vec.dot(e1);
  const v1y = l1Vec.dot(e2);
  const L1 = Math.hypot(v1x, v1y);
  const psi1 = Math.atan2(v1y, v1x);

  const l2Vec = p4.clone().sub(p3);
  const v2x = l2Vec.dot(e1);
  const v2y = l2Vec.dot(e2);
  const L2 = Math.hypot(v2x, v2y);
  const psi2 = Math.atan2(v2y, v2x);

  const l3Vec = e0.clone().sub(p4);
  const v3x = l3Vec.dot(e1);
  const v3y = l3Vec.dot(e2);
  const L3 = Math.hypot(v3x, v3y);
  const psi3 = Math.atan2(v3y, v3x);

  // Require real wrist lever arm so J4 actually contributes to TCP position
  if (L1 < 1e-6 || L2 < 1e-6 || L3 <= MIN_WRIST_LEVER_M) return null;

  const minReachM = Math.max(0, Math.abs(L1 - L2) - L3);
  const maxReachM = L1 + L2 + L3;
  const zMinWorldM = p2.z - maxReachM;
  const zMaxWorldM = p2.z + maxReachM;

  // Align tool pitch with the true longitudinal J4 body axis (e.g. gripper holder +Y)
  const orientFrame =
    j1Id === 'J1' && j2Id === 'J2' && j3Id === 'J3' && j4Id === 'J4'
      ? extractJ4OrientationFrame(placements, joints, transmissions, model)
      : null;
  const psiBody = orientFrame ? orientFrame.psiBody : psi3;
  const link3BodyOffset = wrapPi(psi3 - psiBody);

  return {
    summary: {
      jointIds: [j1Id, j2Id, j3Id, j4Id],
      link1LengthM: L1,
      link2LengthM: L2,
      link3LengthM: L3,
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
    p4,
    a4,
    e0,
    zHat,
    nHat,
    uHat,
    e1,
    e2,
    zUpSign,
    s3,
    s4,
    dLat,
    L1,
    L2,
    L3,
    psi1,
    psi2,
    psi3,
    psiBody,
    link3BodyOffset,
  };
}

/**
 * Extracts exact 4-DOF Yaw-Pitch-Pitch-Pitch (R⊥R∥R∥R) reachability geometry directly
 * from live CAD transforms. Returns null when the joint quad does not satisfy the
 * analytical geometry conditions or the TCP lacks a wrist lever arm (L3 <= 1 mm).
 */
export function extract4DofGeometry(
  placements: Record<string, ComponentPlacement>,
  joints: Record<JointId, JointDef>,
  transmissions: Record<string, TransmissionDef>,
  endEffector: EndEffectorConfig | null,
  jointQuad: [JointId, JointId, JointId, JointId] = ['J1', 'J2', 'J3', 'J4'],
  model: ITransmissionModel = defaultTransmissionModel,
): Analytical4DofGeometry | null {
  if (!endEffector) return null;
  const internal = extract4DofInternal(
    placements,
    joints,
    transmissions,
    endEffector,
    jointQuad,
    model,
  );
  return internal ? internal.summary : null;
}

/**
 * Computes the current tool link (J4 -> TCP) elevation angle in radians:
 *   0   = horizontal outward in the active azimuth half-plane
 *  +π/2 = straight UP (+zHat)
 *  -π/2 = straight DOWN (-zHat)
 */
export function computeCurrentToolPitchRad(
  placements: Record<string, ComponentPlacement>,
  joints: Record<JointId, JointDef>,
  transmissions: Record<string, TransmissionDef>,
  endEffector: EndEffectorConfig | null,
  jointQuad: [JointId, JointId, JointId, JointId] = ['J1', 'J2', 'J3', 'J4'],
  model: ITransmissionModel = defaultTransmissionModel,
): number | null {
  if (!endEffector) return null;
  const geom = extract4DofInternal(
    placements,
    joints,
    transmissions,
    endEffector,
    jointQuad,
    model,
  );
  if (!geom) return null;
  const [j2Id, j3Id, j4Id] = [jointQuad[1], jointQuad[2], jointQuad[3]];
  const fk = computeForwardKinematics(placements, joints, transmissions, model);
  const t2 = fk.jointStates[j2Id].outputAngleRad;
  const t3 = fk.jointStates[j3Id].outputAngleRad;
  const t4 = fk.jointStates[j4Id].outputAngleRad;
  const curPhiBody = wrapPi(geom.psiBody + t2 + geom.s3 * t3 + geom.s4 * t4);
  const side: 'front' | 'back' = Math.cos(curPhiBody) >= 0 ? 'front' : 'back';
  return planarPhiToElev(curPhiBody, side, geom.zUpSign);
}

interface Raw4DofCandidate {
  t1: number;
  t2: number;
  t3: number;
  t4: number;
  motor1: number;
  motor2: number;
  motor3: number;
  motor4: number;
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
  toolPitchRad: number;
}

/**
 * Closed-form analytical Inverse Kinematics solver for 4 revolute joints forming a
 * Yaw-Pitch-Pitch-Pitch (`R⊥R∥R∥R`) manipulator (e.g. J1–J4) via wrist-center decoupling.
 *
 * Supports two tool pitch modes:
 * - `'fixed'`: holds the J4→TCP link at `targetPitchRad` (0 = horizontal outward,
 *   +π/2 = straight UP, -π/2 = straight DOWN).
 * - `'auto'`: projects the current tool pitch onto the exact closed-form feasible pitch
 *   interval `[δ_min, δ_max]` so the arm reaches targets smoothly across the full
 *   `L1 + L2 + L3` workspace (and sweeps feasible pitches if joint limits block the seed).
 */
export function solveAnalytical4DofIk(params: Analytical4DofParams): IkSolveResult {
  const { placements, joints, transmissions, endEffector, targetPositionWorld, options } = params;
  const jointQuad: [JointId, JointId, JointId, JointId] = options?.jointQuad ?? [
    'J1',
    'J2',
    'J3',
    'J4',
  ];
  const [j1Id, j2Id, j3Id, j4Id] = jointQuad;
  const branchPreference: IkBranchPreference = options?.branchPreference ?? 'auto';
  const preferredBranchKey = options?.preferredBranchKey ?? null;
  const pitchMode: IkPitchMode = options?.pitchMode ?? 'auto';
  const targetPitchRad = options?.targetPitchRad ?? 0;
  const positionToleranceM = options?.positionToleranceM ?? DEFAULT_TOLERANCE_M;
  const enforceSafePosture = options?.enforceSafePosture ?? false;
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
      solverUsed: 'analytical_4dof',
    };
  }

  const baseFk = computeForwardKinematics(placements, joints, transmissions, model);
  const basePose = computeEndEffectorWorldPose(
    placements,
    baseFk.effectiveLocalTransforms,
    endEffector,
  );
  const basePos: Vec3 = basePose?.position ?? [0, 0, 0];

  const geom = extract4DofInternal(
    placements,
    joints,
    transmissions,
    endEffector,
    jointQuad,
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
      message: `${j1Id}–${j4Id} must be configured in an R⊥R∥R∥R chain with a non-zero wrist lever arm (L₃ > 1 mm) driving the end-effector.`,
      solverUsed: 'analytical_4dof',
    };
  }

  const j1 = joints[j1Id];
  const j2 = joints[j2Id];
  const j3 = joints[j3Id];
  const j4 = joints[j4Id];
  const tx1 = transmissions[j1.transmissionId!];
  const tx2 = transmissions[j2.transmissionId!];
  const tx3 = transmissions[j3.transmissionId!];
  const tx4 = transmissions[j4.transmissionId!];

  const curT1 = baseFk.jointStates[j1Id].outputAngleRad;
  const curT2 = baseFk.jointStates[j2Id].outputAngleRad;
  const curT3 = baseFk.jointStates[j3Id].outputAngleRad;
  const curT4 = baseFk.jointStates[j4Id].outputAngleRad;

  const {
    p1,
    a1,
    p2,
    nHat,
    uHat,
    e1,
    e2,
    zUpSign,
    s3,
    s4,
    dLat,
    L1,
    L2,
    L3,
    psi1,
    psi2,
    psi3,
    psiBody,
    link3BodyOffset,
  } = geom;

  const curBodyPhi = wrapPi(psiBody + curT2 + s3 * curT3 + s4 * curT4);
  const curPhiSide: 'front' | 'back' = Math.cos(curBodyPhi) >= 0 ? 'front' : 'back';
  const curLink3Phi = wrapPi(psi3 + curT2 + s3 * curT3 + s4 * curT4);

  const w = vec3ToThree(targetPositionWorld).sub(p1);
  const wu = w.dot(uHat);
  const wn = w.dot(nHat);
  const rho = Math.hypot(wu, wn);

  const solveWristDecoupled = (
    t1: number,
    phi: number,
  ): Array<{
    t1: number;
    t2: number;
    t3: number;
    t4: number;
    elbowSign: 1 | -1;
    absBeta: number;
  }> => {
    const wLocal = w.clone().applyAxisAngle(a1, -t1);
    const q = p1.clone().add(wLocal).sub(p2);
    const qx = q.dot(e1);
    const qy = q.dot(e2);
    const wx = qx - L3 * Math.cos(phi);
    const wy = qy - L3 * Math.sin(phi);
    const D = Math.hypot(wx, wy);

    const cosB = clamp((D * D - L1 * L1 - L2 * L2) / (2 * L1 * L2), -1, 1);
    const absB = Math.acos(cosB);
    const betas: Array<{ beta: number; elbowSign: 1 | -1 }> =
      absB > 1e-5
        ? [
            { beta: absB, elbowSign: 1 },
            { beta: -absB, elbowSign: -1 },
          ]
        : [{ beta: 0, elbowSign: 1 }];

    const out: Array<{
      t1: number;
      t2: number;
      t3: number;
      t4: number;
      elbowSign: 1 | -1;
      absBeta: number;
    }> = [];
    for (const { beta, elbowSign } of betas) {
      const t3 = s3 * (beta - (psi2 - psi1));
      const t2 =
        Math.atan2(wy, wx) - Math.atan2(L2 * Math.sin(beta), L1 + L2 * Math.cos(beta)) - psi1;
      const t4 = s4 * (phi - psi3 - t2 - s3 * t3);
      out.push({ t1, t2, t3, t4, elbowSign, absBeta: absB });
    }
    return out;
  };

  const evaluateQuad = (
    rawT1: number,
    rawT2: number,
    rawT3: number,
    rawT4: number,
    azimuthSide: 'front' | 'back',
    elbowSign: 1 | -1,
    absBeta = Math.PI,
  ): Raw4DofCandidate => {
    const u1 = resolveAngleForJoint(rawT1, curT1, j1);
    let u2 = resolveAngleForJoint(rawT2, curT2, j2);
    if (enforceSafePosture && azimuthSide === 'back') {
      // Swing J2 UP over the top (never downward through the J2 motor and ground plane)
      if (zUpSign < 0 && Math.abs(curT2) < (70 * Math.PI) / 180 && u2 > (30 * Math.PI) / 180) {
        const alt = u2 - 2 * Math.PI;
        if (isWithinLimits(alt, j2)) u2 = alt;
      } else if (
        zUpSign > 0 &&
        Math.abs(curT2) < (70 * Math.PI) / 180 &&
        u2 < (-30 * Math.PI) / 180
      ) {
        const alt = u2 + 2 * Math.PI;
        if (isWithinLimits(alt, j2)) u2 = alt;
      }
    }
    const u3 = resolveAngleForJoint(rawT3, curT3, j3);
    const u4 = resolveAngleForJoint(rawT4, curT4, j4);

    const rawWithinLimits =
      isWithinLimits(u1, j1) &&
      isWithinLimits(u2, j2) &&
      isWithinLimits(u3, j3) &&
      isWithinLimits(u4, j4);
    const t1 = clampAngle(u1, j1);
    const t2 = clampAngle(u2, j2);
    const t3 = clampAngle(u3, j3);
    const t4 = clampAngle(u4, j4);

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
    const motor4 = model.invertOutputAngle(t4, {
      ratio: tx4.ratio,
      direction: j4.direction,
      zeroOffsetRad: j4.zeroOffset,
    });

    const evalJoints: Record<JointId, JointDef> = {
      ...joints,
      [j1Id]: { ...j1, motorAngleRad: motor1 },
      [j2Id]: { ...j2, motorAngleRad: motor2 },
      [j3Id]: { ...j3, motorAngleRad: motor3 },
      [j4Id]: { ...j4, motorAngleRad: motor4 },
    };
    const fk = computeForwardKinematics(placements, evalJoints, transmissions, model);
    const pose = computeEndEffectorWorldPose(placements, fk.effectiveLocalTransforms, endEffector);
    const achieved = pose?.position ?? basePos;
    const errM = dist3(achieved, targetPositionWorld);

    const clampedJointIds: JointId[] = [];
    if (isAtLimit(t1, j1)) clampedJointIds.push(j1Id);
    if (isAtLimit(t2, j2)) clampedJointIds.push(j2Id);
    if (isAtLimit(t3, j3)) clampedJointIds.push(j3Id);
    if (isAtLimit(t4, j4)) clampedJointIds.push(j4Id);

    const angularDistanceRad = wrappedQuadDist([t1, t2, t3, t4], [curT1, curT2, curT3, curT4]);
    const smoothnessCost = weightedSmoothnessCost([t1, t2, t3, t4], [curT1, curT2, curT3, curT4]);
    const elbowClear = Math.min(absBeta, Math.PI - absBeta);
    const branchKey =
      elbowClear > SINGULAR_ELBOW_RAD
        ? `${azimuthSide}:${elbowSign >= 0 ? 'up' : 'dn'}`
        : undefined;
    const achievedBodyPhi = wrapPi(psiBody + t2 + s3 * t3 + s4 * t4);
    const toolPitchRad = planarPhiToElev(achievedBodyPhi, azimuthSide, zUpSign);

    return {
      t1,
      t2,
      t3,
      t4,
      motor1,
      motor2,
      motor3,
      motor4,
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
      toolPitchRad,
    };
  };

  // ---------------- Step A: Exact J1 azimuth roots ----------------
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
    const qA = p1.clone().add(w.clone().applyAxisAngle(a1, -t1a)).sub(p2);
    const frontIsA = qA.dot(e1) >= 0;
    azimuthSeeds.push({ t1: t1a, side: frontIsA ? 'front' : 'back' });
    if (delta > 1e-5) {
      azimuthSeeds.push({ t1: t1b, side: frontIsA ? 'back' : 'front' });
    }
  }

  const safeBackElbowSign: 1 | -1 = zUpSign < 0 ? -1 : 1;
  const activeAzimuthSeeds = enforceSafePosture
    ? azimuthSeeds.filter((az) => az.side === 'back')
    : azimuthSeeds;

  // ---------------- Step B & C: Pitch selection + closed-form 3R solve ----------------
  const candidates: Raw4DofCandidate[] = [];
  const pushDedup = (cand: Raw4DofCandidate) => {
    const existingIdx = candidates.findIndex(
      (c) =>
        wrappedQuadDist([c.t1, c.t2, c.t3, c.t4], [cand.t1, cand.t2, cand.t3, cand.t4]) <
        DEDUP_ANGLE_RAD,
    );
    if (existingIdx < 0) {
      candidates.push(cand);
    } else if (cand.errM < candidates[existingIdx].errM - 1e-7) {
      candidates[existingIdx] = cand;
    }
  };

  const rOut = L1 + L2;
  const rIn = Math.abs(L1 - L2);
  const cosMargin = Math.cos(AUTO_ELBOW_MARGIN_RAD);
  const rOutSafe = Math.sqrt(L1 * L1 + L2 * L2 + 2 * L1 * L2 * cosMargin);
  const rInSafe = Math.sqrt(Math.max(0, L1 * L1 + L2 * L2 - 2 * L1 * L2 * cosMargin));

  const scoreWristSolForSign = (
    t1: number,
    phi: number,
    targetElbowSign: 1 | -1,
  ): { score: number; withinLimits: boolean } | null => {
    const sols = solveWristDecoupled(t1, phi);
    let best: { score: number; withinLimits: boolean } | null = null;
    for (const s of sols) {
      if (s.elbowSign !== targetElbowSign) continue;
      const u1 = resolveAngleForJoint(s.t1, curT1, j1);
      const u2 = resolveAngleForJoint(s.t2, curT2, j2);
      const u3 = resolveAngleForJoint(s.t3, curT3, j3);
      const u4 = resolveAngleForJoint(s.t4, curT4, j4);
      const ok =
        isWithinLimits(u1, j1) &&
        isWithinLimits(u2, j2) &&
        isWithinLimits(u3, j3) &&
        isWithinLimits(u4, j4);
      const elbowClear = Math.min(s.absBeta, Math.PI - s.absBeta);
      const elbowPenalty =
        elbowClear < AUTO_ELBOW_PENALTY_START_RAD
          ? 2.5 *
            ((AUTO_ELBOW_PENALTY_START_RAD - elbowClear) / AUTO_ELBOW_PENALTY_START_RAD) ** 2
          : 0;
      let posturePenalty = 0;
      if (enforceSafePosture) {
        const phiForearm = wrapPi(psi2 + s.t2 + s3 * s.t3);
        const wristFold = Math.abs(wrapPi(phi - phiForearm));
        const foldLimit = (95 * Math.PI) / 180;
        if (wristFold > foldLimit) {
          posturePenalty += 8.0 * (wristFold - foldLimit) ** 2;
        }
        const elev = planarPhiToElev(phi - link3BodyOffset, 'back', zUpSign);
        if (elev > (20 * Math.PI) / 180) {
          posturePenalty += 0.8 * (elev - (20 * Math.PI) / 180) ** 2;
        } else if (elev < (-105 * Math.PI) / 180) {
          posturePenalty += 0.8 * ((-105 * Math.PI) / 180 - elev) ** 2;
        }
      }
      const score =
        weightedSmoothnessCost([u1, u2, u3, u4], [curT1, curT2, curT3, curT4]) +
        elbowPenalty +
        posturePenalty;
      if (
        !best ||
        (ok && !best.withinLimits) ||
        (ok === best.withinLimits && score < best.score)
      ) {
        best = { score, withinLimits: ok };
      }
    }
    return best;
  };

  for (const az of activeAzimuthSeeds) {
    if (pitchMode === 'fixed') {
      const phiBody = elevToPlanarPhi(targetPitchRad, az.side, zUpSign);
      const phiLink3 = phiBody + link3BodyOffset;
      for (const s of solveWristDecoupled(az.t1, phiLink3)) {
        if (enforceSafePosture && s.elbowSign !== safeBackElbowSign) continue;
        pushDedup(evaluateQuad(s.t1, s.t2, s.t3, s.t4, az.side, s.elbowSign, s.absBeta));
      }
      continue;
    }

    // 'auto' mode: continuous link-3 seed avoids ±90° vertical side flips.
    // When entering safe posture from front (e.g. Home), seed downward-outward on 'back'
    // so the gripper clears J3 instead of curling back toward the elbow.
    const seedPhi =
      enforceSafePosture && curPhiSide === 'front'
        ? elevToPlanarPhi(-Math.PI / 4, 'back', zUpSign) + link3BodyOffset
        : Math.abs(wrapPi(az.t1 - curT1)) <= Math.PI / 2
          ? curLink3Phi
          : wrapPi(Math.PI - curLink3Phi);

    const wLocal = w.clone().applyAxisAngle(a1, -az.t1);
    const q = p1.clone().add(wLocal).sub(p2);
    const qx = q.dot(e1);
    const qy = q.dot(e2);
    const R = Math.hypot(qx, qy);
    const gamma = Math.atan2(qy, qx);

    if (R < 1e-6) {
      for (const s of solveWristDecoupled(az.t1, seedPhi)) {
        if (enforceSafePosture && s.elbowSign !== safeBackElbowSign) continue;
        pushDedup(evaluateQuad(s.t1, s.t2, s.t3, s.t4, az.side, s.elbowSign, s.absBeta));
      }
      continue;
    }

    const cMin = (R * R + L3 * L3 - rOut * rOut) / (2 * R * L3);
    const cMax = (R * R + L3 * L3 - rIn * rIn) / (2 * R * L3);
    if (cMin > 1) {
      // Beyond outer 4-DOF reach: point wrist radially outward
      for (const s of solveWristDecoupled(az.t1, gamma)) {
        if (enforceSafePosture && s.elbowSign !== safeBackElbowSign) continue;
        pushDedup(evaluateQuad(s.t1, s.t2, s.t3, s.t4, az.side, s.elbowSign, s.absBeta));
      }
      continue;
    }
    if (cMax < -1) {
      // Inside inner 4-DOF dead-zone: fold wrist radially inward
      for (const s of solveWristDecoupled(az.t1, gamma + Math.PI)) {
        if (enforceSafePosture && s.elbowSign !== safeBackElbowSign) continue;
        pushDedup(evaluateQuad(s.t1, s.t2, s.t3, s.t4, az.side, s.elbowSign, s.absBeta));
      }
      continue;
    }

    const deltaMax = Math.acos(clamp(cMin, -1, 1));
    const deltaMin = Math.acos(clamp(cMax, -1, 1));

    const cMinSafe = (R * R + L3 * L3 - rOutSafe * rOutSafe) / (2 * R * L3);
    const cMaxSafe = (R * R + L3 * L3 - rInSafe * rInSafe) / (2 * R * L3);
    const hasSafeInterval = cMinSafe <= 1 && cMaxSafe >= -1;
    const safeDeltaMax = hasSafeInterval ? Math.acos(clamp(cMinSafe, -1, 1)) : deltaMax;
    const safeDeltaMin = hasSafeInterval ? Math.acos(clamp(cMaxSafe, -1, 1)) : deltaMin;

    const optimizeLobes = (lo: number, hi: number): boolean => {
      const seedRel = wrapPi(seedPhi - gamma);
      const lobes: Array<{ a: number; b: number; proj: number }> = [
        { a: gamma + lo, b: gamma + hi, proj: gamma + clamp(seedRel, lo, hi) },
        { a: gamma - hi, b: gamma - lo, proj: gamma + clamp(seedRel, -hi, -lo) },
      ];

      let foundAnyWithinLimits = false;
      const elbowSigns: ReadonlyArray<1 | -1> = enforceSafePosture
        ? [safeBackElbowSign]
        : [1, -1];
      for (const targetSign of elbowSigns) {
        let bestPhi = 0;
        let bestScore = Infinity;
        let bestWithinLimits = false;
        let bestLobeA = 0;
        let bestLobeB = 0;
        let hasBest = false;

        const consider = (phi: number, lobeA: number, lobeB: number) => {
          const ev = scoreWristSolForSign(az.t1, phi, targetSign);
          if (!ev) return;
          if (
            !hasBest ||
            (ev.withinLimits && !bestWithinLimits) ||
            (ev.withinLimits === bestWithinLimits && ev.score < bestScore)
          ) {
            hasBest = true;
            bestPhi = phi;
            bestScore = ev.score;
            bestWithinLimits = ev.withinLimits;
            bestLobeA = lobeA;
            bestLobeB = lobeB;
          }
        };

        for (const lobe of lobes) {
          consider(lobe.proj, lobe.a, lobe.b);
          const span = lobe.b - lobe.a;
          if (span < 1e-6) continue;
          for (let i = 0; i < AUTO_LOBE_SAMPLES; i++) {
            const frac = i / (AUTO_LOBE_SAMPLES - 1);
            consider(lobe.a + frac * span, lobe.a, lobe.b);
          }
        }

        if (!hasBest) continue;

        // Golden-section local refinement inside winning lobe
        const stepInit = Math.max((bestLobeB - bestLobeA) / (AUTO_LOBE_SAMPLES - 1), 0.02);
        let left = Math.max(bestLobeA, bestPhi - stepInit);
        let right = Math.min(bestLobeB, bestPhi + stepInit);
        for (let iter = 0; iter < AUTO_REFINE_ITERS && right - left > 1e-4; iter++) {
          const x1 = right - PHI_INV * (right - left);
          const x2 = left + PHI_INV * (right - left);
          const e1v = scoreWristSolForSign(az.t1, x1, targetSign);
          const e2v = scoreWristSolForSign(az.t1, x2, targetSign);
          const s1 = e1v ? (e1v.withinLimits ? e1v.score : e1v.score + 1000) : Infinity;
          const s2 = e2v ? (e2v.withinLimits ? e2v.score : e2v.score + 1000) : Infinity;
          if (s1 < s2) {
            right = x2;
            if (
              e1v &&
              ((e1v.withinLimits && !bestWithinLimits) ||
                (e1v.withinLimits === bestWithinLimits && e1v.score < bestScore))
            ) {
              bestPhi = x1;
              bestScore = e1v.score;
              bestWithinLimits = e1v.withinLimits;
            }
          } else {
            left = x1;
            if (
              e2v &&
              ((e2v.withinLimits && !bestWithinLimits) ||
                (e2v.withinLimits === bestWithinLimits && e2v.score < bestScore))
            ) {
              bestPhi = x2;
              bestScore = e2v.score;
              bestWithinLimits = e2v.withinLimits;
            }
          }
        }

        for (const s of solveWristDecoupled(az.t1, bestPhi)) {
          if (enforceSafePosture && s.elbowSign !== safeBackElbowSign) continue;
          const cand = evaluateQuad(s.t1, s.t2, s.t3, s.t4, az.side, s.elbowSign, s.absBeta);
          pushDedup(cand);
          if (cand.withinLimits && cand.errM <= positionToleranceM) {
            foundAnyWithinLimits = true;
          }
        }
      }
      return foundAnyWithinLimits;
    };

    if (hasSafeInterval) {
      const okSafe = optimizeLobes(safeDeltaMin, safeDeltaMax);
      if (!okSafe) {
        optimizeLobes(deltaMin, deltaMax);
      }
    } else {
      optimizeLobes(deltaMin, deltaMax);
    }
  }

  // ---------------- Step D: Canonical branch ordering & selection ----------------
  const exactBranches = candidates
    .filter((c) => c.withinLimits && c.errM <= positionToleranceM)
    .sort((a, b) => {
      if (a.azimuthSide !== b.azimuthSide) return a.azimuthSide === 'front' ? -1 : 1;
      return b.elbowSign - a.elbowSign;
    });

  let ordered: Raw4DofCandidate[];
  if (exactBranches.length > 0) {
    // Keep at most one best candidate per (azimuthSide, elbowSign) up to 4 branches
    const dedupBySlot: Raw4DofCandidate[] = [];
    for (const c of exactBranches) {
      const slotIdx = dedupBySlot.findIndex(
        (d) => d.azimuthSide === c.azimuthSide && d.elbowSign === c.elbowSign,
      );
      if (slotIdx < 0) {
        dedupBySlot.push(c);
      } else if (c.smoothnessCost < dedupBySlot[slotIdx].smoothnessCost) {
        dedupBySlot[slotIdx] = c;
      }
    }
    ordered = dedupBySlot.slice(0, 4);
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
    ordered = [evaluateQuad(curT1, curT2, curT3, curT4, curPhiSide, 1, 0)];
  }

  const branchLabel = (c: Raw4DofCandidate, idx: number): string => {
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
    outputAnglesRad: { [j1Id]: c.t1, [j2Id]: c.t2, [j3Id]: c.t3, [j4Id]: c.t4 },
    motorAnglesRad: { [j1Id]: c.motor1, [j2Id]: c.motor2, [j3Id]: c.motor3, [j4Id]: c.motor4 },
    achievedPositionWorld: c.achieved,
    positionErrorM: c.errM,
    withinLimits: c.withinLimits,
    clampedJointIds: c.clampedJointIds,
    angularDistanceRad: c.angularDistanceRad,
  }));

  const selectionErrBand =
    exactBranches.length > 0 ? ERROR_BAND_M : UNREACHABLE_AZIMUTH_ERR_MARGIN_M;
  let selectedBranchIndex = 0;
  if (branchPreference !== 'auto' && branches[branchPreference] !== undefined) {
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
  const chosenRaw = ordered[selectedBranchIndex];
  const errMm = chosen.positionErrorM * 1000;
  const pitchDeg = (chosenRaw.toolPitchRad * 180) / Math.PI;
  let status: IkStatus;
  let reachable = false;
  let message: string;

  if (chosen.positionErrorM <= positionToleranceM) {
    status = 'reached';
    reachable = true;
    message = `Analytical 4-DOF (${j1Id}–${j4Id}) — ${ordered.length} exact branch${ordered.length === 1 ? '' : 'es'} (${errMm.toFixed(3)} mm) · pitch ${pitchDeg.toFixed(1)}°.`;
  } else if (chosen.clampedJointIds.length > 0) {
    status = 'limit_clamped';
    message = `Analytical 4-DOF clamped at joint limit (${chosen.clampedJointIds.join(', ')}), residual ${errMm.toFixed(1)} mm · pitch ${pitchDeg.toFixed(1)}°.`;
  } else {
    status = 'unreachable';
    message =
      pitchMode === 'fixed'
        ? `Analytical 4-DOF unreachable at pitch ${((targetPitchRad * 180) / Math.PI).toFixed(0)}° (${errMm.toFixed(1)} mm away); showing closest pose.`
        : `Analytical 4-DOF outside reachable workspace (${errMm.toFixed(1)} mm away); showing closest pose.`;
  }

  return {
    status,
    reachable,
    activeJointIds: [j1Id, j2Id, j3Id, j4Id],
    solvedOutputAnglesRad: chosen.outputAnglesRad,
    solvedMotorAnglesRad: chosen.motorAnglesRad,
    achievedPositionWorld: chosen.achievedPositionWorld,
    targetPositionWorld: [...targetPositionWorld],
    positionErrorM: chosen.positionErrorM,
    iterations: 0,
    clampedJointIds: chosen.clampedJointIds,
    message,
    solverUsed: 'analytical_4dof',
    branches,
    selectedBranchIndex,
    geometrySummary4Dof: geom.summary,
    achievedToolPitchRad: chosenRaw.toolPitchRad,
  };
}
