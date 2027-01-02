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
  Analytical2DofGeometry,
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

export interface Analytical2DofOptions {
  jointPair?: [JointId, JointId];
  branchPreference?: IkBranchPreference;
  positionToleranceM?: number;
  model?: ITransmissionModel;
}

export interface Analytical2DofParams {
  placements: Record<string, ComponentPlacement>;
  joints: Record<JointId, JointDef>;
  transmissions: Record<string, TransmissionDef>;
  endEffector: EndEffectorConfig;
  targetPositionWorld: Vec3;
  options?: Analytical2DofOptions;
}

interface Extracted2DofInternal {
  summary: Analytical2DofGeometry;
  p1: THREE.Vector3;
  a1: THREE.Vector3;
  p2: THREE.Vector3;
  a2: THREE.Vector3;
  e0: THREE.Vector3;
  rPar: THREE.Vector3;
  rPerp: THREE.Vector3;
  rCross: THREE.Vector3;
  c0: THREE.Vector3;
}

const DEFAULT_TOLERANCE_M = 0.0005; // 0.5 mm
const LIMIT_EPS_RAD = 1e-4;
const DEDUP_ANGLE_RAD = 0.03;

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

function clampAngle(angle: number, joint: JointDef): number {
  if (joint.limits == null) return angle;
  return Math.max(joint.limits.min, Math.min(joint.limits.max, angle));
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

function wrappedPairDist(t1a: number, t2a: number, t1b: number, t2b: number): number {
  const d1 = Math.atan2(Math.sin(t1a - t1b), Math.cos(t1a - t1b));
  const d2 = Math.atan2(Math.sin(t2a - t2b), Math.cos(t2a - t2b));
  return Math.hypot(d1, d2);
}

function dist3(a: Vec3, b: Vec3): number {
  return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

function vec3ToThree(v: Vec3): THREE.Vector3 {
  return new THREE.Vector3(v[0], v[1], v[2]);
}

function extract2DofInternal(
  placements: Record<string, ComponentPlacement>,
  joints: Record<JointId, JointDef>,
  transmissions: Record<string, TransmissionDef>,
  endEffector: EndEffectorConfig,
  jointPair: [JointId, JointId] = ['J1', 'J2'],
  model: ITransmissionModel = defaultTransmissionModel,
): Extracted2DofInternal | null {
  const [j1Id, j2Id] = jointPair;
  if (!placements[endEffector.componentId]) return null;
  const j1 = joints[j1Id];
  const j2 = joints[j2Id];
  if (!isJointConfigured(j1, transmissions) || !isJointConfigured(j2, transmissions)) {
    return null;
  }

  const drivingIds = getDrivingJointIds(
    endEffector.componentId,
    placements,
    joints,
    transmissions,
  );
  if (!drivingIds.includes(j1Id) || !drivingIds.includes(j2Id)) {
    return null;
  }

  const tx1 = transmissions[j1.transmissionId!];
  const tx2 = transmissions[j2.transmissionId!];

  // Evaluate exact reference configuration at output angles (theta1 = 0, theta2 = 0)
  // even when zeroOffset != 0 or direction == -1.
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
  };

  const fk0 = computeForwardKinematics(placements, zeroJoints, transmissions, model);
  const ax1 = fk0.jointWorldAxes.find((a) => a.jointId === j1Id);
  const ax2 = fk0.jointWorldAxes.find((a) => a.jointId === j2Id);
  const pose0 = computeEndEffectorWorldPose(
    placements,
    fk0.effectiveLocalTransforms,
    endEffector,
  );
  if (!ax1 || !ax2 || !pose0) return null;

  const p1 = vec3ToThree(ax1.originWorld);
  const a1 = vec3ToThree(ax1.axisWorld).normalize();
  const p2 = vec3ToThree(ax2.originWorld);
  const a2 = vec3ToThree(ax2.axisWorld).normalize();
  const e0 = vec3ToThree(pose0.position);

  const r = e0.clone().sub(p2);
  const rPar = a2.clone().multiplyScalar(a2.dot(r));
  const rPerp = r.clone().sub(rPar);
  const rCross = new THREE.Vector3().crossVectors(a2, r);
  const c0 = p2.clone().sub(p1).add(rPar);

  // Compute exact world-Z reach bounds
  let zMinWorldM: number;
  let zMaxWorldM: number;
  if (Math.abs(a1.z) > 0.999) {
    const z0 = p1.z + c0.z;
    const zAmp = Math.hypot(rPerp.z, rCross.z);
    zMinWorldM = z0 - zAmp;
    zMaxWorldM = z0 + zAmp;
  } else {
    zMinWorldM = Infinity;
    zMaxWorldM = -Infinity;
    const steps = 36;
    for (let i = 0; i < steps; i++) {
      const t2 = (i / steps) * 2 * Math.PI;
      const u = c0
        .clone()
        .addScaledVector(rPerp, Math.cos(t2))
        .addScaledVector(rCross, Math.sin(t2));
      for (let j = 0; j < steps; j++) {
        const t1 = (j / steps) * 2 * Math.PI;
        const z = p1.z + u.clone().applyAxisAngle(a1, t1).z;
        if (z < zMinWorldM) zMinWorldM = z;
        if (z > zMaxWorldM) zMaxWorldM = z;
      }
    }
  }

  return {
    summary: {
      joint1Id: j1Id,
      joint2Id: j2Id,
      effectiveRadiusM: rPerp.length(),
      lateralOffsetM: a2.dot(r),
      zMinWorldM,
      zMaxWorldM,
    },
    p1,
    a1,
    p2,
    a2,
    e0,
    rPar,
    rPerp,
    rCross,
    c0,
  };
}

/**
 * Extracts exact 2-DOF reachability geometry (effective radius, lateral offset,
 * and world Z bounds) directly from the live CAD assembly transforms.
 */
export function extract2DofGeometry(
  placements: Record<string, ComponentPlacement>,
  joints: Record<JointId, JointDef>,
  transmissions: Record<string, TransmissionDef>,
  endEffector: EndEffectorConfig | null,
  jointPair: [JointId, JointId] = ['J1', 'J2'],
  model: ITransmissionModel = defaultTransmissionModel,
): Analytical2DofGeometry | null {
  if (!endEffector) return null;
  const internal = extract2DofInternal(
    placements,
    joints,
    transmissions,
    endEffector,
    jointPair,
    model,
  );
  return internal ? internal.summary : null;
}

interface RawCandidate {
  t1Raw: number;
  t2Raw: number;
  t1: number;
  t2: number;
  motor1: number;
  motor2: number;
  achieved: Vec3;
  errM: number;
  withinLimits: boolean;
  clampedJointIds: JointId[];
  angularDistanceRad: number;
}

/**
 * Closed-form analytical Inverse Kinematics solver for 2 revolute joints (J1, J2 by default).
 *
 * Uses Rodrigues' rotation decomposition directly on live CAD world transforms extracted at
 * output angles (0, 0), so no hardcoded link lengths or DH parameters are ever fabricated:
 *   u(θ2) = c0 + r_perp * cos(θ2) + (a2 × r) * sin(θ2)
 *   p(θ1, θ2) = p1 + R(a1, θ1) * u(θ2)
 *
 * Axial projection `a1 · u(θ2) = a1 · (target - p1)` yields up to two exact closed-form
 * roots for θ2, and each θ2 determines θ1 via a single exact `atan2`. Distance projection
 * `|u(θ2)|^2 = |target - p1|^2` provides backup roots for parallel/coplanar configurations.
 * Every candidate is verified against ground-truth `computeForwardKinematics`.
 */
export function solveAnalytical2DofIk(params: Analytical2DofParams): IkSolveResult {
  const { placements, joints, transmissions, endEffector, targetPositionWorld, options } = params;
  const jointPair: [JointId, JointId] = options?.jointPair ?? ['J1', 'J2'];
  const [j1Id, j2Id] = jointPair;
  const branchPreference: IkBranchPreference = options?.branchPreference ?? 'auto';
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
      solverUsed: 'analytical_2dof',
    };
  }

  const baseFk = computeForwardKinematics(placements, joints, transmissions, model);
  const basePose = computeEndEffectorWorldPose(
    placements,
    baseFk.effectiveLocalTransforms,
    endEffector,
  );
  const basePos: Vec3 = basePose?.position ?? [0, 0, 0];

  const geom = extract2DofInternal(
    placements,
    joints,
    transmissions,
    endEffector,
    jointPair,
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
      message: `Both ${j1Id} and ${j2Id} must be configured and driving the selected end-effector for Analytical 2-DOF IK.`,
      solverUsed: 'analytical_2dof',
    };
  }

  const j1 = joints[j1Id];
  const j2 = joints[j2Id];
  const tx1 = transmissions[j1.transmissionId!];
  const tx2 = transmissions[j2.transmissionId!];

  const curT1 = baseFk.jointStates[j1Id].outputAngleRad;
  const curT2 = baseFk.jointStates[j2Id].outputAngleRad;

  const { p1, a1, rPerp, rCross, c0 } = geom;
  const w = vec3ToThree(targetPositionWorld).sub(p1);
  const wPerp = w.clone().addScaledVector(a1, -a1.dot(w));

  const uOf = (t2: number): THREE.Vector3 =>
    c0
      .clone()
      .addScaledVector(rPerp, Math.cos(t2))
      .addScaledVector(rCross, Math.sin(t2));

  const solveTheta1ForTheta2 = (t2: number): number => {
    const u = uOf(t2);
    const uPerp = u.addScaledVector(a1, -a1.dot(u));
    if (uPerp.length() < 1e-7 || wPerp.length() < 1e-7) {
      return curT1;
    }
    const a1xU = new THREE.Vector3().crossVectors(a1, uPerp);
    return Math.atan2(a1xU.dot(wPerp), uPerp.dot(wPerp));
  };

  const solveTheta2ForTheta1 = (t1: number): number => {
    const wLocal = w.clone().applyAxisAngle(a1, -t1);
    const d = c0.clone().sub(wLocal);
    const num = -d.dot(rCross);
    const den = -d.dot(rPerp);
    if (Math.hypot(num, den) < 1e-10) {
      return curT2;
    }
    return Math.atan2(num, den);
  };

  const evaluatePair = (rawT1: number, rawT2: number, enforceClamp: boolean): RawCandidate => {
    const unwrapped1 = resolveAngleForJoint(rawT1, curT1, j1);
    const unwrapped2 = resolveAngleForJoint(rawT2, curT2, j2);

    const rawWithinLimits = isWithinLimits(unwrapped1, j1) && isWithinLimits(unwrapped2, j2);
    const t1 = enforceClamp ? clampAngle(unwrapped1, j1) : unwrapped1;
    const t2 = enforceClamp ? clampAngle(unwrapped2, j2) : unwrapped2;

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

    const evalJoints: Record<JointId, JointDef> = {
      ...joints,
      [j1Id]: { ...j1, motorAngleRad: motor1 },
      [j2Id]: { ...j2, motorAngleRad: motor2 },
    };
    const fk = computeForwardKinematics(placements, evalJoints, transmissions, model);
    const pose = computeEndEffectorWorldPose(placements, fk.effectiveLocalTransforms, endEffector);
    const achieved = pose?.position ?? basePos;
    const errM = dist3(achieved, targetPositionWorld);

    const clampedJointIds: JointId[] = [];
    if (isAtLimit(t1, j1)) clampedJointIds.push(j1Id);
    if (isAtLimit(t2, j2)) clampedJointIds.push(j2Id);

    const angularDistanceRad = wrappedPairDist(t1, t2, curT1, curT2);

    return {
      t1Raw: rawT1,
      t2Raw: rawT2,
      t1,
      t2,
      motor1,
      motor2,
      achieved,
      errM,
      withinLimits: rawWithinLimits,
      clampedJointIds,
      angularDistanceRad,
    };
  };

  const candidates: RawCandidate[] = [];
  const pushDedup = (cand: RawCandidate) => {
    const existingIdx = candidates.findIndex(
      (c) => wrappedPairDist(c.t1, c.t2, cand.t1, cand.t2) < DEDUP_ANGLE_RAD,
    );
    if (existingIdx < 0) {
      candidates.push(cand);
    } else if (cand.errM < candidates[existingIdx].errM - 1e-7) {
      candidates[existingIdx] = cand;
    }
  };

  // ---------------- Step A: Exact closed-form roots ----------------
  const t2Roots: number[] = [];

  // 1) Axial height equation: a1 · u(θ2) = a1 · w
  const hw = a1.dot(w);
  const h0 = a1.dot(c0);
  const Ah = a1.dot(rPerp);
  const Bh = a1.dot(rCross);
  const Mh = Math.hypot(Ah, Bh);
  const phiH = Mh > 1e-7 ? Math.atan2(Bh, Ah) : 0;

  if (Mh > 1e-7) {
    const ratio = (hw - h0) / Mh;
    if (Math.abs(ratio) <= 1 + 1e-6) {
      const clampedRatio = Math.max(-1, Math.min(1, ratio));
      const delta = Math.acos(clampedRatio);
      t2Roots.push(phiH + delta);
      if (delta > 1e-5) t2Roots.push(phiH - delta);
    }
  }

  // 2) Radial distance equation: |u(θ2)|^2 = |w|^2 (backup for parallel/coplanar axes)
  const wSq = w.lengthSq();
  const d0 = c0.lengthSq() + rPerp.lengthSq();
  const Ad = 2 * c0.dot(rPerp);
  const Bd = 2 * c0.dot(rCross);
  const Md = Math.hypot(Ad, Bd);

  if (Md > 1e-7) {
    const ratioD = (wSq - d0) / Md;
    if (Math.abs(ratioD) <= 1 + 1e-6) {
      const clampedD = Math.max(-1, Math.min(1, ratioD));
      const deltaD = Math.acos(clampedD);
      const phiD = Math.atan2(Bd, Ad);
      t2Roots.push(phiD + deltaD);
      if (deltaD > 1e-5) t2Roots.push(phiD - deltaD);
    }
  }

  for (const t2 of t2Roots) {
    const t1 = solveTheta1ForTheta2(t2);
    const cand = evaluatePair(t1, t2, true);
    pushDedup(cand);
  }

  const hasExactWithinLimits = candidates.some(
    (c) => c.withinLimits && c.errM <= positionToleranceM,
  );

  // ---------------- Step B: Closed-form closest-pose / limit projection ----------------
  if (!hasExactWithinLimits) {
    const seedPairs: Array<[number, number]> = [[curT1, curT2]];

    if (wPerp.length() > 1e-7) {
      const rPerpPlane = rPerp.clone().addScaledVector(a1, -a1.dot(rPerp));
      if (rPerpPlane.length() > 1e-7) {
        const a1xR = new THREE.Vector3().crossVectors(a1, rPerpPlane);
        const az = Math.atan2(a1xR.dot(wPerp), rPerpPlane.dot(wPerp));
        seedPairs.push([az, 0], [az + Math.PI, Math.PI]);
      }
      seedPairs.push([solveTheta1ForTheta2(phiH), phiH]);
      seedPairs.push([solveTheta1ForTheta2(phiH + Math.PI), phiH + Math.PI]);
    }

    // Add explicit limit boundary seeds so limit-clamped optima are never missed
    if (j2.limits != null) {
      const b2s = [j2.limits.min, j2.limits.max];
      for (const b2 of b2s) {
        seedPairs.push([solveTheta1ForTheta2(b2), b2]);
      }
    }
    if (j1.limits != null) {
      const b1s = [j1.limits.min, j1.limits.max];
      for (const b1 of b1s) {
        seedPairs.push([b1, solveTheta2ForTheta1(b1)]);
      }
    }

    for (const [s1, s2] of seedPairs) {
      let t1 = clampAngle(j1.limits == null ? unwrapNear(s1, curT1) : s1, j1);
      let t2 = clampAngle(j2.limits == null ? unwrapNear(s2, curT2) : s2, j2);
      for (let k = 0; k < 6; k++) {
        const nextT2 = clampAngle(
          j2.limits == null ? unwrapNear(solveTheta2ForTheta1(t1), curT2) : solveTheta2ForTheta1(t1),
          j2,
        );
        const nextT1 = clampAngle(
          j1.limits == null ? unwrapNear(solveTheta1ForTheta2(nextT2), curT1) : solveTheta1ForTheta2(nextT2),
          j1,
        );
        t1 = nextT1;
        t2 = nextT2;
      }
      pushDedup(evaluatePair(t1, t2, true));
    }
  }

  // ---------------- Step C: Canonical branch ordering & selection ----------------
  const exactBranches = candidates
    .filter((c) => c.withinLimits && c.errM <= positionToleranceM)
    .sort((a, b) => wrapToPi(a.t2) - wrapToPi(b.t2));

  let ordered: RawCandidate[];
  if (exactBranches.length > 0) {
    ordered = exactBranches.slice(0, 2);
  } else {
    ordered = [...candidates].sort((a, b) => a.errM - b.errM).slice(0, 2);
  }

  // Fallback safety (should never trigger when driving joints exist)
  if (ordered.length === 0) {
    ordered = [evaluatePair(curT1, curT2, true)];
  }

  const branches: AnalyticalIkBranch[] = ordered.map((c, idx) => ({
    branchIndex: idx,
    label:
      exactBranches.length >= 2
        ? `Branch ${idx + 1}`
        : exactBranches.length === 1
          ? 'Branch 1'
          : idx === 0
            ? 'Closest Pose'
            : `Alt ${idx + 1}`,
    outputAnglesRad: { [j1Id]: c.t1, [j2Id]: c.t2 },
    motorAnglesRad: { [j1Id]: c.motor1, [j2Id]: c.motor2 },
    achievedPositionWorld: c.achieved,
    positionErrorM: c.errM,
    withinLimits: c.withinLimits,
    clampedJointIds: c.clampedJointIds,
    angularDistanceRad: c.angularDistanceRad,
  }));

  let selectedBranchIndex = 0;
  if (
    (branchPreference === 0 || branchPreference === 1) &&
    branches[branchPreference] !== undefined
  ) {
    selectedBranchIndex = branchPreference;
  } else {
    // Auto: prefer minimum error; tie-break within 0.1 mm by nearest branch to current pose
    for (let i = 1; i < branches.length; i++) {
      const best = branches[selectedBranchIndex];
      const cand = branches[i];
      if (cand.positionErrorM < best.positionErrorM - 0.0001) {
        selectedBranchIndex = i;
      } else if (
        Math.abs(cand.positionErrorM - best.positionErrorM) <= 0.0001 &&
        cand.angularDistanceRad < best.angularDistanceRad
      ) {
        selectedBranchIndex = i;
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
    message =
      exactBranches.length >= 2
        ? `Analytical 2-DOF (${j1Id}, ${j2Id}) — ${exactBranches.length} exact branches (${errMm.toFixed(3)} mm).`
        : `Analytical 2-DOF (${j1Id}, ${j2Id}) — exact solution (${errMm.toFixed(3)} mm).`;
  } else if (chosen.clampedJointIds.length > 0) {
    status = 'limit_clamped';
    message = `Analytical 2-DOF clamped at joint limit (${chosen.clampedJointIds.join(', ')}), residual ${errMm.toFixed(1)} mm.`;
  } else {
    status = 'unreachable';
    message = `Analytical 2-DOF closest reachable pose (${errMm.toFixed(1)} mm away); extend to 4-DOF once J3/J4 are configured.`;
  }

  return {
    status,
    reachable,
    activeJointIds: [j1Id, j2Id],
    solvedOutputAnglesRad: chosen.outputAnglesRad,
    solvedMotorAnglesRad: chosen.motorAnglesRad,
    achievedPositionWorld: chosen.achievedPositionWorld,
    targetPositionWorld: [...targetPositionWorld],
    positionErrorM: chosen.positionErrorM,
    iterations: 0,
    clampedJointIds: chosen.clampedJointIds,
    message,
    solverUsed: 'analytical_2dof',
    branches,
    selectedBranchIndex,
    geometrySummary: geom.summary,
  };
}
