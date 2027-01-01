import {
  computeEndEffectorWorldPose,
  computeForwardKinematics,
  isJointConfigured,
  JOINT_ORDER,
} from './KinematicsEngine';
import {
  defaultTransmissionModel,
  type ITransmissionModel,
} from '../transmission/TransmissionModel';
import type {
  ComponentPlacement,
  EndEffectorConfig,
  IkSolveResult,
  IkStatus,
  JointDef,
  JointId,
  JointWorldAxis,
  TransmissionDef,
  Vec3,
} from '../types';

export interface IkSolveOptions {
  activeJointIds?: JointId[];
  maxIterations?: number;
  positionToleranceM?: number;
  dampingLambda?: number;
  maxStepRad?: number;
  multiStart?: boolean;
  model?: ITransmissionModel;
}

export interface IkSolveParams {
  placements: Record<string, ComponentPlacement>;
  joints: Record<JointId, JointDef>;
  transmissions: Record<string, TransmissionDef>;
  endEffector: EndEffectorConfig;
  targetPositionWorld: Vec3;
  options?: IkSolveOptions;
}

const DEFAULT_MAX_ITERATIONS = 80;
const DEFAULT_POSITION_TOLERANCE_M = 0.0005; // 0.5 mm
const DEFAULT_DAMPING_LAMBDA = 0.015;
const DEFAULT_MAX_STEP_RAD = 0.35;
const LIMIT_EPS_RAD = 1e-4;
const PREFERRED_REV_C_EE_ID = 'current_assembly/gripper_holder/gripper_mg_996_r';
const PREFERRED_REV_B_EE_ID = 'current_assembly/servo_horn';
const PREFERRED_REV_A_EE_ID = 'current_assembly/shoulder_assembly/2020';

function dist3(a: Vec3, b: Vec3): number {
  return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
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

/**
 * Collects all configured joints whose driven components lie on the ancestor
 * chain of `endEffectorComponentId` (including the component itself).
 */
export function getDrivingJointIds(
  endEffectorComponentId: string,
  placements: Record<string, ComponentPlacement>,
  joints: Record<JointId, JointDef>,
  transmissions: Record<string, TransmissionDef>,
): JointId[] {
  if (!placements[endEffectorComponentId]) return [];

  const ancestors = new Set<string>();
  let curr: string | null = endEffectorComponentId;
  while (curr !== null && !ancestors.has(curr)) {
    ancestors.add(curr);
    curr = placements[curr]?.parentId ?? null;
  }

  const driving: JointId[] = [];
  for (const jid of JOINT_ORDER) {
    const joint = joints[jid];
    if (!isJointConfigured(joint, transmissions)) continue;
    const drivenIds = [
      ...(joint.childComponentId ? [joint.childComponentId] : []),
      ...(joint.additionalDrivenIds ?? []),
    ];
    if (drivenIds.some((id) => ancestors.has(id))) {
      driving.push(jid);
    }
  }
  return driving;
}

/**
 * Returns the default end-effector without fabricating any link dimensions or offsets.
 * Prefers `current_assembly/gripper_holder/gripper_mg_996_r` (rev_C 4-DOF with non-zero
 * J4->TCP lever arm) when present and driven; otherwise `current_assembly/servo_horn`
 * (rev_B); otherwise scans `J4` -> `J3`; otherwise `current_assembly/shoulder_assembly/2020`
 * (rev_A); otherwise scans `J2` -> `J1`.
 */
export function getDefaultEndEffector(
  placements: Record<string, ComponentPlacement>,
  joints: Record<JointId, JointDef>,
  transmissions: Record<string, TransmissionDef>,
): EndEffectorConfig | null {
  if (
    placements[PREFERRED_REV_C_EE_ID] &&
    getDrivingJointIds(PREFERRED_REV_C_EE_ID, placements, joints, transmissions).length > 0
  ) {
    return { componentId: PREFERRED_REV_C_EE_ID, localOffset: [0, 0, 0] };
  }

  if (
    placements[PREFERRED_REV_B_EE_ID] &&
    getDrivingJointIds(PREFERRED_REV_B_EE_ID, placements, joints, transmissions).length > 0
  ) {
    return { componentId: PREFERRED_REV_B_EE_ID, localOffset: [0, 0, 0] };
  }

  const fk = computeForwardKinematics(placements, joints, transmissions);

  const pickFurthestDriven = (jointIds: JointId[]): EndEffectorConfig | null => {
    for (const jid of jointIds) {
      const joint = joints[jid];
      if (!isJointConfigured(joint, transmissions)) continue;

      const axisEntry = fk.jointWorldAxes.find((a) => a.jointId === jid);
      const originWorld: Vec3 = axisEntry?.originWorld ?? [0, 0, 0];

      const candidates = [
        ...(joint.childComponentId ? [joint.childComponentId] : []),
        ...(joint.additionalDrivenIds ?? []),
      ].filter((id) => Boolean(placements[id]));

      if (candidates.length === 0) continue;

      let bestId = candidates[0];
      let bestDist = -1;
      for (const cid of candidates) {
        const pose = computeEndEffectorWorldPose(placements, fk.effectiveLocalTransforms, {
          componentId: cid,
          localOffset: [0, 0, 0],
        });
        if (!pose) continue;
        const d = dist3(pose.position, originWorld);
        if (d > bestDist) {
          bestDist = d;
          bestId = cid;
        }
      }
      return { componentId: bestId, localOffset: [0, 0, 0] };
    }
    return null;
  };

  const upper = pickFurthestDriven(['J4', 'J3']);
  if (upper) return upper;

  if (
    placements[PREFERRED_REV_A_EE_ID] &&
    getDrivingJointIds(PREFERRED_REV_A_EE_ID, placements, joints, transmissions).length > 0
  ) {
    return { componentId: PREFERRED_REV_A_EE_ID, localOffset: [0, 0, 0] };
  }

  return pickFurthestDriven(['J2', 'J1']);
}

/**
 * Exact analytical geometric position Jacobian (3 x n) for revolute joints.
 * Column i is `a_i × (e - p_i)` in world coordinates.
 */
export function computePositionJacobian(
  eeWorldPos: Vec3,
  activeJointIds: JointId[],
  jointWorldAxes: JointWorldAxis[],
): number[][] {
  const n = activeJointIds.length;
  const rowX = new Array<number>(n).fill(0);
  const rowY = new Array<number>(n).fill(0);
  const rowZ = new Array<number>(n).fill(0);

  const axisById = new Map<JointId, JointWorldAxis>();
  for (const ax of jointWorldAxes) {
    axisById.set(ax.jointId, ax);
  }

  for (let i = 0; i < n; i++) {
    const ax = axisById.get(activeJointIds[i]);
    if (!ax) continue;
    const rx = eeWorldPos[0] - ax.originWorld[0];
    const ry = eeWorldPos[1] - ax.originWorld[1];
    const rz = eeWorldPos[2] - ax.originWorld[2];
    const wx = ax.axisWorld[0];
    const wy = ax.axisWorld[1];
    const wz = ax.axisWorld[2];

    rowX[i] = wy * rz - wz * ry;
    rowY[i] = wz * rx - wx * rz;
    rowZ[i] = wx * ry - wy * rx;
  }

  return [rowX, rowY, rowZ];
}

/**
 * Exact singular values `[σ_min, σ_mid, σ_max]` (sorted ascending, m/rad) of a
 * `3 × n` geometric position Jacobian via closed-form eigenvalues of `M = J * J^T`.
 */
export function computeJacobianSingularValues(J: number[][]): [number, number, number] {
  const n = J[0]?.length ?? 0;
  if (n === 0 || J.length !== 3) return [0, 0, 0];

  const m00 = J[0].reduce((s, v) => s + v * v, 0);
  const m11 = J[1].reduce((s, v) => s + v * v, 0);
  const m22 = J[2].reduce((s, v) => s + v * v, 0);
  let m01 = 0;
  let m02 = 0;
  let m12 = 0;
  for (let k = 0; k < n; k++) {
    m01 += J[0][k] * J[1][k];
    m02 += J[0][k] * J[2][k];
    m12 += J[1][k] * J[2][k];
  }

  const p1 = m01 * m01 + m02 * m02 + m12 * m12;
  if (p1 < 1e-24) {
    const eigs = [m00, m11, m22].sort((a, b) => a - b);
    return [
      Math.sqrt(Math.max(0, eigs[0])),
      Math.sqrt(Math.max(0, eigs[1])),
      Math.sqrt(Math.max(0, eigs[2])),
    ];
  }

  const q = (m00 + m11 + m22) / 3;
  const p2 = (m00 - q) ** 2 + (m11 - q) ** 2 + (m22 - q) ** 2 + 2 * p1;
  const p = Math.sqrt(p2 / 6);
  const invP = 1 / p;

  const b00 = (m00 - q) * invP;
  const b11 = (m11 - q) * invP;
  const b22 = (m22 - q) * invP;
  const b01 = m01 * invP;
  const b02 = m02 * invP;
  const b12 = m12 * invP;

  const detB =
    b00 * (b11 * b22 - b12 * b12) -
    b01 * (b01 * b22 - b12 * b02) +
    b02 * (b01 * b12 - b11 * b02);
  const r = Math.max(-1, Math.min(1, detB / 2));
  const phi = Math.acos(r) / 3;

  const eig1 = q + 2 * p * Math.cos(phi);
  const eig3 = q + 2 * p * Math.cos(phi + (2 * Math.PI) / 3);
  const eig2 = 3 * q - eig1 - eig3;
  const eigs = [eig1, eig2, eig3].sort((a, b) => a - b);
  return [
    Math.sqrt(Math.max(0, eigs[0])),
    Math.sqrt(Math.max(0, eigs[1])),
    Math.sqrt(Math.max(0, eigs[2])),
  ];
}

/**
 * Gaussian elimination with partial pivoting for small dense systems `A * x = b`.
 * Returns null if the system is singular.
 */
export function solveLinearSystem(A: number[][], b: number[]): number[] | null {
  const n = b.length;
  if (n === 0) return [];
  const M = A.map((row, i) => [...row, b[i]]);

  for (let col = 0; col < n; col++) {
    let pivotRow = col;
    let maxAbs = Math.abs(M[col][col]);
    for (let r = col + 1; r < n; r++) {
      const val = Math.abs(M[r][col]);
      if (val > maxAbs) {
        maxAbs = val;
        pivotRow = r;
      }
    }
    if (!Number.isFinite(maxAbs) || maxAbs < 1e-12) {
      return null;
    }
    if (pivotRow !== col) {
      const tmp = M[col];
      M[col] = M[pivotRow];
      M[pivotRow] = tmp;
    }
    const pivot = M[col][col];
    for (let r = col + 1; r < n; r++) {
      const factor = M[r][col] / pivot;
      if (factor === 0) continue;
      for (let c = col; c <= n; c++) {
        M[r][c] -= factor * M[col][c];
      }
    }
  }

  const x = new Array<number>(n).fill(0);
  for (let r = n - 1; r >= 0; r--) {
    let sum = M[r][n];
    for (let c = r + 1; c < n; c++) {
      sum -= M[r][c] * x[c];
    }
    const diag = M[r][r];
    if (!Number.isFinite(diag) || Math.abs(diag) < 1e-12) return null;
    x[r] = sum / diag;
  }
  return x;
}

function unwrapAngleNear(angle: number, reference: number): number {
  return reference + Math.atan2(Math.sin(angle - reference), Math.cos(angle - reference));
}

function buildMultiStartSeeds(
  seed0: number[],
  activeJointIds: JointId[],
  joints: Record<JointId, JointDef>,
): number[][] {
  const n = activeJointIds.length;
  const seeds: number[][] = [];
  if (n === 0) return seeds;

  const pushUnique = (candidate: number[]) => {
    const clamped = candidate.map((val, idx) => clampAngle(val, joints[activeJointIds[idx]]));
    const isDuplicate = seeds.some((existing) =>
      existing.every((v, idx) => Math.abs(v - clamped[idx]) < 0.08),
    );
    const matchesSeed0 = clamped.every((v, idx) => Math.abs(v - seed0[idx]) < 0.08);
    if (!isDuplicate && !matchesSeed0 && seeds.length < 8) {
      seeds.push(clamped);
    }
  };

  if (n === 1) {
    pushUnique([seed0[0] + Math.PI]);
    pushUnique([seed0[0] + Math.PI / 2]);
    pushUnique([seed0[0] - Math.PI / 2]);
    return seeds;
  }

  if (n >= 3) {
    const elbowFlipPlus = [...seed0];
    elbowFlipPlus[2] = seed0[2] + Math.PI / 2;
    pushUnique(elbowFlipPlus);

    const elbowFlipMinus = [...seed0];
    elbowFlipMinus[2] = seed0[2] - Math.PI / 2;
    pushUnique(elbowFlipMinus);

    const yawElbowFlip = [...seed0];
    yawElbowFlip[0] = seed0[0] + Math.PI;
    yawElbowFlip[2] = seed0[2] + Math.PI / 2;
    pushUnique(yawElbowFlip);
  }

  const j1Candidates = [0, Math.PI / 2, -Math.PI / 2, Math.PI];
  for (const j1 of j1Candidates) {
    const s = [...seed0];
    s[0] = seed0[0] + Math.PI;
    s[1] = j1;
    pushUnique(s);
  }
  for (const j1 of j1Candidates) {
    const s = [...seed0];
    s[1] = j1;
    pushUnique(s);
  }
  return seeds;
}

interface LocalSolveResult {
  theta: number[];
  eePos: Vec3;
  errNorm: number;
  iterations: number;
}

/**
 * Solves position-only inverse kinematics using Levenberg-Marquardt Damped Least Squares
 * directly against `computeForwardKinematics` so transmissions, directions, offsets, and
 * joint limits stay 100% consistent with Layer 4 FK.
 */
export function solveInverseKinematics(params: IkSolveParams): IkSolveResult {
  const { placements, joints, transmissions, endEffector, targetPositionWorld, options } = params;
  const maxIterations = options?.maxIterations ?? DEFAULT_MAX_ITERATIONS;
  const positionToleranceM = options?.positionToleranceM ?? DEFAULT_POSITION_TOLERANCE_M;
  const dampingLambda = options?.dampingLambda ?? DEFAULT_DAMPING_LAMBDA;
  const maxStepRad = options?.maxStepRad ?? DEFAULT_MAX_STEP_RAD;
  const multiStart = options?.multiStart ?? false;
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
      solverUsed: 'numerical_dls',
    };
  }

  const drivingIds = getDrivingJointIds(
    endEffector.componentId,
    placements,
    joints,
    transmissions,
  );
  const activeJointIds = options?.activeJointIds
    ? drivingIds.filter((id) => options.activeJointIds!.includes(id))
    : drivingIds;

  const baseFk = computeForwardKinematics(placements, joints, transmissions, model);
  const basePose = computeEndEffectorWorldPose(
    placements,
    baseFk.effectiveLocalTransforms,
    endEffector,
  );
  const basePos: Vec3 = basePose?.position ?? [0, 0, 0];

  if (activeJointIds.length === 0) {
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
      message: 'No configured joints drive the selected end-effector component.',
      solverUsed: 'numerical_dls',
    };
  }

  const n = activeJointIds.length;
  const evalAngles = (outputAngles: number[]) => {
    const tempJoints: Record<JointId, JointDef> = { ...joints };
    for (let i = 0; i < n; i++) {
      const jid = activeJointIds[i];
      const joint = joints[jid];
      const tx = transmissions[joint.transmissionId!];
      const motorAngleRad = model.invertOutputAngle(outputAngles[i], {
        ratio: tx.ratio,
        direction: joint.direction,
        zeroOffsetRad: joint.zeroOffset,
      });
      tempJoints[jid] = { ...joint, motorAngleRad };
    }
    const fk = computeForwardKinematics(placements, tempJoints, transmissions, model);
    const pose = computeEndEffectorWorldPose(
      placements,
      fk.effectiveLocalTransforms,
      endEffector,
    );
    return {
      eePos: pose?.position ?? basePos,
      jointWorldAxes: fk.jointWorldAxes,
    };
  };

  const runLocalSolve = (seed: number[]): LocalSolveResult => {
    let theta = seed.map((a, i) => clampAngle(a, joints[activeJointIds[i]]));
    let evalState = evalAngles(theta);
    let errVec: Vec3 = [
      targetPositionWorld[0] - evalState.eePos[0],
      targetPositionWorld[1] - evalState.eePos[1],
      targetPositionWorld[2] - evalState.eePos[2],
    ];
    let errNorm = Math.hypot(errVec[0], errVec[1], errVec[2]);
    let lambda = dampingLambda;
    let iterations = 0;

    for (let iter = 0; iter < maxIterations; iter++) {
      iterations = iter + 1;
      if (errNorm <= positionToleranceM) break;

      const J = computePositionJacobian(evalState.eePos, activeJointIds, evalState.jointWorldAxes);
      const sigmas = computeJacobianSingularValues(J);
      const effSigma = n >= 3 ? sigmas[0] : n === 2 ? sigmas[1] : sigmas[2];
      // Adaptive singularity-robust damping prevents violent steps near singularities
      const lambdaEff = Math.max(
        lambda,
        effSigma < 0.04 ? 0.08 * (1 - effSigma / 0.04) : 0,
      );

      // Build normal equations: A = J^T * J + lambdaEff^2 * I_n, rhs = J^T * errVec
      const lambdaSq = lambdaEff * lambdaEff;
      const A: number[][] = Array.from({ length: n }, () => new Array<number>(n).fill(0));
      const rhs = new Array<number>(n).fill(0);

      for (let r = 0; r < n; r++) {
        rhs[r] = J[0][r] * errVec[0] + J[1][r] * errVec[1] + J[2][r] * errVec[2];
        for (let c = 0; c < n; c++) {
          A[r][c] = J[0][r] * J[0][c] + J[1][r] * J[1][c] + J[2][r] * J[2][c];
        }
        A[r][r] += lambdaSq;
      }

      const dTheta = solveLinearSystem(A, rhs);
      if (!dTheta) {
        lambda = Math.min(lambda * 4, 10);
        if (lambda >= 10) break;
        continue;
      }

      let maxAbsStep = 0;
      let stepNormSq = 0;
      for (let i = 0; i < n; i++) {
        if (!Number.isFinite(dTheta[i])) {
          maxAbsStep = NaN;
          break;
        }
        maxAbsStep = Math.max(maxAbsStep, Math.abs(dTheta[i]));
        stepNormSq += dTheta[i] * dTheta[i];
      }
      if (!Number.isFinite(maxAbsStep) || Math.sqrt(stepNormSq) < 1e-9) {
        break;
      }

      if (maxAbsStep > maxStepRad) {
        const scale = maxStepRad / maxAbsStep;
        for (let i = 0; i < n; i++) dTheta[i] *= scale;
      }

      const candTheta = theta.map((t, i) => clampAngle(t + dTheta[i], joints[activeJointIds[i]]));
      const candEval = evalAngles(candTheta);
      const candErrVec: Vec3 = [
        targetPositionWorld[0] - candEval.eePos[0],
        targetPositionWorld[1] - candEval.eePos[1],
        targetPositionWorld[2] - candEval.eePos[2],
      ];
      const candErr = Math.hypot(candErrVec[0], candErrVec[1], candErrVec[2]);

      if (candErr < errNorm - 1e-9) {
        theta = candTheta;
        evalState = candEval;
        errVec = candErrVec;
        errNorm = candErr;
        lambda = Math.max(lambda / 2.5, 1e-4);
      } else {
        lambda = Math.min(lambda * 4, 10);
        if (lambda >= 10) break;
      }
    }

    return { theta, eePos: evalState.eePos, errNorm, iterations };
  };

  const seed0 = activeJointIds.map((jid) => baseFk.jointStates[jid].outputAngleRad);
  const seedDist = (theta: number[]): number => {
    let sumSq = 0;
    for (let i = 0; i < n; i++) {
      const joint = joints[activeJointIds[i]];
      const d =
        joint.limits == null
          ? Math.atan2(Math.sin(theta[i] - seed0[i]), Math.cos(theta[i] - seed0[i]))
          : theta[i] - seed0[i];
      sumSq += d * d;
    }
    return Math.sqrt(sumSq);
  };

  let best = runLocalSolve(seed0);
  let bestDist = seedDist(best.theta);
  let totalIterations = best.iterations;

  if (multiStart && best.errNorm > positionToleranceM) {
    const extraSeeds = buildMultiStartSeeds(seed0, activeJointIds, joints);
    for (const seed of extraSeeds) {
      const candidate = runLocalSolve(seed);
      totalIterations += candidate.iterations;
      const candDist = seedDist(candidate.theta);
      const bestReached = best.errNorm <= positionToleranceM;
      const candReached = candidate.errNorm <= positionToleranceM;
      if (candReached && !bestReached) {
        best = candidate;
        bestDist = candDist;
      } else if (candReached && bestReached) {
        if (candDist < bestDist - 1e-6) {
          best = candidate;
          bestDist = candDist;
        }
      } else if (candidate.errNorm < best.errNorm - 1e-6) {
        best = candidate;
        bestDist = candDist;
      }
    }
  }

  // Unwrap continuous joints to the shortest branch from seed0
  const solvedOutputAnglesRad: Partial<Record<JointId, number>> = {};
  const solvedMotorAnglesRad: Partial<Record<JointId, number>> = {};
  const clampedJointIds: JointId[] = [];

  for (let i = 0; i < n; i++) {
    const jid = activeJointIds[i];
    const joint = joints[jid];
    const tx = transmissions[joint.transmissionId!];
    const outAngle =
      joint.limits == null
        ? unwrapAngleNear(best.theta[i], seed0[i])
        : clampAngle(best.theta[i], joint);

    solvedOutputAnglesRad[jid] = outAngle;
    solvedMotorAnglesRad[jid] = model.invertOutputAngle(outAngle, {
      ratio: tx.ratio,
      direction: joint.direction,
      zeroOffsetRad: joint.zeroOffset,
    });

    if (isAtLimit(outAngle, joint)) {
      clampedJointIds.push(jid);
    }
  }

  const errMm = best.errNorm * 1000;
  let status: IkStatus;
  let reachable = false;
  let message: string;

  if (best.errNorm <= positionToleranceM) {
    status = 'reached';
    reachable = true;
    message = `Reached target within ${errMm.toFixed(2)} mm (${totalIterations} iter).`;
  } else if (clampedJointIds.length > 0) {
    status = 'limit_clamped';
    message = `Stopped at joint limit (${clampedJointIds.join(', ')}), residual ${errMm.toFixed(1)} mm.`;
  } else {
    status = 'unreachable';
    if (n < 3) {
      message = `${n}-DOF constrains reach to a ${n === 2 ? 'surface' : 'curve'}; showing closest reachable pose (${errMm.toFixed(1)} mm away).`;
    } else {
      message = `Target outside reachable workspace; showing closest pose (${errMm.toFixed(1)} mm away).`;
    }
  }

  return {
    status,
    reachable,
    activeJointIds,
    solvedOutputAnglesRad,
    solvedMotorAnglesRad,
    achievedPositionWorld: best.eePos,
    targetPositionWorld: [...targetPositionWorld],
    positionErrorM: best.errNorm,
    iterations: totalIterations,
    clampedJointIds,
    message,
    solverUsed: 'numerical_dls',
  };
}
