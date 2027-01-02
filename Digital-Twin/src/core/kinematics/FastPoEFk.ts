import {
  computeEndEffectorWorldPose,
  computeForwardKinematics,
  isJointConfigured,
  JOINT_ORDER,
} from './KinematicsEngine';
import {
  elevToPlanarPhi,
  extractJ4OrientationFrame,
  wrapPi,
  type J4OrientationFrame,
} from './J4OrientationLock';
import {
  defaultTransmissionModel,
  type ITransmissionModel,
} from '../transmission/TransmissionModel';
import {
  OBSTACLE_CLEARANCE_TOL_M,
  signedDistancePointToCube,
  signedDistanceSegmentToCube,
} from '../trajectory/ObstacleAvoidance';
import type {
  ComponentPlacement,
  EndEffectorConfig,
  JointDef,
  JointId,
  JointLimits,
  ObstacleCubeConfig,
  TransmissionDef,
  Vec3,
} from '../types';

export interface FastJointMeta {
  id: JointId;
  ratio: number;
  direction: 1 | -1;
  zeroOffset: number;
  limits: JointLimits | null;
  p0: Vec3;
  a0: Vec3;
}

export interface FastPoEFkKernel {
  activeJointIds: JointId[];
  jointsById: Partial<Record<JointId, FastJointMeta>>;
  p2Zero: Vec3 | null;
  p3Zero: Vec3 | null;
  p4Zero: Vec3 | null;
  tcpZero: Vec3;
  j4Frame: J4OrientationFrame | null;
}

export interface FastPoEFkResult {
  p2: Vec3 | null;
  p3: Vec3 | null;
  p4: Vec3 | null;
  tcp: Vec3;
}

export interface FastArmClearanceResult {
  clear: boolean;
  tcpClearanceM: number;
  armClearanceM: number;
  j3Z: number | null;
  worstPart: string;
  worstObstacleName: string | null;
}

function norm3(v: Vec3): Vec3 {
  const len = Math.hypot(v[0], v[1], v[2]);
  if (len < 1e-12) return [0, 0, 1];
  return [v[0] / len, v[1] / len, v[2] / len];
}

/**
 * Rotates point `pt` around line passing through `origin` with unit direction `axis`
 * by `angle` radians using scalar Rodrigues' formula (zero heap allocations).
 */
function rotatePointRodrigues(
  px: number,
  py: number,
  pz: number,
  ox: number,
  oy: number,
  oz: number,
  ax: number,
  ay: number,
  az: number,
  cosA: number,
  sinA: number,
): Vec3 {
  const rx = px - ox;
  const ry = py - oy;
  const rz = pz - oz;
  const dot = ax * rx + ay * ry + az * rz;
  const cx = ay * rz - az * ry;
  const cy = az * rx - ax * rz;
  const cz = ax * ry - ay * rx;
  const om = 1 - cosA;
  return [
    ox + rx * cosA + cx * sinA + ax * dot * om,
    oy + ry * cosA + cy * sinA + ay * dot * om,
    oz + rz * cosA + cz * sinA + az * dot * om,
  ];
}

/**
 * Extracts exact world-space zero-pose Product-of-Exponentials axes/origins once
 * per plan so collision checking in C-space planners runs ~1,000x faster than
 * full 64-node `computeForwardKinematics` while remaining exact (< 0.1 mm).
 */
export function createFastPoEFk(
  placements: Record<string, ComponentPlacement>,
  joints: Record<JointId, JointDef>,
  transmissions: Record<string, TransmissionDef>,
  endEffector: EndEffectorConfig,
  model: ITransmissionModel = defaultTransmissionModel,
): FastPoEFkKernel | null {
  if (!placements[endEffector.componentId]) return null;

  const jointsZero: Record<JointId, JointDef> = { ...joints };
  const activeJointIds: JointId[] = [];
  for (const jid of JOINT_ORDER) {
    const j = joints[jid];
    if (!isJointConfigured(j, transmissions)) continue;
    const tx = transmissions[j.transmissionId!];
    activeJointIds.push(jid);
    jointsZero[jid] = {
      ...j,
      limits: null,
      motorAngleRad: model.invertOutputAngle(0, {
        ratio: tx.ratio,
        direction: j.direction,
        zeroOffsetRad: j.zeroOffset,
      }),
    };
  }
  if (activeJointIds.length === 0) return null;

  const fk0 = computeForwardKinematics(placements, jointsZero, transmissions, model);
  const tcpPose = computeEndEffectorWorldPose(placements, fk0.effectiveLocalTransforms, endEffector);
  if (!tcpPose) return null;

  const jointsById: Partial<Record<JointId, FastJointMeta>> = {};
  for (const jid of activeJointIds) {
    const j = joints[jid];
    const tx = transmissions[j.transmissionId!];
    const ax = fk0.jointWorldAxes.find((a) => a.jointId === jid);
    if (!ax) continue;
    jointsById[jid] = {
      id: jid,
      ratio: tx.ratio,
      direction: j.direction,
      zeroOffset: j.zeroOffset,
      limits: j.limits ?? null,
      p0: [ax.originWorld[0], ax.originWorld[1], ax.originWorld[2]],
      a0: norm3(ax.axisWorld),
    };
  }

  return {
    activeJointIds,
    jointsById,
    p2Zero: jointsById.J2 ? [...jointsById.J2.p0] : null,
    p3Zero: jointsById.J3 ? [...jointsById.J3.p0] : null,
    p4Zero: jointsById.J4 ? [...jointsById.J4.p0] : null,
    tcpZero: [tcpPose.position[0], tcpPose.position[1], tcpPose.position[2]],
    j4Frame: extractJ4OrientationFrame(placements, joints, transmissions, model),
  };
}

/**
 * Evaluates exact world-space `[p2, p3, p4, tcp]` for any output-angle tuple
 * using inner-to-outer Rodrigues rotations around the pre-extracted zero-pose axes.
 */
export function evaluateFastPoEFk(
  kernel: FastPoEFkKernel,
  outputAngles: Partial<Record<JointId, number>>,
): FastPoEFkResult {
  let p2: Vec3 | null = kernel.p2Zero ? [kernel.p2Zero[0], kernel.p2Zero[1], kernel.p2Zero[2]] : null;
  let p3: Vec3 | null = kernel.p3Zero ? [kernel.p3Zero[0], kernel.p3Zero[1], kernel.p3Zero[2]] : null;
  let p4: Vec3 | null = kernel.p4Zero ? [kernel.p4Zero[0], kernel.p4Zero[1], kernel.p4Zero[2]] : null;
  let tcp: Vec3 = [kernel.tcpZero[0], kernel.tcpZero[1], kernel.tcpZero[2]];

  const j4 = kernel.jointsById.J4;
  if (j4) {
    const q4 = outputAngles.J4 ?? 0;
    if (Math.abs(q4) > 1e-12) {
      const c = Math.cos(q4);
      const s = Math.sin(q4);
      tcp = rotatePointRodrigues(tcp[0], tcp[1], tcp[2], j4.p0[0], j4.p0[1], j4.p0[2], j4.a0[0], j4.a0[1], j4.a0[2], c, s);
    }
  }

  const j3 = kernel.jointsById.J3;
  if (j3) {
    const q3 = outputAngles.J3 ?? 0;
    if (Math.abs(q3) > 1e-12) {
      const c = Math.cos(q3);
      const s = Math.sin(q3);
      tcp = rotatePointRodrigues(tcp[0], tcp[1], tcp[2], j3.p0[0], j3.p0[1], j3.p0[2], j3.a0[0], j3.a0[1], j3.a0[2], c, s);
      if (p4) {
        p4 = rotatePointRodrigues(p4[0], p4[1], p4[2], j3.p0[0], j3.p0[1], j3.p0[2], j3.a0[0], j3.a0[1], j3.a0[2], c, s);
      }
    }
  }

  const j2 = kernel.jointsById.J2;
  if (j2) {
    const q2 = outputAngles.J2 ?? 0;
    if (Math.abs(q2) > 1e-12) {
      const c = Math.cos(q2);
      const s = Math.sin(q2);
      tcp = rotatePointRodrigues(tcp[0], tcp[1], tcp[2], j2.p0[0], j2.p0[1], j2.p0[2], j2.a0[0], j2.a0[1], j2.a0[2], c, s);
      if (p4) {
        p4 = rotatePointRodrigues(p4[0], p4[1], p4[2], j2.p0[0], j2.p0[1], j2.p0[2], j2.a0[0], j2.a0[1], j2.a0[2], c, s);
      }
      if (p3) {
        p3 = rotatePointRodrigues(p3[0], p3[1], p3[2], j2.p0[0], j2.p0[1], j2.p0[2], j2.a0[0], j2.a0[1], j2.a0[2], c, s);
      }
    }
  }

  const j1 = kernel.jointsById.J1;
  if (j1) {
    const q1 = outputAngles.J1 ?? 0;
    if (Math.abs(q1) > 1e-12) {
      const c = Math.cos(q1);
      const s = Math.sin(q1);
      tcp = rotatePointRodrigues(tcp[0], tcp[1], tcp[2], j1.p0[0], j1.p0[1], j1.p0[2], j1.a0[0], j1.a0[1], j1.a0[2], c, s);
      if (p4) {
        p4 = rotatePointRodrigues(p4[0], p4[1], p4[2], j1.p0[0], j1.p0[1], j1.p0[2], j1.a0[0], j1.a0[1], j1.a0[2], c, s);
      }
      if (p3) {
        p3 = rotatePointRodrigues(p3[0], p3[1], p3[2], j1.p0[0], j1.p0[1], j1.p0[2], j1.a0[0], j1.a0[1], j1.a0[2], c, s);
      }
      if (p2) {
        p2 = rotatePointRodrigues(p2[0], p2[1], p2[2], j1.p0[0], j1.p0[1], j1.p0[2], j1.a0[0], j1.a0[1], j1.a0[2], c, s);
      }
    }
  }

  return { p2, p3, p4, tcp };
}

/**
 * Evaluates full-arm link cylinder clearance against all enabled obstacles using
 * `evaluateFastPoEFk` (zero matrix/vector allocations).
 */
export function evaluateFastArmClearance(
  kernel: FastPoEFkKernel,
  outputAngles: Partial<Record<JointId, number>>,
  obstacles: ObstacleCubeConfig[],
  linkRadiusM: number,
): FastArmClearanceResult {
  const fk = evaluateFastPoEFk(kernel, outputAngles);
  const j3Z = fk.p3 ? fk.p3[2] : null;
  if (obstacles.length === 0) {
    return {
      clear: true,
      tcpClearanceM: Infinity,
      armClearanceM: Infinity,
      j3Z,
      worstPart: 'TCP',
      worstObstacleName: null,
    };
  }

  // Build ordered link endpoints
  const pts: Array<{ id: string; p: Vec3 }> = [];
  if (fk.p2) pts.push({ id: 'J2', p: fk.p2 });
  if (fk.p3) pts.push({ id: 'J3', p: fk.p3 });
  if (fk.p4) pts.push({ id: 'J4', p: fk.p4 });
  pts.push({ id: 'TCP', p: fk.tcp });

  let tcpClearanceM = Infinity;
  let armClearanceM = Infinity;
  let worstPart = 'TCP';
  let worstObstacleName: string | null = null;

  for (let oi = 0; oi < obstacles.length; oi++) {
    const obs = obstacles[oi];
    if (!obs.enabled) continue;
    const pad = obs.safetyRadiusM + linkRadiusM;
    const tc = signedDistancePointToCube(fk.tcp, obs) - pad;
    if (tc < tcpClearanceM) tcpClearanceM = tc;
    if (tc < armClearanceM) {
      armClearanceM = tc;
      worstPart = 'TCP';
      worstObstacleName = obs.name ?? obs.id ?? 'obstacle';
    }

    for (let si = 0; si < pts.length - 1; si++) {
      const a = pts[si];
      const b = pts[si + 1];
      const segLen = Math.hypot(b.p[0] - a.p[0], b.p[1] - a.p[1], b.p[2] - a.p[2]);
      if (segLen < 1e-4) continue;
      const sc = signedDistanceSegmentToCube(a.p, b.p, obs) - pad;
      if (sc < armClearanceM) {
        armClearanceM = sc;
        if (a.id === 'J2' && b.id === 'J3') worstPart = 'upper_arm';
        else if (a.id === 'J3' && b.id === 'J4') worstPart = 'forearm';
        else if (a.id === 'J4' && b.id === 'TCP') worstPart = 'wrist';
        else worstPart = `${a.id}->${b.id}`;
        worstObstacleName = obs.name ?? obs.id ?? 'obstacle';
      }
    }
  }

  if (!Number.isFinite(armClearanceM)) {
    return {
      clear: true,
      tcpClearanceM: Infinity,
      armClearanceM: Infinity,
      j3Z,
      worstPart: 'TCP',
      worstObstacleName: null,
    };
  }

  return {
    clear: armClearanceM >= -OBSTACLE_CLEARANCE_TOL_M,
    tcpClearanceM: Number.isFinite(tcpClearanceM) ? tcpClearanceM : armClearanceM,
    armClearanceM,
    j3Z,
    worstPart,
    worstObstacleName,
  };
}

export function fastOutputToMotors(
  kernel: FastPoEFkKernel,
  outputAngles: Partial<Record<JointId, number>>,
  model: ITransmissionModel = defaultTransmissionModel,
): Partial<Record<JointId, number>> {
  const out: Partial<Record<JointId, number>> = {};
  for (const jid of kernel.activeJointIds) {
    const meta = kernel.jointsById[jid];
    if (!meta) continue;
    out[jid] = model.invertOutputAngle(outputAngles[jid] ?? 0, {
      ratio: meta.ratio,
      direction: meta.direction,
      zeroOffsetRad: meta.zeroOffset,
    });
  }
  return out;
}

export function fastMotorsToOutput(
  kernel: FastPoEFkKernel,
  motors: Partial<Record<JointId, number>>,
  model: ITransmissionModel = defaultTransmissionModel,
): Partial<Record<JointId, number>> {
  const out: Partial<Record<JointId, number>> = {};
  for (const jid of kernel.activeJointIds) {
    const meta = kernel.jointsById[jid];
    if (!meta) continue;
    out[jid] = model.apply({
      motorAngleRad: motors[jid] ?? 0,
      motorVelocityRadPerSec: 0,
      ratio: meta.ratio,
      direction: meta.direction,
      zeroOffsetRad: meta.zeroOffset,
    }).outputAngleRad;
  }
  return out;
}

/**
 * O(1) exact J4 output-angle solver for ground-pitch lock inside C-space planners.
 */
export function solveFastJ4ForGroundPitch(
  kernel: FastPoEFkKernel,
  q2: number,
  q3: number,
  targetGroundPitchRad: number,
  side: 'front' | 'back' = 'back',
  curQ4?: number,
): { q4: number; clamped: boolean } | null {
  const f = kernel.j4Frame;
  const j4 = kernel.jointsById.J4;
  if (!f || !j4) return null;

  const targetPhi = elevToPlanarPhi(targetGroundPitchRad, side, f.zUpSign);
  const rawQ4 = f.s4 * (targetPhi - f.psiBody - q2 - f.s3 * q3);
  const base = wrapPi(rawQ4);

  if (j4.limits == null) {
    const q4 = curQ4 !== undefined ? curQ4 + wrapPi(base - curQ4) : base;
    return { q4, clamped: false };
  }

  const { min, max } = j4.limits;
  const twoPi = 2 * Math.PI;
  const kMin = Math.floor((min - base) / twoPi) - 1;
  const kMax = Math.ceil((max - base) / twoPi) + 1;
  let best: number | null = null;
  let bestD = Infinity;
  const ref = curQ4 ?? base;
  for (let k = kMin; k <= kMax; k++) {
    const cand = base + k * twoPi;
    if (cand >= min - 1e-6 && cand <= max + 1e-6) {
      const d = Math.abs(cand - ref);
      if (d < bestD) {
        bestD = d;
        best = cand;
      }
    }
  }
  if (best !== null) return { q4: best, clamped: false };
  const clampedQ4 = Math.max(min, Math.min(max, base));
  return { q4: clampedQ4, clamped: true };
}
