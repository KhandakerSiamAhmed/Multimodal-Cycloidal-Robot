import {
  computeEndEffectorWorldPose,
  computeForwardKinematics,
  isJointConfigured,
} from '../kinematics/KinematicsEngine';
import {
  extract4DofGeometry,
  solveAnalytical4DofIk,
} from '../kinematics/AnalyticalIk4Dof';
import {
  extract3DofGeometry,
  solveAnalytical3DofIk,
} from '../kinematics/AnalyticalIk3Dof';
import {
  getDrivingJointIds,
  solveInverseKinematics,
} from '../kinematics/InverseKinematicsSolver';
import { detectJ4AzimuthSide } from '../kinematics/J4OrientationLock';
import {
  assessPoseSingularity,
  checkJointStepSmoothness,
  isEscapingSingularity,
  planSmoothIkMotion,
} from '../kinematics/SingularityGuard';
import {
  defaultTransmissionModel,
  radPerSecToRpm,
  type ITransmissionModel,
} from '../transmission/TransmissionModel';
import {
  computeCumulativeArcLength,
  computeMinimumJerkDuration,
  computeMonotoneSlopes,
  computeTrapezoidalTiming,
  evaluateMonotoneHermiteWithDerivative,
  evaluateSepticProfile,
  evaluateTrapezoidalProfile,
  SEPTIC_MAX_D2S,
  SEPTIC_MAX_D3S,
  SEPTIC_MAX_DS,
} from './SmoothProfile';
import type {
  ComponentPlacement,
  EndEffectorConfig,
  IkBranchPreference,
  IkPitchMode,
  IkSolverMode,
  JointAngleLimitPreview,
  JointAngleStats,
  JointDef,
  JointId,
  JointLimits,
  MotionProfileType,
  MotorRpmStats,
  PathJointAngleLimit,
  PickPlaceMotionLimits,
  PickPlacePhase,
  PickPlacePhaseSegment,
  PickPlacePlan,
  PickPlaceTcpSample,
  TransmissionDef,
  Vec3,
} from '../types';

export const DEFAULT_PICK_WORLD_M: Vec3 = [0.2, -0.18, 0.08]; // 200, -180, 80 mm
export const DEFAULT_PLACE_WORLD_M: Vec3 = [-0.18, -0.18, 0.08]; // -180, -180, 80 mm
export const DEFAULT_LIFT_HEIGHT_M = 0.08; // 80 mm
export const DEFAULT_DWELL_SEC = 0.35; // 350 ms hold at pick/place
export const DEFAULT_MOTION_LIMITS: PickPlaceMotionLimits = {
  maxOutputSpeedRadPerSec: 1.2,
  maxOutputAccelRadPerSec2: 1.8,
  maxOutputJerkRadPerSec3: 5.0,
};

export const DEFAULT_MOTOR_MAX_RPM_LIMITS: Record<JointId, number> = {
  J1: 180,
  J2: 250,
  J3: 250,
  J4: 60,
};

export const PATH_JOINT_ANGLE_SLIDER_MIN_DEG = -360;
export const PATH_JOINT_ANGLE_SLIDER_MAX_DEG = 360;

export const DEFAULT_PATH_JOINT_ANGLE_LIMIT: PathJointAngleLimit = {
  enabled: false,
  minDeg: -180,
  maxDeg: 180,
};

export function createDefaultPathJointAngleLimits(): Record<JointId, PathJointAngleLimit> {
  return {
    J1: { ...DEFAULT_PATH_JOINT_ANGLE_LIMIT },
    J2: { ...DEFAULT_PATH_JOINT_ANGLE_LIMIT },
    J3: { ...DEFAULT_PATH_JOINT_ANGLE_LIMIT },
    J4: { ...DEFAULT_PATH_JOINT_ANGLE_LIMIT },
  };
}

export function createEmptyJointAngleStats(): Record<JointId, JointAngleStats> {
  return {
    J1: { minDeg: 0, maxDeg: 0 },
    J2: { minDeg: 0, maxDeg: 0 },
    J3: { minDeg: 0, maxDeg: 0 },
    J4: { minDeg: 0, maxDeg: 0 },
  };
}

/**
 * Returns a temporary joint map with the previewed joint placed at the exact
 * requested output angle (in degrees), bypassing Layer 4 mechanical limits so
 * the user can inspect any angle while adjusting path limits without mutating
 * the robot's real/start joint state.
 */
export function applyJointAngleLimitPreview(
  joints: Record<JointId, JointDef>,
  transmissions: Record<string, TransmissionDef>,
  preview: JointAngleLimitPreview | null,
  model: ITransmissionModel = defaultTransmissionModel,
): Record<JointId, JointDef> {
  if (!preview || !Number.isFinite(preview.angleDeg)) return joints;
  const joint = joints[preview.jointId];
  const tx = joint?.transmissionId ? transmissions[joint.transmissionId] : undefined;
  if (!joint || !tx || !isJointConfigured(joint, transmissions)) return joints;

  const angleRad = (preview.angleDeg * Math.PI) / 180;
  const motorAngleRad = model.invertOutputAngle(angleRad, {
    ratio: tx.ratio,
    direction: joint.direction,
    zeroOffsetRad: joint.zeroOffset,
  });

  return {
    ...joints,
    [preview.jointId]: {
      ...joint,
      limits: null,
      motorAngleRad,
    },
  };
}

const RAD_TO_DEG = 180 / Math.PI;

const BASE_AXIS_TRANSIT_CLEARANCE_M = 0.055; // 55 mm horizontal clearance for curved Bezier transit
const MIN_BEZIER_XY_DIST_M = 0.02;
const BEZIER_SAMPLE_SPACING_M = 0.008;
const MIN_MOVE_DIST_M = 0.001;
const TCP_SAMPLE_INTERVAL_SEC = 0.035;
const MAX_TCP_SAMPLES = 280;

const PHASE_LABELS: Record<PickPlacePhase, string> = {
  approach_pick: 'Approach Pick',
  descend_pick: 'Descend to Pick',
  pick_dwell: 'Pick Dwell',
  lift_pick: 'Lift from Pick',
  transit: 'Transit',
  descend_place: 'Descend to Place',
  place_dwell: 'Place Dwell',
  retreat_place: 'Retreat',
};

export interface PickPlacePlanParams {
  placements: Record<string, ComponentPlacement>;
  joints: Record<JointId, JointDef>;
  transmissions: Record<string, TransmissionDef>;
  endEffector: EndEffectorConfig;
  pickWorld: Vec3;
  placeWorld: Vec3;
  liftHeightM?: number;
  dwellSec?: number;
  returnToApproach?: boolean;
  motionLimits?: PickPlaceMotionLimits;
  solverMode: IkSolverMode;
  pitchMode: IkPitchMode;
  targetPitchRad: number;
  branchPreference: IkBranchPreference;
  preferredBranchKey?: string | null;
  j4LockEnabled?: boolean;
  j4LockedAngleDeg?: number;
  enforceSafePosture?: boolean;
  profileType?: MotionProfileType;
  motorMaxRpmLimits?: Partial<Record<JointId, number>>;
  jointAngleLimits?: Partial<Record<JointId, JointLimits | null>>;
  model?: ITransmissionModel;
}

export interface EvaluatedPickPlacePose {
  motorAnglesRad: Partial<Record<JointId, number>>;
  motorVelocitiesRadPerSec: Partial<Record<JointId, number>>;
  motorRpm: Record<JointId, number>;
  phase: PickPlacePhase;
  phaseLabel: string;
  clampedTimeSec: number;
  normalizedProgress: number;
}

export function createEmptyMotorRpm(): Record<JointId, number> {
  return { J1: 0, J2: 0, J3: 0, J4: 0 };
}

export function createEmptyMotorRpmStats(): Record<JointId, MotorRpmStats> {
  return {
    J1: { minRpm: 0, maxRpm: 0, peakAbsRpm: 0 },
    J2: { minRpm: 0, maxRpm: 0, peakAbsRpm: 0 },
    J3: { minRpm: 0, maxRpm: 0, peakAbsRpm: 0 },
    J4: { minRpm: 0, maxRpm: 0, peakAbsRpm: 0 },
  };
}

export function doMotorAnglesMatch(
  joints: Record<JointId, JointDef>,
  targetMotors: Partial<Record<JointId, number>>,
  transmissions: Record<string, TransmissionDef>,
  activeJointIds: JointId[],
  outputToleranceRad = 0.005,
): boolean {
  for (const jid of activeJointIds) {
    const expected = targetMotors[jid];
    if (expected === undefined || !Number.isFinite(expected)) continue;
    const j = joints[jid];
    const tx = j?.transmissionId ? transmissions[j.transmissionId] : undefined;
    const ratio = tx ? Math.max(tx.ratio, 1e-6) : 1;
    if (Math.abs(j.motorAngleRad - expected) / ratio > outputToleranceRad) {
      return false;
    }
  }
  return true;
}

function dist3(a: Vec3, b: Vec3): number {
  return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

/** Closest horizontal distance from the origin (J1 base axis) to segment AB in XY. */
function segmentToOriginDistXY(a: Vec3, b: Vec3): number {
  const vx = b[0] - a[0];
  const vy = b[1] - a[1];
  const lenSq = vx * vx + vy * vy;
  if (lenSq <= 1e-12) return Math.hypot(a[0], a[1]);
  const t = Math.max(0, Math.min(1, -(a[0] * vx + a[1] * vy) / lenSq));
  return Math.hypot(a[0] + t * vx, a[1] + t * vy);
}

function buildJointsWithMotors(
  base: Record<JointId, JointDef>,
  motorAngles: Partial<Record<JointId, number>>,
): Record<JointId, JointDef> {
  const next = { ...base };
  for (const [jid, motor] of Object.entries(motorAngles) as Array<[JointId, number | undefined]>) {
    if (motor !== undefined && Number.isFinite(motor)) {
      next[jid] = { ...next[jid], motorAngleRad: motor };
    }
  }
  return next;
}

function extractMotors(
  joints: Record<JointId, JointDef>,
  activeJointIds: JointId[],
): Partial<Record<JointId, number>> {
  const out: Partial<Record<JointId, number>> = {};
  for (const jid of activeJointIds) {
    out[jid] = joints[jid].motorAngleRad;
  }
  return out;
}

function getJointRatios(
  joints: Record<JointId, JointDef>,
  transmissions: Record<string, TransmissionDef>,
  activeJointIds: JointId[],
): Partial<Record<JointId, number>> {
  const ratios: Partial<Record<JointId, number>> = {};
  for (const jid of activeJointIds) {
    const txId = joints[jid].transmissionId;
    const tx = txId ? transmissions[txId] : undefined;
    ratios[jid] = tx ? tx.ratio : 1;
  }
  return ratios;
}

function deduplicateWaypoints(
  waypoints: Array<Partial<Record<JointId, number>>>,
  activeJointIds: JointId[],
  ratios: Partial<Record<JointId, number>>,
): Array<Partial<Record<JointId, number>>> {
  if (waypoints.length <= 1) return waypoints;
  const out: Array<Partial<Record<JointId, number>>> = [waypoints[0]];
  for (let i = 1; i < waypoints.length; i++) {
    const prev = out[out.length - 1];
    const curr = waypoints[i];
    let stepSq = 0;
    for (const jid of activeJointIds) {
      const r = Math.max(ratios[jid] ?? 1, 1e-6);
      const d = ((curr[jid] ?? prev[jid] ?? 0) - (prev[jid] ?? 0)) / r;
      stepSq += d * d;
    }
    if (stepSq > 1e-12 || i === waypoints.length - 1) {
      out.push(curr);
    }
  }
  return out;
}

function buildMotionSegment(params: {
  phase: PickPlacePhase;
  startTimeSec: number;
  waypoints: Array<Partial<Record<JointId, number>>>;
  activeJointIds: JointId[];
  ratios: Partial<Record<JointId, number>>;
  pathType: 'cartesian' | 'joint_space';
  profileType: MotionProfileType;
  motionLimits: PickPlaceMotionLimits;
  motorMaxRpmLimits?: Partial<Record<JointId, number>>;
}): PickPlacePhaseSegment {
  const {
    phase,
    startTimeSec,
    waypoints,
    activeJointIds,
    ratios,
    pathType,
    profileType,
    motionLimits,
    motorMaxRpmLimits,
  } = params;

  const cleaned = deduplicateWaypoints(waypoints, activeJointIds, ratios);
  const { cumulativeArc, totalArcRad, maxSingleJointPathRad } = computeCumulativeArcLength(
    cleaned,
    activeJointIds,
    ratios,
  );

  let durationSec: number;
  let accelFraction: number | undefined;
  if (profileType === 'trapezoidal') {
    const trap = computeTrapezoidalTiming(maxSingleJointPathRad, motionLimits);
    durationSec = trap.durationSec;
    accelFraction = trap.accelFraction;
  } else {
    durationSec = computeMinimumJerkDuration(maxSingleJointPathRad, motionLimits);
  }

  // Filter strictly increasing arc knots for spline slope construction
  const knotArcs: number[] = [];
  const knotIdx: number[] = [];
  for (let i = 0; i < cumulativeArc.length; i++) {
    if (i === 0 || cumulativeArc[i] > knotArcs[knotArcs.length - 1] + 1e-12) {
      knotArcs.push(cumulativeArc[i]);
      knotIdx.push(i);
    }
  }

  const normalizedWaypoints = knotIdx.map((idx) => cleaned[idx]);
  const resolvedTotalArc = knotArcs.length > 0 ? knotArcs[knotArcs.length - 1] : totalArcRad;
  const jointSlopes: Partial<Record<JointId, number[]>> = {};
  if (knotArcs.length >= 2) {
    for (const jid of activeJointIds) {
      const ys = normalizedWaypoints.map((wp) => wp[jid] ?? 0);
      jointSlopes[jid] = computeMonotoneSlopes(knotArcs, ys);
    }
  }

  // Enforce per-motor RPM limits by stretching segment duration T (1/T exact velocity scaling;
  // also lowers accel by 1/scale² and jerk by 1/scale³).
  if (
    motorMaxRpmLimits &&
    durationSec > 1e-9 &&
    normalizedWaypoints.length >= 2 &&
    resolvedTotalArc > 1e-9
  ) {
    const us: number[] = [];
    const nSamples = 32;
    for (let i = 0; i <= nSamples; i++) us.push(i / nSamples);
    if (profileType === 'trapezoidal' && accelFraction !== undefined) {
      us.push(accelFraction, 1 - accelFraction);
    }

    let maxScale = 1;
    for (const u of us) {
      const prof =
        profileType === 'trapezoidal'
          ? evaluateTrapezoidalProfile(u, accelFraction ?? 0.3)
          : evaluateSepticProfile(u);
      const targetArc = prof.s * resolvedTotalArc;
      const arcRate = (resolvedTotalArc * prof.ds) / durationSec;
      for (const jid of activeJointIds) {
        const limitRpm = motorMaxRpmLimits[jid];
        if (!limitRpm || !Number.isFinite(limitRpm) || limitRpm <= 0) continue;
        const ys = normalizedWaypoints.map((wp) => wp[jid] ?? 0);
        const slopes = jointSlopes[jid] ?? computeMonotoneSlopes(knotArcs, ys);
        const deriv = evaluateMonotoneHermiteWithDerivative(
          knotArcs,
          ys,
          slopes,
          targetArc,
        ).derivative;
        const absRpm = Math.abs(radPerSecToRpm(deriv * arcRate));
        const ratio = absRpm / limitRpm;
        if (ratio > maxScale) maxScale = ratio;
      }
    }
    if (maxScale > 1.0001) {
      durationSec *= maxScale * 1.02;
    }
  }

  return {
    phase,
    label: PHASE_LABELS[phase],
    startTimeSec,
    endTimeSec: startTimeSec + durationSec,
    durationSec,
    isDwell: false,
    pathType,
    profileType,
    accelFraction,
    motorWaypoints: normalizedWaypoints,
    cumulativeArc: knotArcs,
    totalArcRad: resolvedTotalArc,
    maxJointDeltaRad: maxSingleJointPathRad,
    jointSlopes,
  };
}

function buildDwellSegment(
  phase: PickPlacePhase,
  startTimeSec: number,
  durationSec: number,
  holdMotors: Partial<Record<JointId, number>>,
  profileType: MotionProfileType,
): PickPlacePhaseSegment {
  return {
    phase,
    label: PHASE_LABELS[phase],
    startTimeSec,
    endTimeSec: startTimeSec + durationSec,
    durationSec,
    isDwell: true,
    pathType: 'dwell',
    profileType,
    motorWaypoints: [{ ...holdMotors }],
    cumulativeArc: [0],
    totalArcRad: 0,
    maxJointDeltaRad: 0,
  };
}

/**
 * Evaluates a planned Pick & Place trajectory at any time t ∈ [0, totalDurationSec].
 * Supports both C³ septic S-curve and constant-acceleration trapezoidal time scaling
 * over Fritsch-Carlson monotone cubic Hermite joint splines, returning exact analytical
 * instantaneous motor velocities and RPM.
 */
export function evaluatePickPlacePlan(
  plan: PickPlacePlan,
  timeSec: number,
): EvaluatedPickPlacePose {
  const totalDur = Math.max(plan.totalDurationSec, 0);
  const clampedTimeSec = Math.max(0, Math.min(totalDur, Number.isFinite(timeSec) ? timeSec : 0));
  const normalizedProgress = totalDur > 1e-9 ? clampedTimeSec / totalDur : 1;
  const motorVelocitiesRadPerSec: Partial<Record<JointId, number>> = {};
  const motorRpm = createEmptyMotorRpm();

  if (plan.segments.length === 0) {
    return {
      motorAnglesRad: { ...plan.startMotorAnglesRad },
      motorVelocitiesRadPerSec,
      motorRpm,
      phase: plan.failedPhase ?? 'approach_pick',
      phaseLabel: PHASE_LABELS[plan.failedPhase ?? 'approach_pick'],
      clampedTimeSec,
      normalizedProgress,
    };
  }

  let seg = plan.segments[plan.segments.length - 1];
  for (let i = 0; i < plan.segments.length; i++) {
    if (clampedTimeSec <= plan.segments[i].endTimeSec + 1e-9 || i === plan.segments.length - 1) {
      seg = plan.segments[i];
      break;
    }
  }

  if (seg.isDwell || seg.durationSec <= 1e-9 || seg.motorWaypoints.length < 2) {
    const hold = seg.motorWaypoints[0] ?? plan.startMotorAnglesRad;
    return {
      motorAnglesRad: { ...hold },
      motorVelocitiesRadPerSec,
      motorRpm,
      phase: seg.phase,
      phaseLabel: seg.label,
      clampedTimeSec,
      normalizedProgress,
    };
  }

  const u = Math.max(0, Math.min(1, (clampedTimeSec - seg.startTimeSec) / seg.durationSec));
  const profileSample =
    seg.profileType === 'trapezoidal'
      ? evaluateTrapezoidalProfile(u, seg.accelFraction ?? 0.3)
      : evaluateSepticProfile(u);
  const targetArc = profileSample.s * seg.totalArcRad;
  const arcRate = (seg.totalArcRad * profileSample.ds) / seg.durationSec;

  const motorAnglesRad: Partial<Record<JointId, number>> = {};
  for (const jid of plan.activeJointIds) {
    const ys = seg.motorWaypoints.map((wp) => wp[jid] ?? 0);
    const slopes = seg.jointSlopes?.[jid] ?? computeMonotoneSlopes(seg.cumulativeArc, ys);
    const evalH = evaluateMonotoneHermiteWithDerivative(
      seg.cumulativeArc,
      ys,
      slopes,
      targetArc,
    );
    motorAnglesRad[jid] = evalH.value;
    const vel = evalH.derivative * arcRate;
    motorVelocitiesRadPerSec[jid] = vel;
    motorRpm[jid] = radPerSecToRpm(vel);
  }

  return {
    motorAnglesRad,
    motorVelocitiesRadPerSec,
    motorRpm,
    phase: seg.phase,
    phaseLabel: seg.label,
    clampedTimeSec,
    normalizedProgress,
  };
}

function computePlanMotorRpmStats(plan: PickPlacePlan): Record<JointId, MotorRpmStats> {
  const stats = createEmptyMotorRpmStats();
  if (!plan.valid || plan.segments.length === 0) return stats;

  const samplesPerSeg = 24;
  for (const seg of plan.segments) {
    if (seg.isDwell || seg.durationSec <= 1e-9) continue;
    const us: number[] = [];
    for (let i = 0; i <= samplesPerSeg; i++) {
      us.push(i / samplesPerSeg);
    }
    if (seg.profileType === 'trapezoidal' && seg.accelFraction !== undefined) {
      us.push(seg.accelFraction, 1 - seg.accelFraction);
    }
    for (const u of us) {
      const t = seg.startTimeSec + u * seg.durationSec;
      const ev = evaluatePickPlacePlan(plan, t);
      for (const jid of ['J1', 'J2', 'J3', 'J4'] as const) {
        const rpm = ev.motorRpm[jid] ?? 0;
        const st = stats[jid];
        if (rpm < st.minRpm) st.minRpm = rpm;
        if (rpm > st.maxRpm) st.maxRpm = rpm;
        const abs = Math.abs(rpm);
        if (abs > st.peakAbsRpm) st.peakAbsRpm = abs;
      }
    }
  }
  return stats;
}

function computePlanJointAngleStats(
  plan: PickPlacePlan,
  joints: Record<JointId, JointDef>,
  transmissions: Record<string, TransmissionDef>,
  model: ITransmissionModel,
): Record<JointId, JointAngleStats> {
  const stats = createEmptyJointAngleStats();
  if (!plan.valid || plan.segments.length === 0) return stats;

  const minSeen: Record<JointId, number> = {
    J1: Infinity,
    J2: Infinity,
    J3: Infinity,
    J4: Infinity,
  };
  const maxSeen: Record<JointId, number> = {
    J1: -Infinity,
    J2: -Infinity,
    J3: -Infinity,
    J4: -Infinity,
  };

  const recordAt = (t: number) => {
    const ev = evaluatePickPlacePlan(plan, t);
    for (const jid of plan.activeJointIds) {
      const m = ev.motorAnglesRad[jid];
      const joint = joints[jid];
      const tx = joint.transmissionId ? transmissions[joint.transmissionId] : undefined;
      if (m === undefined || !Number.isFinite(m) || !tx) continue;
      const outDeg =
        model.apply({
          motorAngleRad: m,
          motorVelocityRadPerSec: 0,
          ratio: tx.ratio,
          direction: joint.direction,
          zeroOffsetRad: joint.zeroOffset,
        }).outputAngleRad * RAD_TO_DEG;
      if (outDeg < minSeen[jid]) minSeen[jid] = outDeg;
      if (outDeg > maxSeen[jid]) maxSeen[jid] = outDeg;
    }
  };

  const samplesPerSeg = 24;
  for (const seg of plan.segments) {
    if (seg.isDwell || seg.durationSec <= 1e-9) {
      recordAt(seg.startTimeSec);
      continue;
    }
    for (let i = 0; i <= samplesPerSeg; i++) {
      recordAt(seg.startTimeSec + (i / samplesPerSeg) * seg.durationSec);
    }
  }

  for (const jid of ['J1', 'J2', 'J3', 'J4'] as const) {
    if (Number.isFinite(minSeen[jid]) && Number.isFinite(maxSeen[jid])) {
      stats[jid] = { minDeg: minSeen[jid], maxDeg: maxSeen[jid] };
    }
  }
  return stats;
}

function sampleTcpPath(
  plan: PickPlacePlan,
  placements: Record<string, ComponentPlacement>,
  joints: Record<JointId, JointDef>,
  transmissions: Record<string, TransmissionDef>,
  endEffector: EndEffectorConfig,
  model: ITransmissionModel,
): { samples: PickPlaceTcpSample[]; totalDistanceM: number } {
  if (plan.segments.length === 0 || plan.totalDurationSec <= 1e-9) {
    return { samples: [], totalDistanceM: 0 };
  }

  const stepSec = Math.max(TCP_SAMPLE_INTERVAL_SEC, plan.totalDurationSec / MAX_TCP_SAMPLES);
  const times: Array<{ t: number; phase: PickPlacePhase }> = [];

  for (const seg of plan.segments) {
    if (seg.durationSec <= 1e-9) continue;
    times.push({ t: seg.startTimeSec, phase: seg.phase });
    if (!seg.isDwell) {
      const steps = Math.max(1, Math.ceil(seg.durationSec / stepSec));
      for (let i = 1; i < steps; i++) {
        times.push({
          t: seg.startTimeSec + (seg.durationSec * i) / steps,
          phase: seg.phase,
        });
      }
    }
    times.push({ t: seg.endTimeSec, phase: seg.phase });
  }

  const samples: PickPlaceTcpSample[] = [];
  let totalDistanceM = 0;

  for (const entry of times) {
    const evalPose = evaluatePickPlacePlan(plan, entry.t);
    const poseJoints = buildJointsWithMotors(joints, evalPose.motorAnglesRad);
    const fk = computeForwardKinematics(placements, poseJoints, transmissions, model);
    const tcp = computeEndEffectorWorldPose(placements, fk.effectiveLocalTransforms, endEffector);
    if (!tcp) continue;
    const pos: Vec3 = [tcp.position[0], tcp.position[1], tcp.position[2]];
    if (samples.length > 0) {
      const prev = samples[samples.length - 1].position;
      totalDistanceM += dist3(prev, pos);
    }
    samples.push({
      timeSec: entry.t,
      position: pos,
      phase: entry.phase,
    });
  }

  return { samples, totalDistanceM };
}

function makeFailedPlan(params: {
  activeJointIds: JointId[];
  pickWorld: Vec3;
  placeWorld: Vec3;
  pickApproachWorld: Vec3;
  placeApproachWorld: Vec3;
  startMotorAnglesRad: Partial<Record<JointId, number>>;
  failedPhase: PickPlacePhase;
  warning: string;
  profileType: MotionProfileType;
  segments: PickPlacePhaseSegment[];
  totalDurationSec: number;
  minSigmaMPerRad: number;
}): PickPlacePlan {
  return {
    valid: false,
    blocked: true,
    failedPhase: params.failedPhase,
    warning: params.warning,
    message: params.warning,
    profileType: params.profileType,
    activeJointIds: params.activeJointIds,
    pickWorld: [...params.pickWorld],
    placeWorld: [...params.placeWorld],
    pickApproachWorld: [...params.pickApproachWorld],
    placeApproachWorld: [...params.placeApproachWorld],
    startMotorAnglesRad: { ...params.startMotorAnglesRad },
    segments: params.segments,
    totalDurationSec: params.totalDurationSec,
    totalTcpDistanceM: 0,
    peakOutputSpeedRadPerSec: 0,
    peakOutputAccelRadPerSec2: 0,
    peakOutputJerkRadPerSec3: 0,
    motorRpmStats: createEmptyMotorRpmStats(),
    jointAngleStats: createEmptyJointAngleStats(),
    tcpPathSamples: [],
    minSigmaMPerRad: params.minSigmaMPerRad,
  };
}

/**
 * Samples and validates a smooth Cubic Bezier arch with vertical takeoff and touchdown
 * tangents between startTcp (P0) and targetWorld (P3):
 *   P1 = [P0.x, P0.y, zArch],  P2 = [P3.x, P3.y, zArch]
 * Returns ok=false if the curve crosses near the J1 base axis, hits a singularity,
 * flips branches, or leaves workspace so the caller can fall back cleanly.
 */
function planSmoothBezierLeg(params: {
  placements: Record<string, ComponentPlacement>;
  joints: Record<JointId, JointDef>;
  transmissions: Record<string, TransmissionDef>;
  endEffector: EndEffectorConfig;
  activeJointIds: JointId[];
  startTcp: Vec3;
  targetWorld: Vec3;
  zArch: number;
  solverMode: IkSolverMode;
  pitchMode: IkPitchMode;
  targetPitchRad: number;
  preferredBranchKey: string | null;
  enforceSafePosture: boolean;
  model: ITransmissionModel;
}):
  | {
      ok: true;
      motorWaypoints: Array<Partial<Record<JointId, number>>>;
      finalMotorAnglesRad: Partial<Record<JointId, number>>;
      chosenBranchKey: string | null;
      minSigmaMPerRad: number;
    }
  | { ok: false } {
  const {
    placements,
    joints,
    transmissions,
    endEffector,
    activeJointIds,
    startTcp,
    targetWorld,
    zArch,
    solverMode,
    pitchMode,
    targetPitchRad,
    preferredBranchKey,
    enforceSafePosture,
    model,
  } = params;

  const xyDist = Math.hypot(targetWorld[0] - startTcp[0], targetWorld[1] - startTcp[1]);
  if (xyDist <= MIN_BEZIER_XY_DIST_M) return { ok: false };
  if (segmentToOriginDistXY(startTcp, targetWorld) <= BASE_AXIS_TRANSIT_CLEARANCE_M) {
    return { ok: false };
  }

  const p0: Vec3 = startTcp;
  const p1: Vec3 = [startTcp[0], startTcp[1], zArch];
  const p2: Vec3 = [targetWorld[0], targetWorld[1], zArch];
  const p3: Vec3 = targetWorld;

  const evalBezier = (u: number): Vec3 => {
    const om = 1 - u;
    const w0 = om * om * om;
    const w1 = 3 * om * om * u;
    const w2 = 3 * om * u * u;
    const w3 = u * u * u;
    return [
      w0 * p0[0] + w1 * p1[0] + w2 * p2[0] + w3 * p3[0],
      w0 * p0[1] + w1 * p1[1] + w2 * p2[1] + w3 * p3[1],
      w0 * p0[2] + w1 * p1[2] + w2 * p2[2] + w3 * p3[2],
    ];
  };

  // Estimate curve arc length for uniform spacing
  let curveLen = 0;
  let prevSample = p0;
  for (let i = 1; i <= 16; i++) {
    const pt = evalBezier(i / 16);
    curveLen += dist3(prevSample, pt);
    prevSample = pt;
  }
  const numSteps = Math.max(18, Math.min(64, Math.ceil(curveLen / BEZIER_SAMPLE_SPACING_M)));

  const geom4 = extract4DofGeometry(placements, joints, transmissions, endEffector, undefined, model);
  const geom3 = !geom4
    ? extract3DofGeometry(placements, joints, transmissions, endEffector, undefined, model)
    : null;
  const useAnalytical4 =
    solverMode === 'analytical' &&
    geom4 !== null &&
    activeJointIds.includes('J1') &&
    activeJointIds.includes('J2') &&
    activeJointIds.includes('J3') &&
    activeJointIds.includes('J4');
  const useAnalytical3 =
    !useAnalytical4 &&
    solverMode === 'analytical' &&
    geom3 !== null &&
    activeJointIds.includes('J1') &&
    activeJointIds.includes('J2') &&
    activeJointIds.includes('J3');
  const lateralOffsetM = useAnalytical4
    ? geom4!.lateralOffsetM
    : useAnalytical3
      ? geom3!.lateralOffsetM
      : 0;

  const startFk = computeForwardKinematics(placements, joints, transmissions, model);
  let curOut: Partial<Record<JointId, number>> = {};
  for (const jid of activeJointIds) curOut[jid] = startFk.jointStates[jid].outputAngleRad;
  let curSing = assessPoseSingularity({
    placements,
    joints,
    transmissions,
    endEffector,
    activeJointIds,
    lateralOffsetM,
    model,
  });
  let minSigma = curSing.minSigmaMPerRad;
  let curJoints = joints;
  let curBranchKey = preferredBranchKey;
  let prevPt = p0;
  const motorWaypoints: Array<Partial<Record<JointId, number>>> = [];

  for (let k = 1; k <= numSteps; k++) {
    const wpTarget = evalBezier(k / numSteps);
    const stepDistM = dist3(prevPt, wpTarget);
    const res = useAnalytical4
      ? solveAnalytical4DofIk({
          placements,
          joints: curJoints,
          transmissions,
          endEffector,
          targetPositionWorld: wpTarget,
          options: {
            branchPreference: 'auto',
            preferredBranchKey: curBranchKey,
            pitchMode,
            targetPitchRad,
            enforceSafePosture,
            model,
          },
        })
      : useAnalytical3
        ? solveAnalytical3DofIk({
            placements,
            joints: curJoints,
            transmissions,
            endEffector,
            targetPositionWorld: wpTarget,
            options: {
              branchPreference: 'auto',
              preferredBranchKey: curBranchKey,
              model,
            },
          })
        : solveInverseKinematics({
            placements,
            joints: curJoints,
            transmissions,
            endEffector,
            targetPositionWorld: wpTarget,
            options: { multiStart: false, model },
          });

    if (res.status !== 'reached') return { ok: false };

    for (const jid of activeJointIds) {
      const lim = joints[jid].limits;
      const out = res.solvedOutputAnglesRad[jid];
      if (lim != null && out !== undefined && (out < lim.min - 1e-5 || out > lim.max + 1e-5)) {
        return { ok: false };
      }
    }

    const nextBranch =
      res.branches && res.selectedBranchIndex !== undefined
        ? res.branches[res.selectedBranchIndex]
        : undefined;
    const nextBranchKey = nextBranch?.branchKey ?? null;
    if (enforceSafePosture && useAnalytical4 && nextBranchKey && !nextBranchKey.startsWith('back:')) {
      return { ok: false };
    }

    const smoothCheck = checkJointStepSmoothness({
      prevOut: curOut,
      nextOut: res.solvedOutputAnglesRad,
      joints,
      activeJointIds,
      stepDistM,
      stepPitchRad: 0,
      prevBranchKey: curBranchKey,
      nextBranchKey,
      allowBranchSwitch: false,
    });
    if (!smoothCheck.smooth) return { ok: false };

    const nextJoints = buildJointsWithMotors(curJoints, res.solvedMotorAnglesRad);
    const nextSing = assessPoseSingularity({
      placements,
      joints: nextJoints,
      transmissions,
      endEffector,
      activeJointIds,
      lateralOffsetM,
      model,
    });
    if (nextSing.isSingular && !isEscapingSingularity(curSing, nextSing)) {
      return { ok: false };
    }

    if (enforceSafePosture && useAnalytical4) {
      const wpFk = computeForwardKinematics(placements, nextJoints, transmissions, model);
      const ax3 = wpFk.jointWorldAxes.find((a) => a.jointId === 'J3');
      if (ax3 && ax3.originWorld[2] < 0.03) return { ok: false };
    }

    minSigma = Math.min(minSigma, nextSing.minSigmaMPerRad);
    curJoints = nextJoints;
    curOut = res.solvedOutputAnglesRad;
    curSing = nextSing;
    curBranchKey = nextBranchKey ?? curBranchKey;
    prevPt = wpTarget;
    motorWaypoints.push(extractMotors(nextJoints, activeJointIds));
  }

  return {
    ok: true,
    motorWaypoints,
    finalMotorAnglesRad: motorWaypoints[motorWaypoints.length - 1],
    chosenBranchKey: curBranchKey,
    minSigmaMPerRad: minSigma,
  };
}

/**
 * Generates a complete, validated, ultra-smooth Pick & Place trajectory using
 * Cubic Bezier arches with vertical takeoff/touchdown tangents (eliminating sharp
 * mid-air corners), per-motor RPM limits, and automatic fallback to
 * lift -> joint-space transit -> descend near the J1 base axis.
 */
export function planPickAndPlace(params: PickPlacePlanParams): PickPlacePlan {
  const {
    placements,
    joints,
    transmissions,
    endEffector,
    pickWorld,
    placeWorld,
    liftHeightM = DEFAULT_LIFT_HEIGHT_M,
    dwellSec = DEFAULT_DWELL_SEC,
    returnToApproach = true,
    motionLimits = DEFAULT_MOTION_LIMITS,
    solverMode,
    pitchMode,
    targetPitchRad,
    branchPreference,
    preferredBranchKey = null,
    j4LockEnabled = false,
    j4LockedAngleDeg = 0,
    enforceSafePosture = true,
    profileType = 'scurve',
    motorMaxRpmLimits,
    jointAngleLimits,
    model = defaultTransmissionModel,
  } = params;

  const clampedLift = Math.max(0.01, Math.min(0.25, liftHeightM));
  const clampedDwell = Math.max(0, Math.min(3.0, dwellSec));
  const effectiveSolverMode: IkSolverMode =
    j4LockEnabled || enforceSafePosture ? 'analytical' : solverMode;
  const effectivePitchMode: IkPitchMode = j4LockEnabled ? 'fixed' : pitchMode;
  const effectiveTargetPitchRad = j4LockEnabled
    ? (j4LockedAngleDeg * Math.PI) / 180
    : targetPitchRad;

  const pickApproachWorld: Vec3 = [pickWorld[0], pickWorld[1], pickWorld[2] + clampedLift];
  const placeApproachWorld: Vec3 = [placeWorld[0], placeWorld[1], placeWorld[2] + clampedLift];

  const activeJointIds = getDrivingJointIds(
    endEffector.componentId,
    placements,
    joints,
    transmissions,
  );
  const startMotorAnglesRad = extractMotors(joints, activeJointIds);

  if (!placements[endEffector.componentId] || activeJointIds.length === 0) {
    return makeFailedPlan({
      activeJointIds,
      pickWorld,
      placeWorld,
      pickApproachWorld,
      placeApproachWorld,
      startMotorAnglesRad,
      failedPhase: 'approach_pick',
      warning:
        !placements[endEffector.componentId]
          ? 'Invalid end-effector component for path generation.'
          : 'No configured joints drive the selected end-effector.',
      profileType,
      segments: [],
      totalDurationSec: 0,
      minSigmaMPerRad: 0,
    });
  }

  // Build effectiveJoints by intersecting existing Layer 4 joint.limits with path jointAngleLimits
  const effectiveJoints: Record<JointId, JointDef> = { ...joints };
  if (jointAngleLimits) {
    for (const jid of ['J1', 'J2', 'J3', 'J4'] as const) {
      const pathLim = jointAngleLimits[jid];
      if (pathLim == null) continue;
      if (!Number.isFinite(pathLim.min) || !Number.isFinite(pathLim.max) || pathLim.min >= pathLim.max) {
        return makeFailedPlan({
          activeJointIds,
          pickWorld,
          placeWorld,
          pickApproachWorld,
          placeApproachWorld,
          startMotorAnglesRad,
          failedPhase: 'approach_pick',
          warning: `Invalid path angle limit for ${jid}: lower bound must be less than upper bound.`,
          profileType,
          segments: [],
          totalDurationSec: 0,
          minSigmaMPerRad: 0,
        });
      }
      const baseLim = joints[jid].limits;
      if (baseLim != null) {
        const min = Math.max(baseLim.min, pathLim.min);
        const max = Math.min(baseLim.max, pathLim.max);
        if (min >= max) {
          return makeFailedPlan({
            activeJointIds,
            pickWorld,
            placeWorld,
            pickApproachWorld,
            placeApproachWorld,
            startMotorAnglesRad,
            failedPhase: 'approach_pick',
            warning: `Path angle limit for ${jid} conflicts with joint mechanical limit.`,
            profileType,
            segments: [],
            totalDurationSec: 0,
            minSigmaMPerRad: 0,
          });
        }
        effectiveJoints[jid] = { ...joints[jid], limits: { min, max } };
      } else {
        effectiveJoints[jid] = { ...joints[jid], limits: { min: pathLim.min, max: pathLim.max } };
      }
    }
  }

  // Validate true current start pose against effective limits before clamping
  const startFkRaw = computeForwardKinematics(placements, joints, transmissions, model);
  for (const jid of activeJointIds) {
    const lim = effectiveJoints[jid].limits;
    if (lim == null) continue;
    const curOut = startFkRaw.jointStates[jid].outputAngleRad;
    if (curOut < lim.min - 1e-4 || curOut > lim.max + 1e-4) {
      return makeFailedPlan({
        activeJointIds,
        pickWorld,
        placeWorld,
        pickApproachWorld,
        placeApproachWorld,
        startMotorAnglesRad,
        failedPhase: 'approach_pick',
        warning: `Start pose exceeds ${jid} angle limit (${(curOut * RAD_TO_DEG).toFixed(1)}° outside [${(lim.min * RAD_TO_DEG).toFixed(0)}°, ${(lim.max * RAD_TO_DEG).toFixed(0)}°]). Move ${jid} inside limits or widen bounds.`,
        profileType,
        segments: [],
        totalDurationSec: 0,
        minSigmaMPerRad: 0,
      });
    }
  }

  const ratios = getJointRatios(effectiveJoints, transmissions, activeJointIds);
  const segments: PickPlacePhaseSegment[] = [];
  let cursorTime = 0;
  let currJoints = effectiveJoints;
  let currBranchKey: string | null = preferredBranchKey;
  let minSigmaOverall = Infinity;
  let peakSpeed = 0;
  let peakAccel = 0;
  let peakJerk = 0;

  const recordMotionPeaks = (seg: PickPlacePhaseSegment) => {
    if (seg.isDwell || seg.durationSec <= 1e-9) return;
    const T = seg.durationSec;
    const dMax = seg.maxJointDeltaRad;
    if (seg.profileType === 'trapezoidal') {
      const alpha = Math.max(1e-4, Math.min(0.5, seg.accelFraction ?? 0.3));
      const vNorm = 1 / (1 - alpha);
      const aNorm = vNorm / alpha;
      peakSpeed = Math.max(peakSpeed, (vNorm * dMax) / T);
      peakAccel = Math.max(peakAccel, (aNorm * dMax) / (T * T));
      // Finite trapezoidal corners have impulsive jerk; keep field finite (0) for serialization
    } else {
      peakSpeed = Math.max(peakSpeed, (SEPTIC_MAX_DS * dMax) / T);
      peakAccel = Math.max(peakAccel, (SEPTIC_MAX_D2S * dMax) / (T * T));
      peakJerk = Math.max(peakJerk, (SEPTIC_MAX_D3S * dMax) / (T * T * T));
    }
  };

  const runLeg = (
    phase: PickPlacePhase,
    targetWorld: Vec3,
  ): { ok: true; nextJoints: Record<JointId, JointDef>; branchKey: string | null } | { ok: false; warning: string } => {
    const startMotors = extractMotors(currJoints, activeJointIds);
    const fkStart = computeForwardKinematics(placements, currJoints, transmissions, model);
    const tcpStart = computeEndEffectorWorldPose(placements, fkStart.effectiveLocalTransforms, endEffector);
    if (tcpStart && dist3(tcpStart.position, targetWorld) < MIN_MOVE_DIST_M) {
      return { ok: true, nextJoints: currJoints, branchKey: currBranchKey };
    }

    const plan = planSmoothIkMotion({
      placements,
      joints: currJoints,
      transmissions,
      endEffector,
      targetPositionWorld: targetWorld,
      solverMode: effectiveSolverMode,
      pitchMode: effectivePitchMode,
      targetPitchRad: effectiveTargetPitchRad,
      branchPreference,
      preferredBranchKey: currBranchKey,
      isLiveDrag: false,
      j4LockEnabled,
      j4LockedAngleDeg,
      enforceSafePosture,
      model,
    });

    if (plan.blocked || !plan.finalMotorAnglesRad || plan.motorWaypoints.length === 0) {
      return {
        ok: false,
        warning: `${PHASE_LABELS[phase]} failed — ${plan.warning ?? plan.result.message}`,
      };
    }

    if (typeof plan.result.minSigmaMPerRad === 'number' && Number.isFinite(plan.result.minSigmaMPerRad)) {
      minSigmaOverall = Math.min(minSigmaOverall, plan.result.minSigmaMPerRad);
    }

    const seg = buildMotionSegment({
      phase,
      startTimeSec: cursorTime,
      waypoints: [startMotors, ...plan.motorWaypoints],
      activeJointIds,
      ratios,
      pathType: plan.result.pathType === 'joint_space' ? 'joint_space' : 'cartesian',
      profileType,
      motionLimits,
      motorMaxRpmLimits,
    });
    if (seg.durationSec > 0) {
      segments.push(seg);
      cursorTime = seg.endTimeSec;
      recordMotionPeaks(seg);
    }

    return {
      ok: true,
      nextJoints: buildJointsWithMotors(currJoints, plan.finalMotorAnglesRad),
      branchKey: plan.chosenBranchKey ?? currBranchKey,
    };
  };

  const fail = (phase: PickPlacePhase, warning: string): PickPlacePlan =>
    makeFailedPlan({
      activeJointIds,
      pickWorld,
      placeWorld,
      pickApproachWorld,
      placeApproachWorld,
      startMotorAnglesRad,
      failedPhase: phase,
      warning,
      profileType,
      segments,
      totalDurationSec: cursorTime,
      minSigmaMPerRad: Number.isFinite(minSigmaOverall) ? minSigmaOverall : 0,
    });

  // 1. Approach Pick (single smooth Bezier arch when already in safe posture; else approach + descend)
  let approachedDirectlyToPick = false;
  const startFk = computeForwardKinematics(placements, currJoints, transmissions, model);
  const startTcpPose = computeEndEffectorWorldPose(
    placements,
    startFk.effectiveLocalTransforms,
    endEffector,
  );
  const startSide = detectJ4AzimuthSide(placements, currJoints, transmissions, model);
  if (
    startTcpPose &&
    (!enforceSafePosture || startSide === 'back') &&
    dist3(startTcpPose.position, pickWorld) >= MIN_MOVE_DIST_M
  ) {
    const startMotors = extractMotors(currJoints, activeJointIds);
    const zArchApproach =
      Math.max(startTcpPose.position[2], pickWorld[2] + clampedLift) +
      (startTcpPose.position[2] >= pickWorld[2] + clampedLift * 0.7
        ? 0.35 * clampedLift
        : 0.333 * clampedLift);
    const bezApproach = planSmoothBezierLeg({
      placements,
      joints: currJoints,
      transmissions,
      endEffector,
      activeJointIds,
      startTcp: startTcpPose.position,
      targetWorld: pickWorld,
      zArch: zArchApproach,
      solverMode: effectiveSolverMode,
      pitchMode: effectivePitchMode,
      targetPitchRad: effectiveTargetPitchRad,
      preferredBranchKey: currBranchKey,
      enforceSafePosture,
      model,
    });
    if (bezApproach.ok) {
      minSigmaOverall = Math.min(minSigmaOverall, bezApproach.minSigmaMPerRad);
      const seg = buildMotionSegment({
        phase: 'approach_pick',
        startTimeSec: cursorTime,
        waypoints: [startMotors, ...bezApproach.motorWaypoints],
        activeJointIds,
        ratios,
        pathType: 'cartesian',
        profileType,
        motionLimits,
        motorMaxRpmLimits,
      });
      if (seg.durationSec > 0) {
        segments.push(seg);
        cursorTime = seg.endTimeSec;
        recordMotionPeaks(seg);
      }
      currJoints = buildJointsWithMotors(currJoints, bezApproach.finalMotorAnglesRad);
      currBranchKey = bezApproach.chosenBranchKey ?? currBranchKey;
      approachedDirectlyToPick = true;
    }
  }

  if (!approachedDirectlyToPick) {
    const r1 = runLeg('approach_pick', pickApproachWorld);
    if (!r1.ok) return fail('approach_pick', r1.warning);
    currJoints = r1.nextJoints;
    currBranchKey = r1.branchKey;

    const r2 = runLeg('descend_pick', pickWorld);
    if (!r2.ok) return fail('descend_pick', r2.warning);
    currJoints = r2.nextJoints;
    currBranchKey = r2.branchKey;
  }

  // 2. Pick Dwell
  if (clampedDwell > 1e-4) {
    const seg = buildDwellSegment(
      'pick_dwell',
      cursorTime,
      clampedDwell,
      extractMotors(currJoints, activeJointIds),
      profileType,
    );
    segments.push(seg);
    cursorTime = seg.endTimeSec;
  }

  // 3. Carry Pick -> Place (single continuous Cubic Bezier arch with vertical takeoff/touchdown;
  //    falls back to lift_pick -> joint-space transit -> descend_place when near J1 base axis)
  const carryDist = dist3(pickWorld, placeWorld);
  let carriedDirectly = false;
  if (carryDist >= MIN_MOVE_DIST_M) {
    const carryStartMotors = extractMotors(currJoints, activeJointIds);
    const zArchCarry = Math.max(pickWorld[2], placeWorld[2]) + (4 / 3) * clampedLift;
    const bezCarry = planSmoothBezierLeg({
      placements,
      joints: currJoints,
      transmissions,
      endEffector,
      activeJointIds,
      startTcp: pickWorld,
      targetWorld: placeWorld,
      zArch: zArchCarry,
      solverMode: effectiveSolverMode,
      pitchMode: effectivePitchMode,
      targetPitchRad: effectiveTargetPitchRad,
      preferredBranchKey: currBranchKey,
      enforceSafePosture,
      model,
    });
    if (bezCarry.ok) {
      minSigmaOverall = Math.min(minSigmaOverall, bezCarry.minSigmaMPerRad);
      const seg = buildMotionSegment({
        phase: 'transit',
        startTimeSec: cursorTime,
        waypoints: [carryStartMotors, ...bezCarry.motorWaypoints],
        activeJointIds,
        ratios,
        pathType: 'cartesian',
        profileType,
        motionLimits,
        motorMaxRpmLimits,
      });
      if (seg.durationSec > 0) {
        segments.push(seg);
        cursorTime = seg.endTimeSec;
        recordMotionPeaks(seg);
      }
      currJoints = buildJointsWithMotors(currJoints, bezCarry.finalMotorAnglesRad);
      currBranchKey = bezCarry.chosenBranchKey ?? currBranchKey;
      carriedDirectly = true;
    }
  } else {
    carriedDirectly = true;
  }

  if (!carriedDirectly) {
    const r4 = runLeg('lift_pick', pickApproachWorld);
    if (!r4.ok) return fail('lift_pick', r4.warning);
    currJoints = r4.nextJoints;
    currBranchKey = r4.branchKey;

    const r5 = runLeg('transit', placeApproachWorld);
    if (!r5.ok) return fail('transit', r5.warning);
    currJoints = r5.nextJoints;
    currBranchKey = r5.branchKey;

    const r6 = runLeg('descend_place', placeWorld);
    if (!r6.ok) return fail('descend_place', r6.warning);
    currJoints = r6.nextJoints;
    currBranchKey = r6.branchKey;
  }

  // 7. Place Dwell
  if (clampedDwell > 1e-4) {
    const seg = buildDwellSegment(
      'place_dwell',
      cursorTime,
      clampedDwell,
      extractMotors(currJoints, activeJointIds),
      profileType,
    );
    segments.push(seg);
    cursorTime = seg.endTimeSec;
  }

  // 8. Optional Retreat to Place Approach
  if (returnToApproach) {
    const r8 = runLeg('retreat_place', placeApproachWorld);
    if (!r8.ok) return fail('retreat_place', r8.warning);
    currJoints = r8.nextJoints;
    currBranchKey = r8.branchKey;
  }

  const profileLabel =
    profileType === 'trapezoidal' ? 'Trapezoidal' : 'C³ zero-jerk S-curve';

  const plan: PickPlacePlan = {
    valid: true,
    blocked: false,
    failedPhase: null,
    warning: null,
    message: `Generated ${segments.length} smooth phases (${cursorTime.toFixed(2)}s, ${profileLabel})`,
    profileType,
    activeJointIds,
    pickWorld: [...pickWorld],
    placeWorld: [...placeWorld],
    pickApproachWorld,
    placeApproachWorld,
    startMotorAnglesRad,
    segments,
    totalDurationSec: cursorTime,
    totalTcpDistanceM: 0,
    peakOutputSpeedRadPerSec: peakSpeed,
    peakOutputAccelRadPerSec2: peakAccel,
    peakOutputJerkRadPerSec3: peakJerk,
    motorRpmStats: createEmptyMotorRpmStats(),
    jointAngleStats: createEmptyJointAngleStats(),
    tcpPathSamples: [],
    minSigmaMPerRad: Number.isFinite(minSigmaOverall) ? minSigmaOverall : 0,
  };

  plan.motorRpmStats = computePlanMotorRpmStats(plan);
  plan.jointAngleStats = computePlanJointAngleStats(plan, effectiveJoints, transmissions, model);

  const { samples, totalDistanceM } = sampleTcpPath(
    plan,
    placements,
    effectiveJoints,
    transmissions,
    endEffector,
    model,
  );
  plan.tcpPathSamples = samples;
  plan.totalTcpDistanceM = totalDistanceM;

  return plan;
}
