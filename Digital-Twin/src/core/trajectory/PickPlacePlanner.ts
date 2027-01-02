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
import {
  assessArmClearanceAgainstObstacles,
  assessArmClearanceAgainstObstaclesFromFk,
  generateJointViaCandidates,
  generateObstacleFallbackCurves,
  generateRoadOvertakeCurves,
  getLinkCylinderRadiusM,
  normalizeObstacleList,
  OBSTACLE_CLEARANCE_TOL_M,
  tcpCylinderClearanceFromObstacles,
} from './ObstacleAvoidance';
import {
  createFastPoEFk,
  evaluateFastArmClearance,
  fastMotorsToOutput,
  type FastPoEFkKernel,
} from '../kinematics/FastPoEFk';
import {
  planBiRrtConnect4D,
  planVoxelAStar3D,
} from './MotionPlanningEngine';
import {
  assessArmFloorClearance,
  assessArmFloorClearanceFromFk,
  assessFastArmFloorClearance,
  computeSafeWorkspaceSphere,
  DEFAULT_FLOOR_SURFACE_Z_M,
  evaluatePointInSafeWorkspace,
} from '../kinematics/SafeWorkspace';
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
  ObstacleCubeConfig,
  ObstacleDetourStrategy,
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
  obstacle?: ObstacleCubeConfig | null;
  obstacles?: ObstacleCubeConfig[] | null;
  floorSurfaceZM?: number;
  linkCylinderRadiusM?: number;
  startAtPhase?: 'approach_pick' | 'transit' | 'retreat_place';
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
  obstacleActive?: boolean;
  obstacleDetourStrategy?: ObstacleDetourStrategy;
  minObstacleClearanceM?: number | null;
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
    obstacleActive: params.obstacleActive ?? false,
    obstacleDetourStrategy: params.obstacleDetourStrategy ?? 'none',
    minObstacleClearanceM: params.minObstacleClearanceM ?? null,
  };
}

const DETOUR_STRATEGY_PRIORITY: Record<ObstacleDetourStrategy, number> = {
  none: 0,
  clear: 1,
  overtake_outer: 2,
  overtake_over: 3,
  overtake_diag: 4,
  overtake_side: 5,
  slalom_overtake: 6,
  astar_3d: 7,
  arch_over: 8,
  detour_outer: 9,
  detour_side: 10,
  potential_push: 11,
  joint_via: 12,
  rrt_connect: 13,
};

function mergeDetourStrategy(
  current: ObstacleDetourStrategy,
  next: ObstacleDetourStrategy,
): ObstacleDetourStrategy {
  return DETOUR_STRATEGY_PRIORITY[next] > DETOUR_STRATEGY_PRIORITY[current] ? next : current;
}

function interpolateMotors(
  a: Partial<Record<JointId, number>>,
  b: Partial<Record<JointId, number>>,
  activeJointIds: JointId[],
  t: number,
): Partial<Record<JointId, number>> {
  const out: Partial<Record<JointId, number>> = {};
  for (const jid of activeJointIds) {
    const va = a[jid] ?? 0;
    const vb = b[jid] ?? va;
    out[jid] = va + (vb - va) * t;
  }
  return out;
}

function solveIkContext(
  placements: Record<string, ComponentPlacement>,
  joints: Record<JointId, JointDef>,
  transmissions: Record<string, TransmissionDef>,
  endEffector: EndEffectorConfig,
  activeJointIds: JointId[],
  solverMode: IkSolverMode,
  model: ITransmissionModel,
) {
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
  return { useAnalytical4, useAnalytical3, lateralOffsetM };
}

interface LegValidationSuccess {
  ok: true;
  motorWaypoints: Array<Partial<Record<JointId, number>>>;
  finalMotorAnglesRad: Partial<Record<JointId, number>>;
  chosenBranchKey: string | null;
  minSigmaMPerRad: number;
  minObstacleClearanceM: number | null;
  strategy: ObstacleDetourStrategy;
}

type LegValidationResult = LegValidationSuccess | { ok: false; reason?: string };

/**
 * Validates any 3D Cartesian curve polyline (points[0] = startTcp, points[last] = targetWorld)
 * against IK reachability, joint limits, safe posture, smoothness, singularity, and
 * full-arm obstacle clearance (both at waypoints and joint midpoints).
 */
function validateCartesianCurveLeg(params: {
  placements: Record<string, ComponentPlacement>;
  joints: Record<JointId, JointDef>;
  transmissions: Record<string, TransmissionDef>;
  endEffector: EndEffectorConfig;
  activeJointIds: JointId[];
  points: Vec3[];
  solverMode: IkSolverMode;
  pitchMode: IkPitchMode;
  targetPitchRad: number;
  preferredBranchKey: string | null;
  enforceSafePosture: boolean;
  obstacles: ObstacleCubeConfig[];
  fastFk?: FastPoEFkKernel | null;
  floorSurfaceZM?: number;
  linkRadiusM?: number;
  strategy: ObstacleDetourStrategy;
  checkBaseClearance?: boolean;
  model: ITransmissionModel;
}): LegValidationResult {
  const {
    placements,
    joints,
    transmissions,
    endEffector,
    activeJointIds,
    points,
    solverMode,
    pitchMode,
    targetPitchRad,
    preferredBranchKey,
    enforceSafePosture,
    obstacles,
    fastFk,
    floorSurfaceZM = DEFAULT_FLOOR_SURFACE_Z_M,
    strategy,
    checkBaseClearance = true,
    model,
  } = params;

  const hasObs = obstacles.length > 0;
  const linkRadiusM =
    params.linkRadiusM ?? (hasObs ? getLinkCylinderRadiusM(obstacles[0]) : 0.022);

  if (points.length < 2) return { ok: false };

  if (checkBaseClearance) {
    for (let i = 0; i < points.length - 1; i++) {
      if (segmentToOriginDistXY(points[i], points[i + 1]) <= BASE_AXIS_TRANSIT_CLEARANCE_M) {
        return { ok: false };
      }
    }
  }

  const { useAnalytical4, useAnalytical3, lateralOffsetM } = solveIkContext(
    placements,
    joints,
    transmissions,
    endEffector,
    activeJointIds,
    solverMode,
    model,
  );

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
  let minClearance: number | null = hasObs ? Infinity : null;
  let curJoints = joints;
  let curMotors = extractMotors(joints, activeJointIds);
  let curBranchKey = preferredBranchKey;
  let prevPt = points[0];
  const motorWaypoints: Array<Partial<Record<JointId, number>>> = [];

  for (let k = 1; k < points.length; k++) {
    const wpTarget = points[k];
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
    const nextMotors = extractMotors(nextJoints, activeJointIds);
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

    // Unconditional flat solid floor check for every waypoint & midpoint (independent of obstacles)
    if (fastFk) {
      const wpFloor = assessFastArmFloorClearance(
        fastFk,
        res.solvedOutputAnglesRad,
        floorSurfaceZM,
        linkRadiusM,
      );
      if (!wpFloor.clear) {
        return {
          ok: false,
          reason: `arm (${wpFloor.worstPart}) would cross below flat solid surface (Z = ${(wpFloor.worstZM * 1000).toFixed(1)} mm)`,
        };
      }
      const midMotorsFloor = interpolateMotors(curMotors, nextMotors, activeJointIds, 0.5);
      const midOutFloor = fastMotorsToOutput(fastFk, midMotorsFloor, model);
      const midFloor = assessFastArmFloorClearance(
        fastFk,
        midOutFloor,
        floorSurfaceZM,
        linkRadiusM,
      );
      if (!midFloor.clear) {
        return {
          ok: false,
          reason: `arm (${midFloor.worstPart}) midpoint would cross below flat solid surface (Z = ${(midFloor.worstZM * 1000).toFixed(1)} mm)`,
        };
      }
    } else {
      const floorFk = computeForwardKinematics(placements, nextJoints, transmissions, model);
      const wpFloor = assessArmFloorClearanceFromFk(
        placements,
        floorFk,
        endEffector,
        floorSurfaceZM,
        linkRadiusM,
      );
      if (!wpFloor.clear) {
        return {
          ok: false,
          reason: `arm (${wpFloor.worstPart}) would cross below flat solid surface (Z = ${(wpFloor.worstZM * 1000).toFixed(1)} mm)`,
        };
      }
    }

    const wpFk =
      !fastFk && ((enforceSafePosture && useAnalytical4) || hasObs)
        ? computeForwardKinematics(placements, nextJoints, transmissions, model)
        : null;

    if (enforceSafePosture && useAnalytical4) {
      if (fastFk) {
        const fastRes = evaluateFastArmClearance(
          fastFk,
          res.solvedOutputAnglesRad,
          obstacles,
          linkRadiusM,
        );
        if (fastRes.j3Z !== null && fastRes.j3Z < 0.03) return { ok: false };
        if (hasObs) {
          if (!fastRes.clear) {
            return { ok: false, reason: `${fastRes.worstPart} clearance ${(fastRes.armClearanceM * 1000).toFixed(1)} mm` };
          }
          minClearance = Math.min(minClearance!, fastRes.armClearanceM);
          const midMotors = interpolateMotors(curMotors, nextMotors, activeJointIds, 0.5);
          const midOut = fastMotorsToOutput(fastFk, midMotors, model);
          const midRes = evaluateFastArmClearance(fastFk, midOut, obstacles, linkRadiusM);
          if (!midRes.clear) {
            return { ok: false, reason: `${midRes.worstPart} midpoint clearance ${(midRes.armClearanceM * 1000).toFixed(1)} mm` };
          }
          minClearance = Math.min(minClearance!, midRes.armClearanceM);
        }
      } else if (wpFk) {
        const ax3 = wpFk.jointWorldAxes.find((a) => a.jointId === 'J3');
        if (ax3 && ax3.originWorld[2] < 0.03) return { ok: false };
        if (hasObs) {
          const clr = assessArmClearanceAgainstObstaclesFromFk(placements, wpFk, endEffector, obstacles, linkRadiusM);
          if (!clr.clear) return { ok: false, reason: `${clr.worstPart} clearance ${(clr.armClearanceM * 1000).toFixed(1)} mm` };
          minClearance = Math.min(minClearance!, clr.armClearanceM);
          const midMotors = interpolateMotors(curMotors, nextMotors, activeJointIds, 0.5);
          const midJoints = buildJointsWithMotors(curJoints, midMotors);
          const midClr = assessArmClearanceAgainstObstacles(placements, midJoints, transmissions, endEffector, obstacles, linkRadiusM, model);
          if (!midClr.clear) return { ok: false, reason: `${midClr.worstPart} midpoint clearance ${(midClr.armClearanceM * 1000).toFixed(1)} mm` };
          minClearance = Math.min(minClearance!, midClr.armClearanceM);
        }
      }
    } else if (hasObs) {
      if (fastFk) {
        const fastRes = evaluateFastArmClearance(fastFk, res.solvedOutputAnglesRad, obstacles, linkRadiusM);
        if (!fastRes.clear) {
          return { ok: false, reason: `${fastRes.worstPart} clearance ${(fastRes.armClearanceM * 1000).toFixed(1)} mm` };
        }
        minClearance = Math.min(minClearance!, fastRes.armClearanceM);
        const midMotors = interpolateMotors(curMotors, nextMotors, activeJointIds, 0.5);
        const midOut = fastMotorsToOutput(fastFk, midMotors, model);
        const midRes = evaluateFastArmClearance(fastFk, midOut, obstacles, linkRadiusM);
        if (!midRes.clear) {
          return { ok: false, reason: `${midRes.worstPart} midpoint clearance ${(midRes.armClearanceM * 1000).toFixed(1)} mm` };
        }
        minClearance = Math.min(minClearance!, midRes.armClearanceM);
      } else if (wpFk) {
        const clr = assessArmClearanceAgainstObstaclesFromFk(placements, wpFk, endEffector, obstacles, linkRadiusM);
        if (!clr.clear) return { ok: false, reason: `${clr.worstPart} clearance ${(clr.armClearanceM * 1000).toFixed(1)} mm` };
        minClearance = Math.min(minClearance!, clr.armClearanceM);
        const midMotors = interpolateMotors(curMotors, nextMotors, activeJointIds, 0.5);
        const midJoints = buildJointsWithMotors(curJoints, midMotors);
        const midClr = assessArmClearanceAgainstObstacles(placements, midJoints, transmissions, endEffector, obstacles, linkRadiusM, model);
        if (!midClr.clear) return { ok: false, reason: `${midClr.worstPart} midpoint clearance ${(midClr.armClearanceM * 1000).toFixed(1)} mm` };
        minClearance = Math.min(minClearance!, midClr.armClearanceM);
      }
    }

    minSigma = Math.min(minSigma, nextSing.minSigmaMPerRad);
    curJoints = nextJoints;
    curMotors = nextMotors;
    curOut = res.solvedOutputAnglesRad;
    curSing = nextSing;
    curBranchKey = nextBranchKey ?? curBranchKey;
    prevPt = wpTarget;
    motorWaypoints.push(nextMotors);
  }

  return {
    ok: true,
    motorWaypoints,
    finalMotorAnglesRad: motorWaypoints[motorWaypoints.length - 1],
    chosenBranchKey: curBranchKey,
    minSigmaMPerRad: minSigma,
    minObstacleClearanceM:
      minClearance !== null && Number.isFinite(minClearance) ? minClearance : null,
    strategy,
  };
}

/**
 * Validates an existing sequence of motor waypoints (plus midpoints) against
 * the obstacle cube's full-arm safety envelope.
 */
function checkMotorWaypointsObstacleClearance(params: {
  placements: Record<string, ComponentPlacement>;
  joints: Record<JointId, JointDef>;
  transmissions: Record<string, TransmissionDef>;
  endEffector: EndEffectorConfig;
  activeJointIds: JointId[];
  startMotors: Partial<Record<JointId, number>>;
  motorWaypoints: Array<Partial<Record<JointId, number>>>;
  obstacles: ObstacleCubeConfig[];
  fastFk?: FastPoEFkKernel | null;
  model: ITransmissionModel;
}): { clear: boolean; minClearanceM: number; worstPart: string; worstObstacleName: string | null } {
  const {
    placements,
    joints,
    transmissions,
    endEffector,
    activeJointIds,
    startMotors,
    motorWaypoints,
    obstacles,
    fastFk,
    model,
  } = params;

  if (obstacles.length === 0) {
    return { clear: true, minClearanceM: Infinity, worstPart: 'TCP', worstObstacleName: null };
  }
  const linkRadiusM = getLinkCylinderRadiusM(obstacles[0]);

  let minClearanceM = Infinity;
  let worstPart = 'TCP';
  let worstObstacleName: string | null = null;
  let prev = startMotors;

  for (let i = 0; i < motorWaypoints.length; i++) {
    const curr = motorWaypoints[i];
    const mid = interpolateMotors(prev, curr, activeJointIds, 0.5);
    for (const m of [mid, curr]) {
      const clr = fastFk
        ? evaluateFastArmClearance(fastFk, fastMotorsToOutput(fastFk, m, model), obstacles, linkRadiusM)
        : assessArmClearanceAgainstObstacles(
            placements,
            buildJointsWithMotors(joints, m),
            transmissions,
            endEffector,
            obstacles,
            linkRadiusM,
            model,
          );
      if (clr.armClearanceM < minClearanceM) {
        minClearanceM = clr.armClearanceM;
        worstPart = clr.worstPart;
        worstObstacleName = clr.worstObstacleName;
      }
      if (!clr.clear) {
        return { clear: false, minClearanceM, worstPart, worstObstacleName };
      }
    }
    prev = curr;
  }

  return {
    clear: true,
    minClearanceM: Number.isFinite(minClearanceM) ? minClearanceM : 0,
    worstPart,
    worstObstacleName,
  };
}

/**
 * Subdivides a joint-space move from -> to at <= 6° max joint output step.
 * Joint-space motion has bounded joint velocities everywhere, so we do NOT reject
 * intermediate poses for Cartesian singularities (matching MoveIt/OMPL C-space planning).
 */
function validateJointInterpolationLeg(params: {
  placements: Record<string, ComponentPlacement>;
  joints: Record<JointId, JointDef>;
  transmissions: Record<string, TransmissionDef>;
  endEffector: EndEffectorConfig;
  activeJointIds: JointId[];
  fromMotors: Partial<Record<JointId, number>>;
  toMotors: Partial<Record<JointId, number>>;
  useAnalytical4: boolean;
  lateralOffsetM: number;
  enforceSafePosture: boolean;
  allowOverheadBasePass?: boolean;
  obstacles: ObstacleCubeConfig[];
  fastFk?: FastPoEFkKernel | null;
  floorSurfaceZM?: number;
  linkRadiusM?: number;
  model: ITransmissionModel;
}):
  | {
      ok: true;
      motorWaypoints: Array<Partial<Record<JointId, number>>>;
      minSigmaMPerRad: number;
      minObstacleClearanceM: number;
    }
  | { ok: false } {
  const {
    placements,
    joints,
    transmissions,
    endEffector,
    activeJointIds,
    fromMotors,
    toMotors,
    useAnalytical4,
    enforceSafePosture,
    obstacles,
    fastFk,
    floorSurfaceZM = DEFAULT_FLOOR_SURFACE_Z_M,
    model,
  } = params;

  const linkRadiusM =
    params.linkRadiusM ?? (obstacles.length > 0 ? getLinkCylinderRadiusM(obstacles[0]) : 0.022);
  const ratios = getJointRatios(joints, transmissions, activeJointIds);
  let maxOutDelta = 0;
  for (const jid of activeJointIds) {
    const r = Math.max(ratios[jid] ?? 1, 1e-6);
    const d = Math.abs((toMotors[jid] ?? 0) - (fromMotors[jid] ?? 0)) / r;
    if (d > maxOutDelta) maxOutDelta = d;
  }
  const maxStepRad = (6 * Math.PI) / 180;
  const steps = Math.max(2, Math.min(64, Math.ceil(maxOutDelta / maxStepRad)));

  let minClearance = Infinity;
  const waypoints: Array<Partial<Record<JointId, number>>> = [];

  for (let i = 1; i <= steps; i++) {
    const m = interpolateMotors(fromMotors, toMotors, activeJointIds, i / steps);
    if (fastFk) {
      const outObj = fastMotorsToOutput(fastFk, m, model);
      for (const jid of activeJointIds) {
        const lim = joints[jid].limits;
        const out = outObj[jid] ?? 0;
        if (lim != null && (out < lim.min - 1e-5 || out > lim.max + 1e-5)) return { ok: false };
      }
      const floor = assessFastArmFloorClearance(fastFk, outObj, floorSurfaceZM, linkRadiusM);
      if (!floor.clear) return { ok: false };
      const clr = evaluateFastArmClearance(fastFk, outObj, obstacles, linkRadiusM);
      if (enforceSafePosture && useAnalytical4 && clr.j3Z !== null && clr.j3Z < 0.03) {
        return { ok: false };
      }
      if (!clr.clear) return { ok: false };
      minClearance = Math.min(minClearance, clr.armClearanceM);
    } else {
      const j = buildJointsWithMotors(joints, m);
      const fk = computeForwardKinematics(placements, j, transmissions, model);
      for (const jid of activeJointIds) {
        const lim = joints[jid].limits;
        const out = fk.jointStates[jid].outputAngleRad;
        if (lim != null && (out < lim.min - 1e-5 || out > lim.max + 1e-5)) return { ok: false };
      }
      const floor = assessArmFloorClearanceFromFk(placements, fk, endEffector, floorSurfaceZM, linkRadiusM);
      if (!floor.clear) return { ok: false };
      if (enforceSafePosture && useAnalytical4) {
        const ax3 = fk.jointWorldAxes.find((a) => a.jointId === 'J3');
        if (ax3 && ax3.originWorld[2] < 0.03) return { ok: false };
      }
      const clr = assessArmClearanceAgainstObstaclesFromFk(placements, fk, endEffector, obstacles, linkRadiusM);
      if (!clr.clear) return { ok: false };
      minClearance = Math.min(minClearance, clr.armClearanceM);
    }
    waypoints.push(m);
  }

  return {
    ok: true,
    motorWaypoints: waypoints,
    minSigmaMPerRad: 0.05,
    minObstacleClearanceM: Number.isFinite(minClearance) ? minClearance : 0,
  };
}

/**
 * Multi-pitch obstacle-aware goal IK sweep: finds up to 6 distinct full-arm-cylinder-clear
 * goal configurations for `targetWorld` (plus continuous J1 +/- 2pi back-swing variants).
 */
function solveClearGoalPoses(params: {
  placements: Record<string, ComponentPlacement>;
  joints: Record<JointId, JointDef>;
  transmissions: Record<string, TransmissionDef>;
  endEffector: EndEffectorConfig;
  activeJointIds: JointId[];
  targetWorld: Vec3;
  solverMode: IkSolverMode;
  pitchMode: IkPitchMode;
  targetPitchRad: number;
  branchPreference: IkBranchPreference;
  preferredBranchKey: string | null;
  enforceSafePosture: boolean;
  obstacles: ObstacleCubeConfig[];
  fastFk?: FastPoEFkKernel | null;
  floorSurfaceZM?: number;
  linkRadiusM?: number;
  model: ITransmissionModel;
}): Array<{ motors: Partial<Record<JointId, number>>; branchKey: string | null; clearanceM: number; distRad: number }> {
  const {
    placements,
    joints,
    transmissions,
    endEffector,
    activeJointIds,
    targetWorld,
    solverMode,
    pitchMode,
    targetPitchRad,
    branchPreference,
    preferredBranchKey,
    enforceSafePosture,
    obstacles,
    fastFk,
    floorSurfaceZM = DEFAULT_FLOOR_SURFACE_Z_M,
    model,
  } = params;

  const { useAnalytical4, useAnalytical3 } = solveIkContext(
    placements,
    joints,
    transmissions,
    endEffector,
    activeJointIds,
    solverMode,
    model,
  );
  const linkRadiusM =
    params.linkRadiusM ?? (obstacles.length > 0 ? getLinkCylinderRadiusM(obstacles[0]) : 0.022);
  const startMotors = extractMotors(joints, activeJointIds);
  const ratios = getJointRatios(joints, transmissions, activeJointIds);

  const pitchCandidates: Array<{ mode: IkPitchMode; rad: number }> =
    pitchMode === 'auto' && useAnalytical4
      ? [
          { mode: 'auto', rad: targetPitchRad },
          ...[0, -30, 30, -60, 60, -90, 90, -120, 120, -15, 15, -45, 45, -75, 75].map((d) => ({
            mode: 'fixed' as IkPitchMode,
            rad: (d * Math.PI) / 180,
          })),
        ]
      : [{ mode: pitchMode, rad: targetPitchRad }];

  const found: Array<{ motors: Partial<Record<JointId, number>>; branchKey: string | null; clearanceM: number; distRad: number }> = [];

  for (const pc of pitchCandidates) {
    const res = useAnalytical4
      ? solveAnalytical4DofIk({
          placements,
          joints,
          transmissions,
          endEffector,
          targetPositionWorld: targetWorld,
          options: {
            branchPreference,
            preferredBranchKey,
            pitchMode: pc.mode,
            targetPitchRad: pc.rad,
            enforceSafePosture,
            model,
          },
        })
      : useAnalytical3
        ? solveAnalytical3DofIk({
            placements,
            joints,
            transmissions,
            endEffector,
            targetPositionWorld: targetWorld,
            options: {
              branchPreference,
              preferredBranchKey,
              model,
            },
          })
        : solveInverseKinematics({
            placements,
            joints,
            transmissions,
            endEffector,
            targetPositionWorld: targetWorld,
            options: { multiStart: true, model },
          });

    if (res.status !== 'reached') continue;

    let limitsOk = true;
    for (const jid of activeJointIds) {
      const lim = joints[jid].limits;
      const out = res.solvedOutputAnglesRad[jid];
      if (lim != null && out !== undefined && (out < lim.min - 1e-5 || out > lim.max + 1e-5)) {
        limitsOk = false;
        break;
      }
    }
    if (!limitsOk) continue;

    const branchKey =
      res.branches && res.selectedBranchIndex !== undefined
        ? (res.branches[res.selectedBranchIndex]?.branchKey ?? preferredBranchKey)
        : preferredBranchKey;
    if (enforceSafePosture && useAnalytical4 && branchKey && !branchKey.startsWith('back:')) {
      continue;
    }

    const floorClr = fastFk
      ? assessFastArmFloorClearance(fastFk, res.solvedOutputAnglesRad, floorSurfaceZM, linkRadiusM)
      : assessArmFloorClearance(
          placements,
          buildJointsWithMotors(joints, res.solvedMotorAnglesRad),
          transmissions,
          endEffector,
          floorSurfaceZM,
          linkRadiusM,
          model,
        );
    if (!floorClr.clear) continue;

    const clr = fastFk
      ? evaluateFastArmClearance(fastFk, res.solvedOutputAnglesRad, obstacles, linkRadiusM)
      : assessArmClearanceAgainstObstacles(
          placements,
          buildJointsWithMotors(joints, res.solvedMotorAnglesRad),
          transmissions,
          endEffector,
          obstacles,
          linkRadiusM,
          model,
        );
    if (enforceSafePosture && useAnalytical4 && 'j3Z' in clr && clr.j3Z !== null && clr.j3Z < 0.03) {
      continue;
    }
    if (!clr.clear) continue;

    const motors = extractMotors(buildJointsWithMotors(joints, res.solvedMotorAnglesRad), activeJointIds);
    // Deduplicate poses within 0.08 rad output distance
    let dup = false;
    for (const f of found) {
      let maxDiff = 0;
      for (const jid of activeJointIds) {
        const r = Math.max(ratios[jid] ?? 1, 1e-6);
        maxDiff = Math.max(maxDiff, Math.abs((f.motors[jid] ?? 0) - (motors[jid] ?? 0)) / r);
      }
      if (maxDiff < 0.08) {
        dup = true;
        break;
      }
    }
    if (dup) continue;

    let distSq = 0;
    for (const jid of activeJointIds) {
      const r = Math.max(ratios[jid] ?? 1, 1e-6);
      const d = ((motors[jid] ?? 0) - (startMotors[jid] ?? 0)) / r;
      distSq += d * d;
    }
    found.push({ motors, branchKey, clearanceM: clr.armClearanceM, distRad: Math.sqrt(distSq) });
    if (found.length >= 6) break;
  }

  found.sort((a, b) => a.distRad - b.distRad);

  // Append J1 +/- 2pi continuous wrap variants so Bi-RRT-Connect can swing behind walled sectors
  if (found.length > 0 && activeJointIds.includes('J1')) {
    const j1 = joints.J1;
    const j1Ratio = Math.max(ratios.J1 ?? 1, 1e-6);
    const best = found[0];
    const baseOut = fastFk
      ? (fastMotorsToOutput(fastFk, best.motors, model).J1 ?? 0)
      : 0;
    for (const sign of [1, -1] as const) {
      const altOut = baseOut + sign * 2 * Math.PI;
      if (j1.limits != null && (altOut < j1.limits.min + 1e-4 || altOut > j1.limits.max - 1e-4)) {
        continue;
      }
      found.push({
        motors: {
          ...best.motors,
          J1: (best.motors.J1 ?? 0) + sign * 2 * Math.PI * j1Ratio,
        },
        branchKey: best.branchKey,
        clearanceM: best.clearanceM,
        distRad: best.distRad + 2 * Math.PI,
      });
    }
  }

  return found;
}

function solveClearPoseForJointVia(params: {
  placements: Record<string, ComponentPlacement>;
  joints: Record<JointId, JointDef>;
  transmissions: Record<string, TransmissionDef>;
  endEffector: EndEffectorConfig;
  activeJointIds: JointId[];
  targetWorld: Vec3;
  solverMode: IkSolverMode;
  pitchMode: IkPitchMode;
  targetPitchRad: number;
  branchPreference: IkBranchPreference;
  preferredBranchKey: string | null;
  enforceSafePosture: boolean;
  obstacles: ObstacleCubeConfig[];
  fastFk?: FastPoEFkKernel | null;
  floorSurfaceZM?: number;
  linkRadiusM?: number;
  model: ITransmissionModel;
}): { ok: true; motors: Partial<Record<JointId, number>>; branchKey: string | null } | { ok: false } {
  const poses = solveClearGoalPoses(params);
  if (poses.length === 0) return { ok: false };
  return { ok: true, motors: poses[0].motors, branchKey: poses[0].branchKey };
}

/**
 * Samples and validates a smooth Cubic Bezier arch with vertical takeoff and touchdown
 * tangents between startTcp (P0) and targetWorld (P3):
 *   P1 = [P0.x, P0.y, zArch],  P2 = [P3.x, P3.y, zArch]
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
  obstacles: ObstacleCubeConfig[];
  fastFk?: FastPoEFkKernel | null;
  floorSurfaceZM?: number;
  linkRadiusM?: number;
  model: ITransmissionModel;
}): LegValidationResult {
  const { startTcp, targetWorld, zArch, obstacles } = params;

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

  let curveLen = 0;
  let prevSample = p0;
  for (let i = 1; i <= 16; i++) {
    const pt = evalBezier(i / 16);
    curveLen += dist3(prevSample, pt);
    prevSample = pt;
  }
  const numSteps = Math.max(18, Math.min(64, Math.ceil(curveLen / BEZIER_SAMPLE_SPACING_M)));
  const points: Vec3[] = [p0];
  for (let k = 1; k < numSteps; k++) {
    points.push(evalBezier(k / numSteps));
  }
  points.push(p3);

  if (obstacles.length > 0) {
    for (let i = 0; i < points.length; i++) {
      if (tcpCylinderClearanceFromObstacles(points[i], obstacles).clearanceM < -OBSTACLE_CLEARANCE_TOL_M) {
        return { ok: false, reason: 'nominal curve enters obstacle safety zone' };
      }
    }
  }

  return validateCartesianCurveLeg({
    ...params,
    points,
    strategy: obstacles.length > 0 ? 'clear' : 'none',
    checkBaseClearance: false,
  });
}

function planObstacleAwareLeg(params: {
  placements: Record<string, ComponentPlacement>;
  joints: Record<JointId, JointDef>;
  transmissions: Record<string, TransmissionDef>;
  endEffector: EndEffectorConfig;
  activeJointIds: JointId[];
  ratios: Partial<Record<JointId, number>>;
  startTcp: Vec3;
  targetWorld: Vec3;
  nominalBezierZArch?: number;
  liftHeightM: number;
  solverMode: IkSolverMode;
  pitchMode: IkPitchMode;
  targetPitchRad: number;
  branchPreference: IkBranchPreference;
  preferredBranchKey: string | null;
  j4LockEnabled: boolean;
  j4LockedAngleDeg: number;
  enforceSafePosture: boolean;
  obstacles: ObstacleCubeConfig[];
  fastFk?: FastPoEFkKernel | null;
  floorSurfaceZM?: number;
  linkRadiusM?: number;
  model: ITransmissionModel;
}):
  | {
      ok: true;
      motorWaypoints: Array<Partial<Record<JointId, number>>>;
      finalMotorAnglesRad: Partial<Record<JointId, number>>;
      chosenBranchKey: string | null;
      minSigmaMPerRad: number;
      minObstacleClearanceM: number | null;
      pathType: 'cartesian' | 'joint_space';
      strategy: ObstacleDetourStrategy;
    }
  | { ok: false; warning: string } {
  const {
    placements,
    joints,
    transmissions,
    endEffector,
    activeJointIds,
    ratios,
    startTcp,
    targetWorld,
    nominalBezierZArch,
    liftHeightM,
    solverMode,
    pitchMode,
    targetPitchRad,
    branchPreference,
    preferredBranchKey,
    j4LockEnabled,
    j4LockedAngleDeg,
    enforceSafePosture,
    obstacles,
    fastFk,
    floorSurfaceZM = DEFAULT_FLOOR_SURFACE_Z_M,
    model,
  } = params;

  const hasObs = obstacles.length > 0;
  const linkRadiusM =
    params.linkRadiusM ?? (hasObs ? getLinkCylinderRadiusM(obstacles[0]) : 0.022);
  const startMotors = extractMotors(joints, activeJointIds);
  let lastNominalError = '';

  // 1. Nominal leg attempt (plus elevated Bezier arch attempts if floor clearance blocks nominal arch)
  if (nominalBezierZArch !== undefined) {
    const zCandidates = hasObs
      ? [nominalBezierZArch]
      : [nominalBezierZArch, nominalBezierZArch + 0.04, nominalBezierZArch + 0.08];
    for (const zCand of zCandidates) {
      const nom = planSmoothBezierLeg({
        placements,
        joints,
        transmissions,
        endEffector,
        activeJointIds,
        startTcp,
        targetWorld,
        zArch: zCand,
        solverMode,
        pitchMode,
        targetPitchRad,
        preferredBranchKey,
        enforceSafePosture,
        obstacles,
        fastFk,
        floorSurfaceZM,
        linkRadiusM,
        model,
      });
      if (nom.ok) {
        return {
          ok: true,
          motorWaypoints: nom.motorWaypoints,
          finalMotorAnglesRad: nom.finalMotorAnglesRad,
          chosenBranchKey: nom.chosenBranchKey,
          minSigmaMPerRad: nom.minSigmaMPerRad,
          minObstacleClearanceM: nom.minObstacleClearanceM,
          pathType: 'cartesian',
          strategy: hasObs ? 'clear' : 'none',
        };
      }
      lastNominalError = nom.reason ?? '';
    }
  } else {
    const plan = planSmoothIkMotion({
      placements,
      joints,
      transmissions,
      endEffector,
      targetPositionWorld: targetWorld,
      solverMode,
      pitchMode,
      targetPitchRad,
      branchPreference,
      preferredBranchKey,
      isLiveDrag: false,
      j4LockEnabled,
      j4LockedAngleDeg,
      enforceSafePosture,
      floorSurfaceZM,
      linkRadiusM,
      model,
    });
    if (!plan.blocked && plan.finalMotorAnglesRad && plan.motorWaypoints.length > 0) {
      if (!hasObs) {
        return {
          ok: true,
          motorWaypoints: plan.motorWaypoints,
          finalMotorAnglesRad: plan.finalMotorAnglesRad,
          chosenBranchKey: plan.chosenBranchKey ?? preferredBranchKey,
          minSigmaMPerRad:
            typeof plan.result.minSigmaMPerRad === 'number' &&
            Number.isFinite(plan.result.minSigmaMPerRad)
              ? plan.result.minSigmaMPerRad
              : Infinity,
          minObstacleClearanceM: null,
          pathType: plan.result.pathType === 'joint_space' ? 'joint_space' : 'cartesian',
          strategy: 'none',
        };
      }
      const clr = checkMotorWaypointsObstacleClearance({
        placements,
        joints,
        transmissions,
        endEffector,
        activeJointIds,
        startMotors,
        motorWaypoints: plan.motorWaypoints,
        obstacles,
        fastFk,
        model,
      });
      if (clr.clear) {
        return {
          ok: true,
          motorWaypoints: plan.motorWaypoints,
          finalMotorAnglesRad: plan.finalMotorAnglesRad,
          chosenBranchKey: plan.chosenBranchKey ?? preferredBranchKey,
          minSigmaMPerRad:
            typeof plan.result.minSigmaMPerRad === 'number' &&
            Number.isFinite(plan.result.minSigmaMPerRad)
              ? plan.result.minSigmaMPerRad
              : Infinity,
          minObstacleClearanceM: clr.minClearanceM,
          pathType: plan.result.pathType === 'joint_space' ? 'joint_space' : 'cartesian',
          strategy: 'clear',
        };
      }
      lastNominalError = `${clr.worstPart}${clr.worstObstacleName ? ` vs ${clr.worstObstacleName}` : ''} clearance ${(clr.minClearanceM * 1000).toFixed(1)} mm`;
    } else {
      lastNominalError = plan.warning ?? plan.result.message;
    }
  }

  if (!hasObs) {
    return {
      ok: false,
      warning: lastNominalError || 'Could not compute a valid smooth path.',
    };
  }

  const pickBestCurve = (
    cands: Array<{ strategy: ObstacleDetourStrategy; points: Vec3[] }>,
    allowBasePass = false,
  ): LegValidationSuccess | null => {
    let bestDetour: LegValidationSuccess | null = null;
    let bestArc = Infinity;
    let bestClearance = -Infinity;
    for (const cand of cands) {
      const val = validateCartesianCurveLeg({
        placements,
        joints,
        transmissions,
        endEffector,
        activeJointIds,
        points: cand.points,
        solverMode,
        pitchMode,
        targetPitchRad,
        preferredBranchKey,
        enforceSafePosture,
        obstacles,
        fastFk,
        floorSurfaceZM,
        linkRadiusM,
        strategy: cand.strategy,
        checkBaseClearance: !allowBasePass,
        model,
      });
      if (!val.ok) continue;
      const { totalArcRad } = computeCumulativeArcLength(
        [startMotors, ...val.motorWaypoints],
        activeJointIds,
        ratios,
      );
      const clr = val.minObstacleClearanceM ?? 0;
      if (
        bestDetour === null ||
        totalArcRad < bestArc - 1e-3 ||
        (Math.abs(totalArcRad - bestArc) <= 1e-3 && clr > bestClearance)
      ) {
        bestDetour = val;
        bestArc = totalArcRad;
        bestClearance = clr;
      }
    }
    return bestDetour;
  };

  // Tier 2: Multi-turn Road-Overtake & Slalom S-Bends
  const overtakeDetour = pickBestCurve(
    generateRoadOvertakeCurves(startTcp, targetWorld, obstacles, liftHeightM),
  );
  if (overtakeDetour !== null) {
    return {
      ok: true,
      motorWaypoints: overtakeDetour.motorWaypoints,
      finalMotorAnglesRad: overtakeDetour.finalMotorAnglesRad,
      chosenBranchKey: overtakeDetour.chosenBranchKey,
      minSigmaMPerRad: overtakeDetour.minSigmaMPerRad,
      minObstacleClearanceM: overtakeDetour.minObstacleClearanceM,
      pathType: 'cartesian',
      strategy: overtakeDetour.strategy,
    };
  }

  // Tier 3: Bounded Multi-Obstacle 3D Voxel A* (allow elevated paths over base axis)
  const geom4Reach = extract4DofGeometry(placements, joints, transmissions, endEffector, undefined, model);
  const j2Pos = fastFk?.p2Zero ?? null;
  const astarPts = planVoxelAStar3D({
    start: startTcp,
    goal: targetWorld,
    obstacles,
    maxReachM: geom4Reach ? geom4Reach.maxReachM + 0.04 : undefined,
    shoulderOriginWorld: j2Pos ?? undefined,
    floorSurfaceZM,
    linkRadiusM,
  });
  if (astarPts && astarPts.length >= 2) {
    const highOverBase = astarPts.every(
      (p) => Math.hypot(p[0], p[1]) >= 0.055 || p[2] > 0.22,
    );
    const astarVal = validateCartesianCurveLeg({
      placements,
      joints,
      transmissions,
      endEffector,
      activeJointIds,
      points: astarPts,
      solverMode,
      pitchMode,
      targetPitchRad,
      preferredBranchKey,
      enforceSafePosture,
      obstacles,
      fastFk,
      floorSurfaceZM,
      linkRadiusM,
      strategy: 'astar_3d',
      checkBaseClearance: !highOverBase,
      model,
    });
    if (astarVal.ok) {
      return {
        ok: true,
        motorWaypoints: astarVal.motorWaypoints,
        finalMotorAnglesRad: astarVal.finalMotorAnglesRad,
        chosenBranchKey: astarVal.chosenBranchKey,
        minSigmaMPerRad: astarVal.minSigmaMPerRad,
        minObstacleClearanceM: astarVal.minObstacleClearanceM,
        pathType: 'cartesian',
        strategy: 'astar_3d',
      };
    }
  }

  // Tier 4: Smooth Single-Arch & Potential-Push Fallback Curves
  const fallbackDetour = pickBestCurve(
    generateObstacleFallbackCurves(startTcp, targetWorld, obstacles, liftHeightM),
  );
  if (fallbackDetour !== null) {
    return {
      ok: true,
      motorWaypoints: fallbackDetour.motorWaypoints,
      finalMotorAnglesRad: fallbackDetour.finalMotorAnglesRad,
      chosenBranchKey: fallbackDetour.chosenBranchKey,
      minSigmaMPerRad: fallbackDetour.minSigmaMPerRad,
      minObstacleClearanceM: fallbackDetour.minObstacleClearanceM,
      pathType: 'cartesian',
      strategy: fallbackDetour.strategy,
    };
  }

  // Tier 5: Multi-Goal Fast PoE Bi-RRT-Connect (2,000 iters + OMPL 3-stage simplifier) + direct/via
  const { useAnalytical4, lateralOffsetM } = solveIkContext(
    placements,
    joints,
    transmissions,
    endEffector,
    activeJointIds,
    solverMode,
    model,
  );

  const goalPoses = solveClearGoalPoses({
    placements,
    joints,
    transmissions,
    endEffector,
    activeJointIds,
    targetWorld,
    solverMode,
    pitchMode,
    targetPitchRad,
    branchPreference,
    preferredBranchKey,
    enforceSafePosture,
    obstacles,
    fastFk,
    floorSurfaceZM,
    linkRadiusM,
    model,
  });

  if (goalPoses.length > 0) {
    // 5a: Direct joint-space check against any clear multi-pitch goal
    for (const gp of goalPoses) {
      const direct = validateJointInterpolationLeg({
        placements,
        joints,
        transmissions,
        endEffector,
        activeJointIds,
        fromMotors: startMotors,
        toMotors: gp.motors,
        useAnalytical4,
        lateralOffsetM,
        enforceSafePosture,
        obstacles,
        fastFk,
        floorSurfaceZM,
        linkRadiusM,
        model,
      });
      if (direct.ok) {
        return {
          ok: true,
          motorWaypoints: direct.motorWaypoints,
          finalMotorAnglesRad: gp.motors,
          chosenBranchKey: gp.branchKey,
          minSigmaMPerRad: direct.minSigmaMPerRad,
          minObstacleClearanceM: direct.minObstacleClearanceM,
          pathType: 'joint_space',
          strategy: 'joint_via',
        };
      }
    }

    // 5b: High-budget multi-goal Bi-RRT-Connect (2,000 iters, includes J1 +/- 2pi back-swing goals)
    const rrtRes = planBiRrtConnect4D({
      placements,
      joints,
      transmissions,
      endEffector,
      activeJointIds,
      startMotors,
      goalMotorsList: goalPoses.map((g) => g.motors),
      fastFk,
      useAnalytical4,
      lateralOffsetM,
      enforceSafePosture,
      j4LockEnabled,
      j4LockedAngleDeg,
      obstacles,
      maxIterations: 2000,
      floorSurfaceZM,
      linkRadiusM,
      model,
    });
    if (rrtRes.ok) {
      const chosenGoal = goalPoses[rrtRes.finalGoalIndex] ?? goalPoses[0];
      return {
        ok: true,
        motorWaypoints: rrtRes.motorWaypoints,
        finalMotorAnglesRad: rrtRes.motorWaypoints[rrtRes.motorWaypoints.length - 1],
        chosenBranchKey: chosenGoal.branchKey,
        minSigmaMPerRad: rrtRes.minSigmaMPerRad,
        minObstacleClearanceM: rrtRes.minObstacleClearanceM,
        pathType: 'joint_space',
        strategy: 'rrt_connect',
      };
    }

    // 5c: Cartesian via-point fallback
    const viaPoints = generateJointViaCandidates(startTcp, targetWorld, obstacles, liftHeightM);
    const primaryGoal = goalPoses[0];
    for (const viaPt of viaPoints) {
      const viaPose = solveClearPoseForJointVia({
        placements,
        joints,
        transmissions,
        endEffector,
        activeJointIds,
        targetWorld: viaPt,
        solverMode,
        pitchMode,
        targetPitchRad,
        branchPreference: 'auto',
        preferredBranchKey,
        enforceSafePosture,
        obstacles,
        fastFk,
        floorSurfaceZM,
        linkRadiusM,
        model,
      });
      if (!viaPose.ok) continue;
      const legA = validateJointInterpolationLeg({
        placements,
        joints,
        transmissions,
        endEffector,
        activeJointIds,
        fromMotors: startMotors,
        toMotors: viaPose.motors,
        useAnalytical4,
        lateralOffsetM,
        enforceSafePosture,
        obstacles,
        fastFk,
        floorSurfaceZM,
        linkRadiusM,
        model,
      });
      if (!legA.ok) continue;
      const legB = validateJointInterpolationLeg({
        placements,
        joints,
        transmissions,
        endEffector,
        activeJointIds,
        fromMotors: viaPose.motors,
        toMotors: primaryGoal.motors,
        useAnalytical4,
        lateralOffsetM,
        enforceSafePosture,
        obstacles,
        fastFk,
        floorSurfaceZM,
        linkRadiusM,
        model,
      });
      if (!legB.ok) continue;
      return {
        ok: true,
        motorWaypoints: [...legA.motorWaypoints, ...legB.motorWaypoints],
        finalMotorAnglesRad: primaryGoal.motors,
        chosenBranchKey: primaryGoal.branchKey,
        minSigmaMPerRad: Math.min(legA.minSigmaMPerRad, legB.minSigmaMPerRad),
        minObstacleClearanceM: Math.min(legA.minObstacleClearanceM, legB.minObstacleClearanceM),
        pathType: 'joint_space',
        strategy: 'joint_via',
      };
    }
  }

  return {
    ok: false,
    warning: lastNominalError
      ? `No obstacle-free path found (${lastNominalError}). Move/resize/remove obstacles or reduce safety radius.`
      : 'No obstacle-free path found within arm reach and limits. Move/resize/remove obstacles or reduce safety radius.',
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
    obstacle,
    obstacles,
    floorSurfaceZM = DEFAULT_FLOOR_SURFACE_Z_M,
    startAtPhase = 'approach_pick',
    model = defaultTransmissionModel,
  } = params;

  const activeObstacles: ObstacleCubeConfig[] = normalizeObstacleList(
    obstacles ?? obstacle,
  );
  const hasObstacles = activeObstacles.length > 0;
  // Always construct fastFk so solid-surface floor checks run fast even with zero obstacles
  const fastFk = createFastPoEFk(placements, joints, transmissions, endEffector, model);
  const linkRadiusM =
    params.linkCylinderRadiusM ?? (hasObstacles ? getLinkCylinderRadiusM(activeObstacles[0]) : 0.022);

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
  let usedDetourStrategy: ObstacleDetourStrategy = hasObstacles ? 'clear' : 'none';
  let minObstacleClearanceOverall: number | null = hasObstacles ? Infinity : null;
  let peakSpeed = 0;
  let peakAccel = 0;
  let peakJerk = 0;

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
      obstacleActive: hasObstacles,
      obstacleDetourStrategy: hasObstacles ? usedDetourStrategy : 'none',
      minObstacleClearanceM:
        minObstacleClearanceOverall !== null && Number.isFinite(minObstacleClearanceOverall)
          ? minObstacleClearanceOverall
          : null,
    });

  // Fail-fast flat solid surface check on start arm pose
  const startFloor = assessArmFloorClearanceFromFk(
    placements,
    startFkRaw,
    endEffector,
    floorSurfaceZM,
    linkRadiusM,
  );
  if (!startFloor.clear) {
    return fail(
      'approach_pick',
      `Start arm pose (${startFloor.worstPart}) crosses below the flat solid surface (Z = ${(startFloor.worstZM * 1000).toFixed(1)} mm < ${(startFloor.minAllowedZM * 1000).toFixed(1)} mm). Move the arm up above the surface.`,
    );
  }

  // Fail-fast mathematical 3D safe workspace sphere check (STRICTLY ignores obstacles)
  const safeSphere = computeSafeWorkspaceSphere({
    placements,
    joints: effectiveJoints,
    transmissions,
    endEffector,
    floorSurfaceZM,
    linkRadiusM,
    model,
  });
  if (safeSphere) {
    const kinCheck = {
      placements,
      joints: effectiveJoints,
      transmissions,
      endEffector,
      pitchMode: effectivePitchMode,
      targetPitchRad: effectiveTargetPitchRad,
      enforceSafePosture,
      j4LockEnabled,
      j4LockedAngleDeg,
      linkRadiusM,
      model,
    };
    if (startAtPhase === 'approach_pick') {
      const pickSafe = evaluatePointInSafeWorkspace(pickWorld, safeSphere, kinCheck);
      if (!pickSafe.safe) {
        return fail('approach_pick', `Approach Pick blocked — Pick point outside safe 3D range — ${pickSafe.reason}`);
      }
    }
    if (startAtPhase !== 'retreat_place') {
      const placeSafe = evaluatePointInSafeWorkspace(placeWorld, safeSphere, kinCheck);
      if (!placeSafe.safe) {
        return fail('transit', `Transit blocked — Place point outside safe 3D range — ${placeSafe.reason}`);
      }
    }
  }

  // Fail-fast obstacle validation on start arm pose, Pick, and Place
  if (hasObstacles) {
    const startClr = assessArmClearanceAgainstObstaclesFromFk(
      placements,
      startFkRaw,
      endEffector,
      activeObstacles,
      linkRadiusM,
    );
    if (!startClr.clear) {
      return fail(
        'approach_pick',
        `Start arm pose (${startClr.worstPart}) intersects ${startClr.worstObstacleName ?? 'obstacle'} safety zone (clearance ${(startClr.armClearanceM * 1000).toFixed(1)} mm). Move the arm or obstacle, or reduce safety radius.`,
      );
    }
    if (startAtPhase === 'approach_pick') {
      const pickClr = tcpCylinderClearanceFromObstacles(pickWorld, activeObstacles, linkRadiusM);
      if (pickClr.clearanceM < -OBSTACLE_CLEARANCE_TOL_M) {
        return fail(
          'approach_pick',
          `Pick point is inside ${pickClr.worstObstacle?.name ?? 'obstacle'} safety zone (clearance ${(pickClr.clearanceM * 1000).toFixed(1)} mm). Move obstacle/Pick point or reduce safety radius.`,
        );
      }
    }
    if (startAtPhase !== 'retreat_place') {
      const placeClr = tcpCylinderClearanceFromObstacles(placeWorld, activeObstacles, linkRadiusM);
      if (placeClr.clearanceM < -OBSTACLE_CLEARANCE_TOL_M) {
        return fail(
          'transit',
          `Place point is inside ${placeClr.worstObstacle?.name ?? 'obstacle'} safety zone (clearance ${(placeClr.clearanceM * 1000).toFixed(1)} mm). Move obstacle/Place point or reduce safety radius.`,
        );
      }
    }
  }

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

    const res = planObstacleAwareLeg({
      placements,
      joints: currJoints,
      transmissions,
      endEffector,
      activeJointIds,
      ratios,
      startTcp: tcpStart ? tcpStart.position : targetWorld,
      targetWorld,
      liftHeightM: clampedLift,
      solverMode: effectiveSolverMode,
      pitchMode: effectivePitchMode,
      targetPitchRad: effectiveTargetPitchRad,
      branchPreference,
      preferredBranchKey: currBranchKey,
      j4LockEnabled,
      j4LockedAngleDeg,
      enforceSafePosture,
      obstacles: activeObstacles,
      fastFk,
      floorSurfaceZM,
      linkRadiusM,
      model,
    });

    if (!res.ok) {
      return {
        ok: false,
        warning: `${PHASE_LABELS[phase]} failed — ${res.warning}`,
      };
    }

    if (Number.isFinite(res.minSigmaMPerRad)) {
      minSigmaOverall = Math.min(minSigmaOverall, res.minSigmaMPerRad);
    }
    if (hasObstacles) {
      usedDetourStrategy = mergeDetourStrategy(usedDetourStrategy, res.strategy);
      if (res.minObstacleClearanceM !== null && Number.isFinite(res.minObstacleClearanceM)) {
        minObstacleClearanceOverall = Math.min(
          minObstacleClearanceOverall!,
          res.minObstacleClearanceM,
        );
      }
    }

    const seg = buildMotionSegment({
      phase,
      startTimeSec: cursorTime,
      waypoints: [startMotors, ...res.motorWaypoints],
      activeJointIds,
      ratios,
      pathType: res.pathType,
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
      nextJoints: buildJointsWithMotors(currJoints, res.finalMotorAnglesRad),
      branchKey: res.chosenBranchKey ?? currBranchKey,
    };
  };

  const startFk = computeForwardKinematics(placements, currJoints, transmissions, model);
  const startTcpPose = computeEndEffectorWorldPose(
    placements,
    startFk.effectiveLocalTransforms,
    endEffector,
  );
  const startSide = detectJ4AzimuthSide(placements, currJoints, transmissions, model);

  if (startAtPhase === 'approach_pick') {
    // 1. Approach Pick (single smooth Bezier arch / road overtake when already in safe posture; else approach + descend)
    let approachedDirectlyToPick = false;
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
    const appRes = planObstacleAwareLeg({
      placements,
      joints: currJoints,
      transmissions,
      endEffector,
      activeJointIds,
      ratios,
      startTcp: startTcpPose.position,
      targetWorld: pickWorld,
      nominalBezierZArch: zArchApproach,
      liftHeightM: clampedLift,
      solverMode: effectiveSolverMode,
      pitchMode: effectivePitchMode,
      targetPitchRad: effectiveTargetPitchRad,
      branchPreference,
      preferredBranchKey: currBranchKey,
      j4LockEnabled,
      j4LockedAngleDeg,
      enforceSafePosture,
      obstacles: activeObstacles,
      fastFk,
      floorSurfaceZM,
      linkRadiusM,
      model,
    });
    if (appRes.ok) {
      if (Number.isFinite(appRes.minSigmaMPerRad)) {
        minSigmaOverall = Math.min(minSigmaOverall, appRes.minSigmaMPerRad);
      }
      if (hasObstacles) {
        usedDetourStrategy = mergeDetourStrategy(usedDetourStrategy, appRes.strategy);
        if (
          appRes.minObstacleClearanceM !== null &&
          Number.isFinite(appRes.minObstacleClearanceM)
        ) {
          minObstacleClearanceOverall = Math.min(
            minObstacleClearanceOverall!,
            appRes.minObstacleClearanceM,
          );
        }
      }
      const seg = buildMotionSegment({
        phase: 'approach_pick',
        startTimeSec: cursorTime,
        waypoints: [startMotors, ...appRes.motorWaypoints],
        activeJointIds,
        ratios,
        pathType: appRes.pathType,
        profileType,
        motionLimits,
        motorMaxRpmLimits,
      });
      if (seg.durationSec > 0) {
        segments.push(seg);
        cursorTime = seg.endTimeSec;
        recordMotionPeaks(seg);
      }
      currJoints = buildJointsWithMotors(currJoints, appRes.finalMotorAnglesRad);
      currBranchKey = appRes.chosenBranchKey ?? currBranchKey;
      approachedDirectlyToPick = true;
    }
  }

  if (!approachedDirectlyToPick) {
    // If pickApproachWorld lies inside the obstacle safety zone, try routing directly to pickWorld first
    const pickAppBlockedByObstacle =
      hasObstacles &&
      tcpCylinderClearanceFromObstacles(pickApproachWorld, activeObstacles, linkRadiusM).clearanceM < -OBSTACLE_CLEARANCE_TOL_M;
    if (pickAppBlockedByObstacle && startTcpPose) {
      const directRes = runLeg('approach_pick', pickWorld);
      if (!directRes.ok) return fail('approach_pick', directRes.warning);
      currJoints = directRes.nextJoints;
      currBranchKey = directRes.branchKey;
    } else {
      const r1 = runLeg('approach_pick', pickApproachWorld);
      if (!r1.ok) return fail('approach_pick', r1.warning);
      currJoints = r1.nextJoints;
      currBranchKey = r1.branchKey;

      const r2 = runLeg('descend_pick', pickWorld);
      if (!r2.ok) return fail('descend_pick', r2.warning);
      currJoints = r2.nextJoints;
      currBranchKey = r2.branchKey;
    }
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
  }

  if (startAtPhase !== 'retreat_place') {
  // 3. Carry Pick -> Place (or current live TCP -> Place when replanning mid-transit!)
  const transitStartTcp: Vec3 =
    startAtPhase === 'transit' && startTcpPose ? startTcpPose.position : pickWorld;
  const carryDist = dist3(transitStartTcp, placeWorld);
  let carriedDirectly = false;
  if (carryDist >= MIN_MOVE_DIST_M) {
    const carryStartMotors = extractMotors(currJoints, activeJointIds);
    const zArchCarry = Math.max(transitStartTcp[2], placeWorld[2]) + (4 / 3) * clampedLift;
    const carryRes = planObstacleAwareLeg({
      placements,
      joints: currJoints,
      transmissions,
      endEffector,
      activeJointIds,
      ratios,
      startTcp: transitStartTcp,
      targetWorld: placeWorld,
      nominalBezierZArch: zArchCarry,
      liftHeightM: clampedLift,
      solverMode: effectiveSolverMode,
      pitchMode: effectivePitchMode,
      targetPitchRad: effectiveTargetPitchRad,
      branchPreference,
      preferredBranchKey: currBranchKey,
      j4LockEnabled,
      j4LockedAngleDeg,
      enforceSafePosture,
      obstacles: activeObstacles,
      fastFk,
      floorSurfaceZM,
      linkRadiusM,
      model,
    });
    if (carryRes.ok) {
      if (Number.isFinite(carryRes.minSigmaMPerRad)) {
        minSigmaOverall = Math.min(minSigmaOverall, carryRes.minSigmaMPerRad);
      }
      if (hasObstacles) {
        usedDetourStrategy = mergeDetourStrategy(usedDetourStrategy, carryRes.strategy);
        if (
          carryRes.minObstacleClearanceM !== null &&
          Number.isFinite(carryRes.minObstacleClearanceM)
        ) {
          minObstacleClearanceOverall = Math.min(
            minObstacleClearanceOverall!,
            carryRes.minObstacleClearanceM,
          );
        }
      }
      const seg = buildMotionSegment({
        phase: 'transit',
        startTimeSec: cursorTime,
        waypoints: [carryStartMotors, ...carryRes.motorWaypoints],
        activeJointIds,
        ratios,
        pathType: carryRes.pathType,
        profileType,
        motionLimits,
        motorMaxRpmLimits,
      });
      if (seg.durationSec > 0) {
        segments.push(seg);
        cursorTime = seg.endTimeSec;
        recordMotionPeaks(seg);
      }
      currJoints = buildJointsWithMotors(currJoints, carryRes.finalMotorAnglesRad);
      currBranchKey = carryRes.chosenBranchKey ?? currBranchKey;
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
  }

  // 8. Optional Retreat to Place Approach
  if (returnToApproach || startAtPhase === 'retreat_place') {
    let retreatTarget: Vec3 = placeApproachWorld;
    if (
      hasObstacles &&
      tcpCylinderClearanceFromObstacles(retreatTarget, activeObstacles, linkRadiusM).clearanceM < -OBSTACLE_CLEARANCE_TOL_M
    ) {
      const zClear =
        Math.max(
          ...activeObstacles.map(
            (o) => o.centerWorld[2] + o.sizeM[2] * 0.5 + o.safetyRadiusM + linkRadiusM,
          ),
        ) + 0.025;
      const alt: Vec3 = [placeWorld[0], placeWorld[1], Math.max(placeApproachWorld[2], zClear)];
      if (tcpCylinderClearanceFromObstacles(alt, activeObstacles, linkRadiusM).clearanceM >= 0) {
        retreatTarget = alt;
      }
    }
    const r8 = runLeg('retreat_place', retreatTarget);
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
    obstacleActive: hasObstacles,
    obstacleDetourStrategy: hasObstacles ? usedDetourStrategy : 'none',
    minObstacleClearanceM:
      minObstacleClearanceOverall !== null && Number.isFinite(minObstacleClearanceOverall)
        ? minObstacleClearanceOverall
        : null,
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

  // Final guaranteed floor-surface verification across every sampled pose on the trajectory
  if (samples.length > 0) {
    for (const s of samples) {
      const ev = evaluatePickPlacePlan(plan, s.timeSec);
      const flr = fastFk
        ? assessFastArmFloorClearance(
            fastFk,
            fastMotorsToOutput(fastFk, ev.motorAnglesRad, model),
            floorSurfaceZM,
            linkRadiusM,
          )
        : assessArmFloorClearance(
            placements,
            buildJointsWithMotors(effectiveJoints, ev.motorAnglesRad),
            transmissions,
            endEffector,
            floorSurfaceZM,
            linkRadiusM,
            model,
          );
      if (!flr.clear) {
        return fail(
          s.phase,
          `Path blocked — arm (${flr.worstPart}) would cross below the flat solid surface (Z = ${(flr.worstZM * 1000).toFixed(1)} mm < ${(flr.minAllowedZM * 1000).toFixed(1)} mm).`,
        );
      }
    }
  }

  if (hasObstacles && samples.length > 0) {
    let sampledMin = Infinity;
    for (const s of samples) {
      const ev = evaluatePickPlacePlan(plan, s.timeSec);
      const clr = fastFk
        ? evaluateFastArmClearance(fastFk, fastMotorsToOutput(fastFk, ev.motorAnglesRad, model), activeObstacles, linkRadiusM)
        : assessArmClearanceAgainstObstacles(
            placements,
            buildJointsWithMotors(effectiveJoints, ev.motorAnglesRad),
            transmissions,
            endEffector,
            activeObstacles,
            linkRadiusM,
            model,
          );
      if (clr.armClearanceM < sampledMin) sampledMin = clr.armClearanceM;
    }
    if (Number.isFinite(sampledMin)) {
      plan.minObstacleClearanceM =
        plan.minObstacleClearanceM !== null
          ? Math.min(plan.minObstacleClearanceM, sampledMin)
          : sampledMin;
    }
  }

  return plan;
}

export function isRemainingPlanClearOfObstacle(
  plan: PickPlacePlan,
  currentTimeSec: number,
  placements: Record<string, ComponentPlacement>,
  joints: Record<JointId, JointDef>,
  transmissions: Record<string, TransmissionDef>,
  endEffector: EndEffectorConfig,
  obstaclesInput: ObstacleCubeConfig | ObstacleCubeConfig[] | null | undefined,
  model: ITransmissionModel = defaultTransmissionModel,
): { clear: boolean; minClearanceM: number } {
  const obstacles = normalizeObstacleList(obstaclesInput);
  if (!plan.valid || obstacles.length === 0) {
    return { clear: true, minClearanceM: Infinity };
  }
  const fastFk = createFastPoEFk(placements, joints, transmissions, endEffector, model);
  const linkRadiusM = getLinkCylinderRadiusM(obstacles[0]);
  const tStart = Math.max(0, Math.min(plan.totalDurationSec, currentTimeSec));
  const rem = Math.max(0, plan.totalDurationSec - tStart);
  const steps = Math.max(12, Math.min(32, Math.ceil(rem / 0.12)));
  let minClearanceM = Infinity;
  for (let i = 0; i <= steps; i++) {
    const t = tStart + (rem * i) / steps;
    const ev = evaluatePickPlacePlan(plan, t);
    const clr = fastFk
      ? evaluateFastArmClearance(fastFk, fastMotorsToOutput(fastFk, ev.motorAnglesRad, model), obstacles, linkRadiusM)
      : assessArmClearanceAgainstObstacles(
          placements,
          buildJointsWithMotors(joints, ev.motorAnglesRad),
          transmissions,
          endEffector,
          obstacles,
          linkRadiusM,
          model,
        );
    if (clr.armClearanceM < minClearanceM) minClearanceM = clr.armClearanceM;
    if (!clr.clear) {
      return { clear: false, minClearanceM };
    }
  }
  return {
    clear: true,
    minClearanceM: Number.isFinite(minClearanceM) ? minClearanceM : 0,
  };
}

export function areMotorWaypointsClearOfObstacle(params: {
  placements: Record<string, ComponentPlacement>;
  joints: Record<JointId, JointDef>;
  transmissions: Record<string, TransmissionDef>;
  endEffector: EndEffectorConfig;
  activeJointIds: JointId[];
  startMotors: Partial<Record<JointId, number>>;
  motorWaypoints: Array<Partial<Record<JointId, number>>>;
  obstacle?: ObstacleCubeConfig;
  obstacles?: ObstacleCubeConfig[];
  model?: ITransmissionModel;
}): { clear: boolean; minClearanceM: number; worstPart: string; worstObstacleName: string | null } {
  const obstacles = normalizeObstacleList(params.obstacles ?? params.obstacle);
  const model = params.model ?? defaultTransmissionModel;
  const fastFk =
    obstacles.length > 0
      ? createFastPoEFk(params.placements, params.joints, params.transmissions, params.endEffector, model)
      : null;
  return checkMotorWaypointsObstacleClearance({
    ...params,
    obstacles,
    fastFk,
    model,
  });
}

export function planSingleObstacleAwareMove(params: {
  placements: Record<string, ComponentPlacement>;
  joints: Record<JointId, JointDef>;
  transmissions: Record<string, TransmissionDef>;
  endEffector: EndEffectorConfig;
  targetWorld: Vec3;
  obstacle?: ObstacleCubeConfig;
  obstacles?: ObstacleCubeConfig[];
  liftHeightM?: number;
  solverMode: IkSolverMode;
  pitchMode: IkPitchMode;
  targetPitchRad: number;
  branchPreference: IkBranchPreference;
  preferredBranchKey?: string | null;
  j4LockEnabled?: boolean;
  j4LockedAngleDeg?: number;
  enforceSafePosture?: boolean;
  floorSurfaceZM?: number;
  linkCylinderRadiusM?: number;
  model?: ITransmissionModel;
}):
  | {
      ok: true;
      motorWaypoints: Array<Partial<Record<JointId, number>>>;
      finalMotorAnglesRad: Partial<Record<JointId, number>>;
      chosenBranchKey: string | null;
      strategy: ObstacleDetourStrategy;
      minObstacleClearanceM: number | null;
      activeJointIds: JointId[];
    }
  | { ok: false; warning: string } {
  const {
    placements,
    joints,
    transmissions,
    endEffector,
    targetWorld,
    liftHeightM = DEFAULT_LIFT_HEIGHT_M,
    solverMode,
    pitchMode,
    targetPitchRad,
    branchPreference,
    preferredBranchKey = null,
    j4LockEnabled = false,
    j4LockedAngleDeg = 0,
    enforceSafePosture = true,
    floorSurfaceZM = DEFAULT_FLOOR_SURFACE_Z_M,
    model = defaultTransmissionModel,
  } = params;

  const obstacles = normalizeObstacleList(params.obstacles ?? params.obstacle);
  const linkRadiusM =
    params.linkCylinderRadiusM ??
    (obstacles.length > 0 ? getLinkCylinderRadiusM(obstacles[0]) : 0.022);
  const activeJointIds = getDrivingJointIds(
    endEffector.componentId,
    placements,
    joints,
    transmissions,
  );
  if (activeJointIds.length === 0) {
    return { ok: false, warning: 'No configured joints drive the selected end-effector.' };
  }
  if (obstacles.length > 0) {
    const tgtClr = tcpCylinderClearanceFromObstacles(targetWorld, obstacles);
    if (tgtClr.clearanceM < -OBSTACLE_CLEARANCE_TOL_M) {
      return {
        ok: false,
        warning: `Target is inside ${tgtClr.worstObstacle?.name ?? 'obstacle'} safety zone (clearance ${(tgtClr.clearanceM * 1000).toFixed(1)} mm).`,
      };
    }
  }
  const fk = computeForwardKinematics(placements, joints, transmissions, model);
  const startTcp = computeEndEffectorWorldPose(placements, fk.effectiveLocalTransforms, endEffector);
  if (!startTcp) {
    return { ok: false, warning: 'Invalid end-effector component.' };
  }

  const fastFk = createFastPoEFk(
    placements,
    joints,
    transmissions,
    endEffector,
    model,
  );
  const ratios = getJointRatios(joints, transmissions, activeJointIds);
  const res = planObstacleAwareLeg({
    placements,
    joints,
    transmissions,
    endEffector,
    activeJointIds,
    ratios,
    startTcp: startTcp.position,
    targetWorld,
    liftHeightM,
    solverMode,
    pitchMode,
    targetPitchRad,
    branchPreference,
    preferredBranchKey,
    j4LockEnabled,
    j4LockedAngleDeg,
    enforceSafePosture,
    obstacles,
    fastFk,
    floorSurfaceZM,
    linkRadiusM,
    model,
  });

  if (!res.ok) return { ok: false, warning: res.warning };
  return {
    ok: true,
    motorWaypoints: res.motorWaypoints,
    finalMotorAnglesRad: res.finalMotorAnglesRad,
    chosenBranchKey: res.chosenBranchKey,
    strategy: res.strategy,
    minObstacleClearanceM: res.minObstacleClearanceM,
    activeJointIds,
  };
}
