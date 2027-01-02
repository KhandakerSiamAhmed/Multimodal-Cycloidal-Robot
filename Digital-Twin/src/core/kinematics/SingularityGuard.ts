import * as THREE from 'three';
import { solveAnalytical2DofIk } from './AnalyticalIk2Dof';
import {
  extract3DofGeometry,
  solveAnalytical3DofIk,
} from './AnalyticalIk3Dof';
import {
  computeCurrentToolPitchRad,
  extract4DofGeometry,
  solveAnalytical4DofIk,
} from './AnalyticalIk4Dof';
import {
  computeJacobianSingularValues,
  computePositionJacobian,
  getDrivingJointIds,
  solveInverseKinematics,
} from './InverseKinematicsSolver';
import {
  computeEndEffectorWorldPose,
  computeForwardKinematics,
  isJointConfigured,
} from './KinematicsEngine';
import {
  computeJ4GroundPitchRad,
  detectJ4AzimuthSide,
  extractJ4OrientationFrame,
  solveJ4ForGroundPitch,
  wrapPi,
} from './J4OrientationLock';
import {
  defaultTransmissionModel,
  type ITransmissionModel,
} from '../transmission/TransmissionModel';
import {
  assessArmFloorClearanceFromFk,
  DEFAULT_FLOOR_SURFACE_Z_M,
  FLOOR_TOLERANCE_M,
  isEscapingFloorViolation,
  TCP_FLOOR_CLEARANCE_M,
} from './SafeWorkspace';
import type {
  AnalyticalIkBranch,
  ComponentPlacement,
  EndEffectorConfig,
  IkBranchPreference,
  IkPitchMode,
  IkSolveResult,
  IkSolverMode,
  IkStatus,
  JointDef,
  JointId,
  SingularityKind,
  TransmissionDef,
  Vec3,
} from '../types';

export { computeJacobianSingularValues };

export const BASE_AXIS_MIN_RADIAL_M = 0.022; // 22 mm minimum radial reach from J1 axis
export const ELBOW_SINGULARITY_MIN_RAD = (6 * Math.PI) / 180; // 6° from full extension / fold
export const MIN_SIGMA_3D_M_PER_RAD = 0.016; // 16 mm/rad minimum singular value (n >= 3)
export const MIN_SIGMA_2D_M_PER_RAD = 0.012; // 12 mm/rad 2nd singular value (n === 2)
export const CARTESIAN_SUBSTEP_M = 0.008; // 8 mm Cartesian waypoint spacing
export const PITCH_SUBSTEP_RAD = (12 * Math.PI) / 180; // 12° pitch waypoint spacing
export const JOINT_SPACE_SUBSTEP_RAD = (8 * Math.PI) / 180; // 8° joint-space waypoint spacing
export const MAX_SUBSTEPS = 60;

const DEFAULT_TOLERANCE_M = 0.0005;
const MAX_STEP_CAP_RAD = (32 * Math.PI) / 180;
const BASE_STEP_BUDGET_RAD = (12 * Math.PI) / 180;
const STEP_PER_METER_RAD = 18.0;
const STEP_PER_PITCH_RAD = 1.5;

export interface SingularityAssessment {
  isSingular: boolean;
  kind: SingularityKind;
  minSigmaMPerRad: number;
  singularValues: [number, number, number];
  baseRadialDistM: number | null;
  elbowAngleRad: number | null;
  reason: string | null;
}

export interface AssessSingularityParams {
  placements: Record<string, ComponentPlacement>;
  joints: Record<JointId, JointDef>;
  transmissions: Record<string, TransmissionDef>;
  endEffector: EndEffectorConfig;
  activeJointIds: JointId[];
  lateralOffsetM?: number;
  model?: ITransmissionModel;
}

export interface StepSmoothnessResult {
  smooth: boolean;
  maxDeltaRad: number;
  worstJointId: JointId | null;
  reason: string | null;
}

export interface SmoothIkPlanParams {
  placements: Record<string, ComponentPlacement>;
  joints: Record<JointId, JointDef>;
  transmissions: Record<string, TransmissionDef>;
  endEffector: EndEffectorConfig;
  targetPositionWorld: Vec3;
  solverMode: IkSolverMode;
  pitchMode: IkPitchMode;
  targetPitchRad: number;
  branchPreference: IkBranchPreference;
  preferredBranchKey: string | null;
  isLiveDrag: boolean;
  j4LockEnabled?: boolean;
  j4LockedAngleDeg?: number;
  enforceSafePosture?: boolean;
  positionToleranceM?: number;
  floorSurfaceZM?: number | null;
  linkRadiusM?: number;
  model?: ITransmissionModel;
}

export interface SmoothIkPlan {
  blocked: boolean;
  warning: string | null;
  result: IkSolveResult;
  motorWaypoints: Array<Partial<Record<JointId, number>>>;
  finalMotorAnglesRad: Partial<Record<JointId, number>> | null;
  chosenBranchKey: string | null;
}

function dist3(a: Vec3, b: Vec3): number {
  return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

function vec3ToThree(v: Vec3): THREE.Vector3 {
  return new THREE.Vector3(v[0], v[1], v[2]);
}

function jointDelta(a: number, b: number, joint: JointDef): number {
  return joint.limits == null ? wrapPi(a - b) : a - b;
}

function isWithinJointLimits(angle: number, joint: JointDef): boolean {
  if (joint.limits == null) return true;
  return angle >= joint.limits.min - 1e-6 && angle <= joint.limits.max + 1e-6;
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

function extractOutputAnglesFromFk(
  fk: ReturnType<typeof computeForwardKinematics>,
  activeJointIds: JointId[],
): Partial<Record<JointId, number>> {
  const out: Partial<Record<JointId, number>> = {};
  for (const jid of activeJointIds) {
    out[jid] = fk.jointStates[jid].outputAngleRad;
  }
  return out;
}

function weightedJointDistance(
  a: Partial<Record<JointId, number>>,
  b: Partial<Record<JointId, number>>,
  joints: Record<JointId, JointDef>,
  activeJointIds: JointId[],
): number {
  const weights: Record<JointId, number> = { J1: 2.0, J2: 1.5, J3: 1.0, J4: 0.7 };
  let sumSq = 0;
  for (const jid of activeJointIds) {
    const d = jointDelta(a[jid] ?? 0, b[jid] ?? 0, joints[jid]);
    const w = weights[jid] ?? 1.0;
    sumSq += (w * d) ** 2;
  }
  return Math.sqrt(sumSq);
}

/**
 * Evaluates kinematic singularity proximity for a given joint configuration
 * using live CAD Jacobian singular values, base-axis radial clearance, and
 * planar elbow clearance (from both full extension 0° and full fold 180°).
 */
export function assessPoseSingularity(params: AssessSingularityParams): SingularityAssessment {
  const {
    placements,
    joints,
    transmissions,
    endEffector,
    activeJointIds,
    lateralOffsetM = 0,
    model = defaultTransmissionModel,
  } = params;

  const fk = computeForwardKinematics(placements, joints, transmissions, model);
  const pose = computeEndEffectorWorldPose(placements, fk.effectiveLocalTransforms, endEffector);
  const tcp: Vec3 = pose?.position ?? [0, 0, 0];

  const J = computePositionJacobian(tcp, activeJointIds, fk.jointWorldAxes);
  const singularValues = computeJacobianSingularValues(J);
  const n = activeJointIds.length;
  const minSigmaMPerRad =
    n >= 3 ? singularValues[0] : n === 2 ? singularValues[1] : singularValues[2];

  let baseRadialDistM: number | null = null;
  if (activeJointIds.includes('J1')) {
    const ax1 = fk.jointWorldAxes.find((a) => a.jointId === 'J1');
    if (ax1) {
      const p1 = vec3ToThree(ax1.originWorld);
      const a1 = vec3ToThree(ax1.axisWorld).normalize();
      const v = vec3ToThree(tcp).sub(p1);
      const perpLen = new THREE.Vector3().crossVectors(a1, v).length();
      baseRadialDistM =
        lateralOffsetM !== 0 && perpLen > Math.abs(lateralOffsetM)
          ? Math.sqrt(Math.max(0, perpLen * perpLen - lateralOffsetM * lateralOffsetM))
          : lateralOffsetM !== 0
            ? 0
            : perpLen;
    }
  }

  let elbowAngleRad: number | null = null;
  if (activeJointIds.includes('J2') && activeJointIds.includes('J3')) {
    const ax2 = fk.jointWorldAxes.find((a) => a.jointId === 'J2');
    const ax3 = fk.jointWorldAxes.find((a) => a.jointId === 'J3');
    const ax4 = fk.jointWorldAxes.find((a) => a.jointId === 'J4');
    if (ax2 && ax3) {
      const p2 = vec3ToThree(ax2.originWorld);
      const p3 = vec3ToThree(ax3.originWorld);
      const a2 = vec3ToThree(ax2.axisWorld).normalize();
      const useJ4 =
        activeJointIds.includes('J4') &&
        ax4 &&
        vec3ToThree(ax4.originWorld).distanceTo(p3) > 1e-4;
      const pDistal = useJ4 ? vec3ToThree(ax4!.originWorld) : vec3ToThree(tcp);

      const v1 = p3.clone().sub(p2);
      const v2 = pDistal.clone().sub(p3);
      v1.addScaledVector(a2, -v1.dot(a2));
      v2.addScaledVector(a2, -v2.dot(a2));
      const len1 = v1.length();
      const len2 = v2.length();
      if (len1 > 1e-5 && len2 > 1e-5) {
        const cosB = Math.max(-1, Math.min(1, v1.dot(v2) / (len1 * len2)));
        elbowAngleRad = Math.acos(cosB);
      }
    }
  }

  if (baseRadialDistM !== null && baseRadialDistM < BASE_AXIS_MIN_RADIAL_M) {
    return {
      isSingular: true,
      kind: 'base_axis',
      minSigmaMPerRad,
      singularValues,
      baseRadialDistM,
      elbowAngleRad,
      reason: `Target too close to J1 base axis (${(baseRadialDistM * 1000).toFixed(1)} mm < ${(BASE_AXIS_MIN_RADIAL_M * 1000).toFixed(0)} mm)`,
    };
  }

  if (elbowAngleRad !== null && elbowAngleRad < ELBOW_SINGULARITY_MIN_RAD) {
    return {
      isSingular: true,
      kind: 'elbow_extension',
      minSigmaMPerRad,
      singularValues,
      baseRadialDistM,
      elbowAngleRad,
      reason: `Elbow near full extension (${((elbowAngleRad * 180) / Math.PI).toFixed(1)}°)`,
    };
  }

  if (elbowAngleRad !== null && Math.PI - elbowAngleRad < ELBOW_SINGULARITY_MIN_RAD) {
    return {
      isSingular: true,
      kind: 'elbow_fold',
      minSigmaMPerRad,
      singularValues,
      baseRadialDistM,
      elbowAngleRad,
      reason: `Elbow near full fold (${(((Math.PI - elbowAngleRad) * 180) / Math.PI).toFixed(1)}° from folded)`,
    };
  }

  const sigmaThreshold = n >= 3 ? MIN_SIGMA_3D_M_PER_RAD : MIN_SIGMA_2D_M_PER_RAD;
  if (n >= 2 && minSigmaMPerRad < sigmaThreshold) {
    return {
      isSingular: true,
      kind: 'jacobian',
      minSigmaMPerRad,
      singularValues,
      baseRadialDistM,
      elbowAngleRad,
      reason: `Near kinematic singularity (σ_min = ${(minSigmaMPerRad * 1000).toFixed(1)} mm/rad)`,
    };
  }

  return {
    isSingular: false,
    kind: 'none',
    minSigmaMPerRad,
    singularValues,
    baseRadialDistM,
    elbowAngleRad,
    reason: null,
  };
}

/**
 * Allows escaping an existing singular pose (such as rev_C CAD Home where elbow
 * β = 0.00°) ONLY when the motion strictly moves away from the singularity without
 * entering a different critical singularity.
 */
export function isEscapingSingularity(
  prev: SingularityAssessment,
  next: SingularityAssessment,
): boolean {
  if (!prev.isSingular) return false;
  if (!next.isSingular) return true;

  if (prev.kind === 'elbow_extension' || prev.kind === 'elbow_fold') {
    if (next.kind === 'base_axis') return false;
    if (prev.elbowAngleRad === null || next.elbowAngleRad === null) return false;
    const prevClear = Math.min(prev.elbowAngleRad, Math.PI - prev.elbowAngleRad);
    const nextClear = Math.min(next.elbowAngleRad, Math.PI - next.elbowAngleRad);
    return nextClear > prevClear + 0.002;
  }

  if (prev.kind === 'base_axis') {
    if (next.kind === 'elbow_extension' || next.kind === 'elbow_fold') return false;
    if (prev.baseRadialDistM === null || next.baseRadialDistM === null) return false;
    return next.baseRadialDistM > prev.baseRadialDistM + 0.0005;
  }

  if (prev.kind === 'jacobian') {
    if (
      next.kind === 'base_axis' ||
      next.kind === 'elbow_extension' ||
      next.kind === 'elbow_fold'
    ) {
      return false;
    }
    return next.minSigmaMPerRad > prev.minSigmaMPerRad + 0.0003;
  }

  return false;
}

/**
 * Checks whether a single IK transition is smooth and free of branch flips or sudden jumps.
 */
export function checkJointStepSmoothness(params: {
  prevOut: Partial<Record<JointId, number>>;
  nextOut: Partial<Record<JointId, number>>;
  joints: Record<JointId, JointDef>;
  activeJointIds: JointId[];
  stepDistM: number;
  stepPitchRad: number;
  prevBranchKey: string | null;
  nextBranchKey: string | null;
  allowBranchSwitch: boolean;
}): StepSmoothnessResult {
  const {
    prevOut,
    nextOut,
    joints,
    activeJointIds,
    stepDistM,
    stepPitchRad,
    prevBranchKey,
    nextBranchKey,
    allowBranchSwitch,
  } = params;

  if (
    !allowBranchSwitch &&
    prevBranchKey &&
    nextBranchKey &&
    prevBranchKey !== nextBranchKey
  ) {
    return {
      smooth: false,
      maxDeltaRad: Math.PI,
      worstJointId: null,
      reason: `Sudden branch flip blocked (${prevBranchKey} → ${nextBranchKey})`,
    };
  }

  let maxDeltaRad = 0;
  let worstJointId: JointId | null = null;
  for (const jid of activeJointIds) {
    const d = Math.abs(jointDelta(nextOut[jid] ?? 0, prevOut[jid] ?? 0, joints[jid]));
    if (d > maxDeltaRad) {
      maxDeltaRad = d;
      worstJointId = jid;
    }
  }

  const maxAllowedRad = Math.min(
    MAX_STEP_CAP_RAD,
    BASE_STEP_BUDGET_RAD +
      STEP_PER_METER_RAD * stepDistM +
      STEP_PER_PITCH_RAD * stepPitchRad,
  );
  if (maxDeltaRad > maxAllowedRad) {
    const deg = (maxDeltaRad * 180) / Math.PI;
    return {
      smooth: false,
      maxDeltaRad,
      worstJointId,
      reason: `Sudden joint jump blocked (${worstJointId ?? 'joint'} would jump ${deg.toFixed(1)}°)`,
    };
  }

  return {
    smooth: true,
    maxDeltaRad,
    worstJointId,
    reason: null,
  };
}

function makeBlockedPlan(params: {
  startTcp: Vec3;
  targetPositionWorld: Vec3;
  activeJointIds: JointId[];
  solverUsed: IkSolveResult['solverUsed'];
  status: IkStatus;
  warning: string;
  singularityKind: SingularityKind;
  minSigmaMPerRad: number;
  clampedJointIds?: JointId[];
  branches?: AnalyticalIkBranch[];
  selectedBranchIndex?: number;
  geometrySummary?: IkSolveResult['geometrySummary'];
  geometrySummary3Dof?: IkSolveResult['geometrySummary3Dof'];
  geometrySummary4Dof?: IkSolveResult['geometrySummary4Dof'];
  achievedToolPitchRad?: number;
}): SmoothIkPlan {
  return {
    blocked: true,
    warning: params.warning,
    motorWaypoints: [],
    finalMotorAnglesRad: null,
    chosenBranchKey: null,
    result: {
      status: params.status,
      reachable: false,
      activeJointIds: params.activeJointIds,
      solvedOutputAnglesRad: {},
      solvedMotorAnglesRad: {},
      achievedPositionWorld: [...params.startTcp],
      targetPositionWorld: [...params.targetPositionWorld],
      positionErrorM: dist3(params.startTcp, params.targetPositionWorld),
      iterations: 0,
      clampedJointIds: params.clampedJointIds ?? [],
      message: params.warning,
      solverUsed: params.solverUsed,
      branches: params.branches,
      selectedBranchIndex: params.selectedBranchIndex,
      geometrySummary: params.geometrySummary,
      geometrySummary3Dof: params.geometrySummary3Dof,
      geometrySummary4Dof: params.geometrySummary4Dof,
      achievedToolPitchRad: params.achievedToolPitchRad,
      blocked: true,
      warning: params.warning,
      singularityKind: params.singularityKind,
      minSigmaMPerRad: params.minSigmaMPerRad,
    },
  };
}

/**
 * Plans a guaranteed smooth, singularity-free IK movement:
 * 1. Validates a subdivided Cartesian path from live TCP to the target.
 * 2. On discrete moves where the straight line crosses a singularity or dead-zone,
 *    falls back to a validated singularity-free joint-space arc if one exists.
 * 3. Otherwise blocks motion (`blocked: true`), keeps the arm stationary, and returns
 *    an actionable warning describing why the move was refused.
 */
export function planSmoothIkMotion(params: SmoothIkPlanParams): SmoothIkPlan {
  const {
    placements,
    joints,
    transmissions,
    endEffector,
    targetPositionWorld,
    solverMode,
    pitchMode,
    targetPitchRad,
    branchPreference,
    preferredBranchKey,
    isLiveDrag,
    j4LockEnabled = false,
    j4LockedAngleDeg = 0,
    enforceSafePosture = false,
    positionToleranceM = DEFAULT_TOLERANCE_M,
    floorSurfaceZM = DEFAULT_FLOOR_SURFACE_Z_M,
    linkRadiusM = 0.022,
    model = defaultTransmissionModel,
  } = params;

  const checkFloor = floorSurfaceZM !== null;
  const effFloorZ = floorSurfaceZM ?? DEFAULT_FLOOR_SURFACE_Z_M;
  const minSafeTcpZ = effFloorZ + Math.max(TCP_FLOOR_CLEARANCE_M, linkRadiusM);

  if (!placements[endEffector.componentId]) {
    const msg = `End-effector component "${endEffector.componentId}" does not exist in the assembly.`;
    return makeBlockedPlan({
      startTcp: [0, 0, 0],
      targetPositionWorld,
      activeJointIds: [],
      solverUsed: solverMode === 'numerical_dls' ? 'numerical_dls' : 'analytical_4dof',
      status: 'invalid_end_effector',
      warning: msg,
      singularityKind: 'none',
      minSigmaMPerRad: 0,
    });
  }

  const drivingIds = getDrivingJointIds(
    endEffector.componentId,
    placements,
    joints,
    transmissions,
  );
  const startFk = computeForwardKinematics(placements, joints, transmissions, model);
  const startPose = computeEndEffectorWorldPose(
    placements,
    startFk.effectiveLocalTransforms,
    endEffector,
  );
  const startTcp: Vec3 = startPose?.position ?? [0, 0, 0];

  if (drivingIds.length === 0) {
    return makeBlockedPlan({
      startTcp,
      targetPositionWorld,
      activeJointIds: [],
      solverUsed: solverMode === 'numerical_dls' ? 'numerical_dls' : 'analytical_4dof',
      status: 'no_driving_joints',
      warning: 'No configured joints drive the selected end-effector component.',
      singularityKind: 'none',
      minSigmaMPerRad: 0,
    });
  }

  const geom4 = extract4DofGeometry(placements, joints, transmissions, endEffector, undefined, model);
  const geom3 = !geom4
    ? extract3DofGeometry(placements, joints, transmissions, endEffector, undefined, model)
    : null;
  const has4DofQuad =
    drivingIds.includes('J1') &&
    drivingIds.includes('J2') &&
    drivingIds.includes('J3') &&
    drivingIds.includes('J4') &&
    geom4 !== null;
  const has3DofTriple =
    !has4DofQuad &&
    drivingIds.includes('J1') &&
    drivingIds.includes('J2') &&
    drivingIds.includes('J3') &&
    geom3 !== null;
  const isJ1J2Only =
    drivingIds.length === 2 && drivingIds[0] === 'J1' && drivingIds[1] === 'J2';

  const useAnalytical4 = solverMode === 'analytical' && has4DofQuad;
  const useAnalytical3 = solverMode === 'analytical' && has3DofTriple;
  const useAnalytical2 = solverMode === 'analytical' && isJ1J2Only;

  const activeJointIds: JointId[] = useAnalytical4
    ? ['J1', 'J2', 'J3', 'J4']
    : useAnalytical3
      ? ['J1', 'J2', 'J3']
      : useAnalytical2
        ? ['J1', 'J2']
        : drivingIds;

  const lateralOffsetM = useAnalytical4
    ? geom4!.lateralOffsetM
    : useAnalytical3
      ? geom3!.lateralOffsetM
      : 0;

  const solverUsed: IkSolveResult['solverUsed'] = useAnalytical4
    ? 'analytical_4dof'
    : useAnalytical3
      ? 'analytical_3dof'
      : useAnalytical2
        ? 'analytical_2dof'
        : 'numerical_dls';

  const solveSingleStep = (
    stepJoints: Record<JointId, JointDef>,
    stepTarget: Vec3,
    stepPitchRad: number,
    stepBranchPref: IkBranchPreference,
    stepPrefKey: string | null,
    allowMultiStart: boolean,
  ): IkSolveResult => {
    if (useAnalytical4) {
      return solveAnalytical4DofIk({
        placements,
        joints: stepJoints,
        transmissions,
        endEffector,
        targetPositionWorld: stepTarget,
        options: {
          branchPreference: stepBranchPref,
          preferredBranchKey: stepPrefKey,
          pitchMode,
          targetPitchRad: stepPitchRad,
          positionToleranceM,
          enforceSafePosture,
          model,
        },
      });
    }
    if (useAnalytical3) {
      return solveAnalytical3DofIk({
        placements,
        joints: stepJoints,
        transmissions,
        endEffector,
        targetPositionWorld: stepTarget,
        options: {
          branchPreference: stepBranchPref,
          preferredBranchKey: stepPrefKey,
          positionToleranceM,
          model,
        },
      });
    }
    if (useAnalytical2) {
      return solveAnalytical2DofIk({
        placements,
        joints: stepJoints,
        transmissions,
        endEffector,
        targetPositionWorld: stepTarget,
        options: {
          branchPreference: stepBranchPref,
          positionToleranceM,
          model,
        },
      });
    }
    return solveInverseKinematics({
      placements,
      joints: stepJoints,
      transmissions,
      endEffector,
      targetPositionWorld: stepTarget,
      options: {
        multiStart: allowMultiStart,
        positionToleranceM,
        model,
      },
    });
  };

  const assess = (evalJoints: Record<JointId, JointDef>) =>
    assessPoseSingularity({
      placements,
      joints: evalJoints,
      transmissions,
      endEffector,
      activeJointIds,
      lateralOffsetM,
      model,
    });

  const startSing = assess(joints);
  const startOut = extractOutputAnglesFromFk(startFk, activeJointIds);
  const startFloor = checkFloor
    ? assessArmFloorClearanceFromFk(placements, startFk, endEffector, effFloorZ, linkRadiusM)
    : null;

  // Fail fast if target lies below the flat solid surface safe height (unless escaping upward)
  if (
    checkFloor &&
    targetPositionWorld[2] < minSafeTcpZ - FLOOR_TOLERANCE_M &&
    !(startFloor && !startFloor.clear && targetPositionWorld[2] > startTcp[2] + 0.0005)
  ) {
    return makeBlockedPlan({
      startTcp,
      targetPositionWorld,
      activeJointIds,
      solverUsed,
      status: 'jump_blocked',
      warning: `Held position — target is below the flat solid surface safe height (min Z = ${(minSafeTcpZ * 1000).toFixed(1)} mm).`,
      singularityKind: 'none',
      minSigmaMPerRad: startSing.minSigmaMPerRad,
    });
  }

  // ---------------- Explicit branch selection click ----------------
  if (branchPreference !== 'auto') {
    const res = solveSingleStep(
      joints,
      targetPositionWorld,
      targetPitchRad,
      branchPreference,
      preferredBranchKey,
      false,
    );
    if (res.status !== 'reached') {
      const warn =
        res.status === 'limit_clamped'
          ? `Held position — branch blocked by joint limits (${res.clampedJointIds.join(', ')}).`
          : `Held position — ${res.message}`;
      return makeBlockedPlan({
        startTcp,
        targetPositionWorld,
        activeJointIds,
        solverUsed,
        status: res.status,
        warning: warn,
        singularityKind: 'none',
        minSigmaMPerRad: startSing.minSigmaMPerRad,
        clampedJointIds: res.clampedJointIds,
        branches: res.branches,
        selectedBranchIndex: res.selectedBranchIndex,
        geometrySummary: res.geometrySummary,
        geometrySummary3Dof: res.geometrySummary3Dof,
        geometrySummary4Dof: res.geometrySummary4Dof,
      });
    }

    const destJoints = buildJointsWithMotors(joints, res.solvedMotorAnglesRad);
    const destSing = assess(destJoints);
    if (checkFloor && startFloor) {
      const destFk = computeForwardKinematics(placements, destJoints, transmissions, model);
      const destFloor = assessArmFloorClearanceFromFk(placements, destFk, endEffector, effFloorZ, linkRadiusM);
      if (!destFloor.clear && !isEscapingFloorViolation(startFloor, destFloor)) {
        return makeBlockedPlan({
          startTcp,
          targetPositionWorld,
          activeJointIds,
          solverUsed,
          status: 'jump_blocked',
          warning: `Held position — arm (${destFloor.worstPart}) would cross below the flat solid surface (Z = ${(destFloor.worstZM * 1000).toFixed(1)} mm < ${(destFloor.minAllowedZM * 1000).toFixed(1)} mm).`,
          singularityKind: 'none',
          minSigmaMPerRad: destSing.minSigmaMPerRad,
          branches: res.branches,
          selectedBranchIndex: res.selectedBranchIndex,
          geometrySummary: res.geometrySummary,
          geometrySummary3Dof: res.geometrySummary3Dof,
          geometrySummary4Dof: res.geometrySummary4Dof,
        });
      }
    }
    if (destSing.isSingular && !isEscapingSingularity(startSing, destSing)) {
      const warn = `Held position — ${destSing.reason}. No smooth motion executed.`;
      return makeBlockedPlan({
        startTcp,
        targetPositionWorld,
        activeJointIds,
        solverUsed,
        status: 'singularity_blocked',
        warning: warn,
        singularityKind: destSing.kind,
        minSigmaMPerRad: destSing.minSigmaMPerRad,
        branches: res.branches,
        selectedBranchIndex: res.selectedBranchIndex,
        geometrySummary: res.geometrySummary,
        geometrySummary3Dof: res.geometrySummary3Dof,
        geometrySummary4Dof: res.geometrySummary4Dof,
      });
    }

    const chosenBranch =
      res.branches && res.selectedBranchIndex !== undefined
        ? res.branches[res.selectedBranchIndex]
        : undefined;
    return {
      blocked: false,
      warning: null,
      motorWaypoints: [extractMotors(destJoints, activeJointIds)],
      finalMotorAnglesRad: extractMotors(destJoints, activeJointIds),
      chosenBranchKey: chosenBranch?.branchKey ?? null,
      result: {
        ...res,
        blocked: false,
        warning: null,
        singularityKind: 'none',
        minSigmaMPerRad: destSing.minSigmaMPerRad,
        pathType: 'direct',
      },
    };
  }

  // ---------------- Phase A: Smooth Subdivided Cartesian Path ----------------
  const startSide: 'front' | 'back' = detectJ4AzimuthSide(
    placements,
    joints,
    transmissions,
    model,
  );
  const startPitchRad =
    useAnalytical4 && pitchMode === 'fixed'
      ? (computeJ4GroundPitchRad(placements, joints, transmissions, model, startSide) ??
          computeCurrentToolPitchRad(
            placements,
            joints,
            transmissions,
            endEffector,
            undefined,
            model,
          ) ??
          targetPitchRad)
      : targetPitchRad;
  const totalDistM = dist3(startTcp, targetPositionWorld);
  const totalPitchDeltaRad =
    useAnalytical4 && pitchMode === 'fixed'
      ? Math.abs(wrapPi(targetPitchRad - startPitchRad))
      : 0;

  let failureStatus: IkStatus = 'unreachable';
  let failureWarning = 'Held position — no smooth singularity-free path found.';
  let failureKind: SingularityKind = 'none';
  let failureMinSigma = startSing.minSigmaMPerRad;
  let failureClamped: JointId[] = [];
  let failureBranches: AnalyticalIkBranch[] | undefined;

  const skipCartesianForPostureEntry = enforceSafePosture && useAnalytical4 && startSide === 'front';

  if (activeJointIds.length >= 3 && !skipCartesianForPostureEntry) {
    const numSteps = Math.max(
      1,
      Math.min(
        MAX_SUBSTEPS,
        Math.max(
          Math.ceil(totalDistM / CARTESIAN_SUBSTEP_M),
          Math.ceil(totalPitchDeltaRad / PITCH_SUBSTEP_RAD),
        ),
      ),
    );
    const stepDistM = totalDistM / numSteps;
    const commandedStepPitchRad = totalPitchDeltaRad / numSteps;

    let curJoints = joints;
    let curOut = startOut;
    let curSing = startSing;
    let curFloor = startFloor;
    let curBranchKey = preferredBranchKey;
    let minSigmaAlongPath = startSing.minSigmaMPerRad;
    const motorWaypoints: Array<Partial<Record<JointId, number>>> = [];
    let lastRes: IkSolveResult | null = null;
    let cartesianOk = true;

    for (let k = 1; k <= numSteps; k++) {
      const f = k / numSteps;
      const wpTarget: Vec3 = [
        startTcp[0] + (targetPositionWorld[0] - startTcp[0]) * f,
        startTcp[1] + (targetPositionWorld[1] - startTcp[1]) * f,
        startTcp[2] + (targetPositionWorld[2] - startTcp[2]) * f,
      ];
      const wpPitch =
        useAnalytical4 && pitchMode === 'fixed'
          ? startPitchRad + wrapPi(targetPitchRad - startPitchRad) * f
          : targetPitchRad;

      const res = solveSingleStep(curJoints, wpTarget, wpPitch, 'auto', curBranchKey, false);
      if (res.status !== 'reached') {
        cartesianOk = false;
        failureStatus = res.status;
        failureClamped = res.clampedJointIds;
        failureBranches = res.branches;
        failureWarning =
          res.status === 'limit_clamped'
            ? `Held position — path blocked by joint limits (${res.clampedJointIds.join(', ')}).`
            : `Held position — target outside smooth reachable workspace (${(res.positionErrorM * 1000).toFixed(1)} mm away).`;
        break;
      }

      const nextBranch =
        res.branches && res.selectedBranchIndex !== undefined
          ? res.branches[res.selectedBranchIndex]
          : undefined;
      const nextBranchKey = nextBranch?.branchKey ?? null;

      const smoothCheck = checkJointStepSmoothness({
        prevOut: curOut,
        nextOut: res.solvedOutputAnglesRad,
        joints,
        activeJointIds,
        stepDistM,
        stepPitchRad: commandedStepPitchRad,
        prevBranchKey: curBranchKey,
        nextBranchKey,
        allowBranchSwitch: false,
      });
      if (!smoothCheck.smooth) {
        cartesianOk = false;
        failureStatus = 'jump_blocked';
        failureBranches = res.branches;
        failureWarning = `Held position — ${smoothCheck.reason}.`;
        break;
      }

      const nextJoints = buildJointsWithMotors(curJoints, res.solvedMotorAnglesRad);
      if (checkFloor && curFloor) {
        const nextFk = computeForwardKinematics(placements, nextJoints, transmissions, model);
        const nextFloor = assessArmFloorClearanceFromFk(placements, nextFk, endEffector, effFloorZ, linkRadiusM);
        if (!nextFloor.clear && !isEscapingFloorViolation(curFloor, nextFloor)) {
          cartesianOk = false;
          failureStatus = 'jump_blocked';
          failureBranches = res.branches;
          failureWarning = `Held position — arm (${nextFloor.worstPart}) would cross below the flat solid surface (Z = ${(nextFloor.worstZM * 1000).toFixed(1)} mm < ${(nextFloor.minAllowedZM * 1000).toFixed(1)} mm).`;
          break;
        }
        curFloor = nextFloor;
      }
      const nextSing = assess(nextJoints);
      if (nextSing.isSingular && !isEscapingSingularity(curSing, nextSing)) {
        cartesianOk = false;
        failureStatus = 'singularity_blocked';
        failureKind = nextSing.kind;
        failureMinSigma = nextSing.minSigmaMPerRad;
        failureBranches = res.branches;
        failureWarning = `Held position — ${nextSing.reason}.`;
        break;
      }

      minSigmaAlongPath = Math.min(minSigmaAlongPath, nextSing.minSigmaMPerRad);
      curJoints = nextJoints;
      curOut = res.solvedOutputAnglesRad;
      curSing = nextSing;
      curBranchKey = nextBranchKey ?? curBranchKey;
      motorWaypoints.push(extractMotors(nextJoints, activeJointIds));
      lastRes = res;
    }

    if (cartesianOk && lastRes) {
      return {
        blocked: false,
        warning: null,
        motorWaypoints,
        finalMotorAnglesRad: motorWaypoints[motorWaypoints.length - 1],
        chosenBranchKey: curBranchKey,
        result: {
          ...lastRes,
          blocked: false,
          warning: null,
          singularityKind: 'none',
          minSigmaMPerRad: minSigmaAlongPath,
          pathType: 'cartesian',
        },
      };
    }
  } else if (activeJointIds.length < 3) {
    // 2-DOF (rev_A) / 1-DOF path check
    const res = solveSingleStep(
      joints,
      targetPositionWorld,
      targetPitchRad,
      'auto',
      preferredBranchKey,
      !isLiveDrag,
    );
    if (res.status !== 'reached') {
      failureStatus = res.status;
      failureClamped = res.clampedJointIds;
      failureBranches = res.branches;
      failureWarning =
        res.status === 'limit_clamped'
          ? `Held position — path blocked by joint limits (${res.clampedJointIds.join(', ')}).`
          : `Held position — ${res.message}`;
    } else {
      const destJoints = buildJointsWithMotors(joints, res.solvedMotorAnglesRad);
      const destSing = assess(destJoints);
      if (checkFloor && startFloor) {
        const destFk = computeForwardKinematics(placements, destJoints, transmissions, model);
        const destFloor = assessArmFloorClearanceFromFk(placements, destFk, endEffector, effFloorZ, linkRadiusM);
        if (!destFloor.clear && !isEscapingFloorViolation(startFloor, destFloor)) {
          failureStatus = 'jump_blocked';
          failureBranches = res.branches;
          failureWarning = `Held position — arm (${destFloor.worstPart}) would cross below the flat solid surface (Z = ${(destFloor.worstZM * 1000).toFixed(1)} mm < ${(destFloor.minAllowedZM * 1000).toFixed(1)} mm).`;
        }
      }
      if (failureStatus !== 'jump_blocked' && destSing.isSingular && !isEscapingSingularity(startSing, destSing)) {
        failureStatus = 'singularity_blocked';
        failureKind = destSing.kind;
        failureMinSigma = destSing.minSigmaMPerRad;
        failureBranches = res.branches;
        failureWarning = `Held position — ${destSing.reason}.`;
      } else if (failureStatus !== 'jump_blocked' && isLiveDrag) {
        const smoothCheck = checkJointStepSmoothness({
          prevOut: startOut,
          nextOut: res.solvedOutputAnglesRad,
          joints,
          activeJointIds,
          stepDistM: totalDistM,
          stepPitchRad: 0,
          prevBranchKey: preferredBranchKey,
          nextBranchKey: null,
          allowBranchSwitch: true,
        });
        if (!smoothCheck.smooth) {
          failureStatus = 'jump_blocked';
          failureWarning = `Held position — ${smoothCheck.reason}.`;
        } else {
          const finalMotors = extractMotors(destJoints, activeJointIds);
          return {
            blocked: false,
            warning: null,
            motorWaypoints: [finalMotors],
            finalMotorAnglesRad: finalMotors,
            chosenBranchKey: null,
            result: {
              ...res,
              blocked: false,
              warning: null,
              singularityKind: 'none',
              minSigmaMPerRad: destSing.minSigmaMPerRad,
              pathType: 'direct',
            },
          };
        }
      } else {
        // Discrete move: validate joint-space interpolation waypoints
        const finalMotors = extractMotors(destJoints, activeJointIds);
        return {
          blocked: false,
          warning: null,
          motorWaypoints: [finalMotors],
          finalMotorAnglesRad: finalMotors,
          chosenBranchKey: null,
          result: {
            ...res,
            blocked: false,
            warning: null,
            singularityKind: 'none',
            minSigmaMPerRad: destSing.minSigmaMPerRad,
            pathType: 'joint_space',
          },
        };
      }
    }
  }

  // ---------------- Phase B: Smooth Joint-Space Arc Fallback (discrete moves only) ----------------
  if (!isLiveDrag) {
    const destRes = solveSingleStep(
      joints,
      targetPositionWorld,
      targetPitchRad,
      'auto',
      preferredBranchKey,
      true,
    );

    const candidateList: Array<{
      outAngles: Partial<Record<JointId, number>>;
      motorAngles: Partial<Record<JointId, number>>;
      branchKey: string | null;
      selectedIdx?: number;
      achieved: Vec3;
      errM: number;
    }> = [];

    if (destRes.branches && destRes.branches.length > 0) {
      for (const b of destRes.branches) {
        if (b.withinLimits && b.positionErrorM <= positionToleranceM) {
          candidateList.push({
            outAngles: b.outputAnglesRad,
            motorAngles: b.motorAnglesRad,
            branchKey: b.branchKey ?? null,
            selectedIdx: b.branchIndex,
            achieved: b.achievedPositionWorld,
            errM: b.positionErrorM,
          });
        }
      }
    } else if (destRes.status === 'reached') {
      candidateList.push({
        outAngles: destRes.solvedOutputAnglesRad,
        motorAngles: destRes.solvedMotorAnglesRad,
        branchKey: null,
        achieved: destRes.achievedPositionWorld,
        errM: destRes.positionErrorM,
      });
    }

    if (destRes.status === 'limit_clamped' && candidateList.length === 0) {
      failureStatus = 'limit_clamped';
      failureClamped = destRes.clampedJointIds;
      failureBranches = destRes.branches;
      failureWarning = `Held position — target exceeds joint angle limits (${destRes.clampedJointIds.join(', ')}).`;
    }

    // Filter to non-singular (or singularity-escaping) destinations
    const validDestinations = candidateList.filter((cand) => {
      if (enforceSafePosture && useAnalytical4 && cand.branchKey && !cand.branchKey.startsWith('back:')) {
        return false;
      }
      const candJoints = buildJointsWithMotors(joints, cand.motorAngles);
      const candSing = assess(candJoints);
      return !candSing.isSingular || isEscapingSingularity(startSing, candSing);
    });

    validDestinations.sort((a, b) => {
      const aMatch = preferredBranchKey && a.branchKey === preferredBranchKey ? 0 : 1;
      const bMatch = preferredBranchKey && b.branchKey === preferredBranchKey ? 0 : 1;
      if (aMatch !== bMatch) return aMatch - bMatch;
      const dA = weightedJointDistance(a.outAngles, startOut, joints, activeJointIds);
      const dB = weightedJointDistance(b.outAngles, startOut, joints, activeJointIds);
      return dA - dB;
    });

    const orientFrame =
      enforceSafePosture && useAnalytical4
        ? extractJ4OrientationFrame(placements, joints, transmissions, model)
        : null;
    let limitBlockedJoint: JointId | null = null;
    for (const cand of validDestinations) {
      const jointDeltaMap: Partial<Record<JointId, number>> = {};
      let maxDelta = 0;
      for (const jid of activeJointIds) {
        const joint = joints[jid];
        let d = jointDelta(cand.outAngles[jid] ?? 0, startOut[jid] ?? 0, joint);
        // When entering safe posture over the top, never swing J2 through the downward hemisphere
        if (enforceSafePosture && useAnalytical4 && jid === 'J2' && orientFrame) {
          const qStart = startOut.J2 ?? 0;
          const qMid = wrapPi(qStart + 0.5 * d);
          const dipsDown =
            orientFrame.zUpSign < 0
              ? qMid > (20 * Math.PI) / 180 && qMid < (160 * Math.PI) / 180
              : qMid < (-20 * Math.PI) / 180 && qMid > (-160 * Math.PI) / 180;
          if (dipsDown) {
            const altD = d > 0 ? d - 2 * Math.PI : d + 2 * Math.PI;
            if (isWithinJointLimits(qStart + altD, joint)) {
              d = altD;
            }
          }
        }
        jointDeltaMap[jid] = d;
        maxDelta = Math.max(maxDelta, Math.abs(d));
      }
      const numWp = Math.max(
        2,
        Math.min(48, Math.ceil(maxDelta / JOINT_SPACE_SUBSTEP_RAD)),
      );

      let prevSing = startSing;
      let prevFloor = startFloor;
      let prevLockedJ4Motor = joints.J4?.motorAngleRad;
      let minSigmaAlongArc = startSing.minSigmaMPerRad;
      let arcOk = true;
      const motorWaypoints: Array<Partial<Record<JointId, number>>> = [];

      for (let k = 1; k <= numWp; k++) {
        const s = k / numWp;
        const stepMotors: Partial<Record<JointId, number>> = {};
        for (const jid of activeJointIds) {
          const joint = joints[jid];
          const tx = joint.transmissionId ? transmissions[joint.transmissionId] : undefined;
          if (!isJointConfigured(joint, transmissions) || !tx) {
            arcOk = false;
            break;
          }
          const qStart = startOut[jid] ?? 0;
          const d = jointDeltaMap[jid] ?? 0;
          const qInterp = qStart + d * s;
          if (!isWithinJointLimits(qInterp, joint)) {
            limitBlockedJoint = jid;
            arcOk = false;
            break;
          }
          stepMotors[jid] = model.invertOutputAngle(qInterp, {
            ratio: tx.ratio,
            direction: joint.direction,
            zeroOffsetRad: joint.zeroOffset,
          });
        }
        if (!arcOk) break;

        let stepJoints = buildJointsWithMotors(joints, stepMotors);
        if (j4LockEnabled && activeJointIds.includes('J4')) {
          // Unwrap from the previous waypoint's locked J4 angle to prevent ±360° wrap jumps
          if (prevLockedJ4Motor !== undefined) {
            stepJoints = buildJointsWithMotors(stepJoints, { J4: prevLockedJ4Motor });
          }
          const candSide: 'front' | 'back' = cand.branchKey?.startsWith('back:')
            ? 'back'
            : 'front';
          const lockSol = solveJ4ForGroundPitch(
            placements,
            stepJoints,
            transmissions,
            (j4LockedAngleDeg * Math.PI) / 180,
            model,
            candSide,
          );
          if (lockSol) {
            if (lockSol.clampedToLimit !== null) {
              limitBlockedJoint = 'J4';
              arcOk = false;
              break;
            }
            stepMotors.J4 = lockSol.motorAngleRad;
            prevLockedJ4Motor = lockSol.motorAngleRad;
            stepJoints = buildJointsWithMotors(stepJoints, { J4: lockSol.motorAngleRad });
          }
        }

        if (enforceSafePosture && useAnalytical4) {
          const wpFk = computeForwardKinematics(placements, stepJoints, transmissions, model);
          const ax3 = wpFk.jointWorldAxes.find((a) => a.jointId === 'J3');
          if (ax3 && ax3.originWorld[2] < 0.03) {
            arcOk = false;
            break;
          }
          if (checkFloor && prevFloor) {
            const wpFloor = assessArmFloorClearanceFromFk(placements, wpFk, endEffector, effFloorZ, linkRadiusM);
            if (!wpFloor.clear && !isEscapingFloorViolation(prevFloor, wpFloor)) {
              arcOk = false;
              break;
            }
            prevFloor = wpFloor;
          }
        } else if (checkFloor && prevFloor) {
          const wpFk = computeForwardKinematics(placements, stepJoints, transmissions, model);
          const wpFloor = assessArmFloorClearanceFromFk(placements, wpFk, endEffector, effFloorZ, linkRadiusM);
          if (!wpFloor.clear && !isEscapingFloorViolation(prevFloor, wpFloor)) {
            arcOk = false;
            break;
          }
          prevFloor = wpFloor;
        }

        const wpSing = assess(stepJoints);
        // A pure joint-space overhead transition from 'front' -> 'back' has finite, smooth
        // joint velocities even when the TCP briefly crosses r = 0 high above the base.
        const allowOverheadBasePass =
          skipCartesianForPostureEntry &&
          wpSing.kind === 'base_axis' &&
          k < numWp;
        if (wpSing.isSingular && !allowOverheadBasePass && !isEscapingSingularity(prevSing, wpSing)) {
          arcOk = false;
          break;
        }
        prevSing = wpSing;
        minSigmaAlongArc = Math.min(minSigmaAlongArc, wpSing.minSigmaMPerRad);
        motorWaypoints.push(stepMotors);
      }

      if (arcOk && motorWaypoints.length > 0) {
        const finalMotors = motorWaypoints[motorWaypoints.length - 1];
        const finalJoints = buildJointsWithMotors(joints, finalMotors);
        const finalFk = computeForwardKinematics(placements, finalJoints, transmissions, model);
        const finalOut = extractOutputAnglesFromFk(finalFk, activeJointIds);
        const finalPose = computeEndEffectorWorldPose(
          placements,
          finalFk.effectiveLocalTransforms,
          endEffector,
        );
        const finalAchieved: Vec3 = finalPose?.position ?? cand.achieved;
        const finalErrM = dist3(finalAchieved, targetPositionWorld);
        if (finalErrM > Math.max(positionToleranceM * 2, 0.002)) {
          continue;
        }

        return {
          blocked: false,
          warning: null,
          motorWaypoints,
          finalMotorAnglesRad: finalMotors,
          chosenBranchKey: cand.branchKey,
          result: {
            ...destRes,
            status: 'reached',
            reachable: true,
            solvedOutputAnglesRad: finalOut,
            solvedMotorAnglesRad: finalMotors,
            achievedPositionWorld: finalAchieved,
            positionErrorM: finalErrM,
            selectedBranchIndex: cand.selectedIdx ?? destRes.selectedBranchIndex,
            message: `${destRes.message} · smooth joint-space path (${motorWaypoints.length} pts)`,
            blocked: false,
            warning: null,
            singularityKind: 'none',
            minSigmaMPerRad: minSigmaAlongArc,
            pathType: 'joint_space',
          },
        };
      }
    }
      if (limitBlockedJoint && failureStatus !== 'limit_clamped') {
        failureStatus = 'limit_clamped';
        failureClamped = [limitBlockedJoint];
        failureWarning = `Held position — path exceeds ${limitBlockedJoint} angle limit.`;
      }
  }

  // ---------------- Phase C: Block motion & emit warning ----------------
  return makeBlockedPlan({
    startTcp,
    targetPositionWorld,
    activeJointIds,
    solverUsed,
    status: failureStatus,
    warning: failureWarning,
    singularityKind: failureKind,
    minSigmaMPerRad: failureMinSigma,
    clampedJointIds: failureClamped,
    branches: failureBranches,
  });
}
