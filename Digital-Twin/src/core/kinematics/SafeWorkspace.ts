import { extract2DofGeometry } from './AnalyticalIk2Dof';
import { extract3DofGeometry } from './AnalyticalIk3Dof';
import { extract4DofGeometry, solveAnalytical4DofIk } from './AnalyticalIk4Dof';
import { solveAnalytical3DofIk } from './AnalyticalIk3Dof';
import {
  computeEndEffectorWorldPose,
  computeForwardKinematics,
  isJointConfigured,
  JOINT_ORDER,
  type ForwardKinematicsResult,
} from './KinematicsEngine';
import {
  evaluateFastPoEFk,
  type FastPoEFkKernel,
} from './FastPoEFk';
import {
  BASE_AXIS_MIN_RADIAL_M,
  assessPoseSingularity,
} from './SingularityGuard';
import {
  detectJ4AzimuthSide,
  solveJ4ForGroundPitch,
} from './J4OrientationLock';
import {
  defaultTransmissionModel,
  type ITransmissionModel,
} from '../transmission/TransmissionModel';
import type {
  ArmFloorClearanceResult,
  CadAssetManifest,
  ComponentPlacement,
  EndEffectorConfig,
  IkPitchMode,
  JointDef,
  JointId,
  SafePointEvaluation,
  SafePointViolationKind,
  SafeWorkspaceSphere,
  TransmissionDef,
  Vec3,
} from '../types';

/** Exact world Z height of the underside of encoder_encclosure across rev_A/B/C (-10 mm). */
export const DEFAULT_FLOOR_SURFACE_Z_M = -0.01;

/** Minimum vertical clearances above the flat solid surface, derived from rev_C GLB envelopes. */
export const TCP_FLOOR_CLEARANCE_M = 0.04; // 40 mm (gripper_holder_l/r & gripper_mg_996_r)
export const J4_FLOOR_CLEARANCE_M = 0.038; // 38 mm (servo_holder housing)
export const J3_FLOOR_CLEARANCE_M = 0.06; // 60 mm (j_3_base cycloidal gearbox housing)
export const J2_FLOOR_CLEARANCE_M = 0.04; // 40 mm (shoulder housing)

/** Numerical tolerance for floor boundary checks (0.5 mm). */
export const FLOOR_TOLERANCE_M = 0.0005;

/** Singularity & reachability margins for the invisible mathematical 3D safe workspace sphere. */
export const SAFE_ELBOW_MARGIN_RAD = (15 * Math.PI) / 180; // 15° from 0° extension & 180° fold
export const OUTER_SPHERE_MARGIN_M = 0.01; // 10 mm inside outer reach boundary
export const INNER_SPHERE_MARGIN_M = 0.01; // 10 mm outside inner cavity boundary
export const MIN_BASE_CYLINDER_RADIUS_M = 0.06; // 60 mm (clears 22 mm J1 singularity & 55 mm transit)

const DEFAULT_LINK_RADIUS_M = 0.022;

function clamp(v: number, lo: number, hi: number): number {
  return Math.max(lo, Math.min(hi, v));
}

function dot3(a: Vec3, b: Vec3): number {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

/**
 * Derives the flat solid floor surface height (world Z, metres) from the loaded
 * CAD manifest's world alignment bounds. Defaults to -10.0 mm.
 */
export function getFloorSurfaceZM(manifest?: CadAssetManifest | null): number {
  const minZMm = manifest?.worldAlignment?.totalAssemblyBoundsMm?.min?.[2];
  if (typeof minZMm === 'number' && Number.isFinite(minZMm)) {
    return minZMm * 0.001;
  }
  return DEFAULT_FLOOR_SURFACE_Z_M;
}

/**
 * Checks whether all arm joint origins and the TCP stay strictly above the flat
 * solid surface (since link segments are convex, endpoint checks also guarantee
 * the entire cylinder between consecutive joints stays above floorSurfaceZM).
 */
export function assessArmFloorClearanceFromPoints(
  pts: { p2?: Vec3 | null; p3?: Vec3 | null; p4?: Vec3 | null; tcp: Vec3 },
  floorSurfaceZM: number = DEFAULT_FLOOR_SURFACE_Z_M,
  linkRadiusM: number = DEFAULT_LINK_RADIUS_M,
): ArmFloorClearanceResult {
  const r = Number.isFinite(linkRadiusM) ? Math.max(0, linkRadiusM) : DEFAULT_LINK_RADIUS_M;
  const tcpMinZ = floorSurfaceZM + Math.max(TCP_FLOOR_CLEARANCE_M, r);
  const j4MinZ = floorSurfaceZM + Math.max(J4_FLOOR_CLEARANCE_M, r);
  const j3MinZ = floorSurfaceZM + Math.max(J3_FLOOR_CLEARANCE_M, r);
  const j2MinZ = floorSurfaceZM + Math.max(J2_FLOOR_CLEARANCE_M, r);

  let worstPart: 'TCP' | 'J4' | 'J3' | 'J2' = 'TCP';
  let worstZM = pts.tcp[2];
  let minAllowedZM = tcpMinZ;
  let minClearanceM = pts.tcp[2] - tcpMinZ;

  const check = (part: 'TCP' | 'J4' | 'J3' | 'J2', z: number, minZ: number) => {
    const clr = z - minZ;
    if (clr < minClearanceM) {
      minClearanceM = clr;
      worstPart = part;
      worstZM = z;
      minAllowedZM = minZ;
    }
  };

  if (pts.p4) check('J4', pts.p4[2], j4MinZ);
  if (pts.p3) check('J3', pts.p3[2], j3MinZ);
  if (pts.p2) check('J2', pts.p2[2], j2MinZ);

  return {
    clear: minClearanceM >= -FLOOR_TOLERANCE_M,
    minClearanceM,
    worstPart,
    worstZM,
    minAllowedZM,
    floorSurfaceZM,
  };
}

/**
 * Fast allocation-minimal floor check using the scalar Product-of-Exponentials kernel.
 */
export function assessFastArmFloorClearance(
  kernel: FastPoEFkKernel,
  outputAngles: Partial<Record<JointId, number>>,
  floorSurfaceZM: number = DEFAULT_FLOOR_SURFACE_Z_M,
  linkRadiusM: number = DEFAULT_LINK_RADIUS_M,
): ArmFloorClearanceResult {
  const fk = evaluateFastPoEFk(kernel, outputAngles);
  return assessArmFloorClearanceFromPoints(fk, floorSurfaceZM, linkRadiusM);
}

/**
 * Evaluates full-arm floor clearance from a precomputed ForwardKinematicsResult.
 */
export function assessArmFloorClearanceFromFk(
  placements: Record<string, ComponentPlacement>,
  fk: ForwardKinematicsResult,
  endEffector: EndEffectorConfig | null,
  floorSurfaceZM: number = DEFAULT_FLOOR_SURFACE_Z_M,
  linkRadiusM: number = DEFAULT_LINK_RADIUS_M,
): ArmFloorClearanceResult {
  const ax2 = fk.jointWorldAxes.find((a) => a.jointId === 'J2');
  const ax3 = fk.jointWorldAxes.find((a) => a.jointId === 'J3');
  const ax4 = fk.jointWorldAxes.find((a) => a.jointId === 'J4');
  const tcpPose = endEffector
    ? computeEndEffectorWorldPose(placements, fk.effectiveLocalTransforms, endEffector)
    : null;

  const fallbackTcp: Vec3 = tcpPose?.position ?? ax4?.originWorld ?? ax3?.originWorld ?? ax2?.originWorld ?? [0, 0, floorSurfaceZM + 1];
  return assessArmFloorClearanceFromPoints(
    {
      p2: ax2?.originWorld ?? null,
      p3: ax3?.originWorld ?? null,
      p4: ax4?.originWorld ?? null,
      tcp: fallbackTcp,
    },
    floorSurfaceZM,
    linkRadiusM,
  );
}

/**
 * Evaluates full-arm floor clearance directly from joint motor state.
 */
export function assessArmFloorClearance(
  placements: Record<string, ComponentPlacement>,
  joints: Record<JointId, JointDef>,
  transmissions: Record<string, TransmissionDef>,
  endEffector: EndEffectorConfig | null,
  floorSurfaceZM: number = DEFAULT_FLOOR_SURFACE_Z_M,
  linkRadiusM: number = DEFAULT_LINK_RADIUS_M,
  model: ITransmissionModel = defaultTransmissionModel,
): ArmFloorClearanceResult {
  const fk = computeForwardKinematics(placements, joints, transmissions, model);
  return assessArmFloorClearanceFromFk(placements, fk, endEffector, floorSurfaceZM, linkRadiusM);
}

/**
 * Returns true if a step strictly moves upward out of an existing floor violation.
 */
export function isEscapingFloorViolation(
  prev: ArmFloorClearanceResult,
  next: ArmFloorClearanceResult,
): boolean {
  if (prev.clear) return false;
  if (next.clear) return true;
  return next.minClearanceM > prev.minClearanceM + 0.0002;
}

export interface ComputeSafeWorkspaceParams {
  placements: Record<string, ComponentPlacement>;
  joints: Record<JointId, JointDef>;
  transmissions: Record<string, TransmissionDef>;
  endEffector: EndEffectorConfig | null;
  floorSurfaceZM?: number;
  linkRadiusM?: number;
  model?: ITransmissionModel;
}

/**
 * Computes the pure mathematical 3D safe workspace sphere from live CAD geometry
 * (strictly ignoring obstacles). Never rendered as a 3D mesh.
 */
export function computeSafeWorkspaceSphere(
  params: ComputeSafeWorkspaceParams,
): SafeWorkspaceSphere | null {
  const {
    placements,
    joints,
    transmissions,
    endEffector,
    floorSurfaceZM = DEFAULT_FLOOR_SURFACE_Z_M,
    linkRadiusM = DEFAULT_LINK_RADIUS_M,
    model = defaultTransmissionModel,
  } = params;

  if (!endEffector || !placements[endEffector.componentId]) return null;

  const r = Number.isFinite(linkRadiusM) ? Math.max(0, linkRadiusM) : DEFAULT_LINK_RADIUS_M;
  const tcpFloorClearanceM = Math.max(TCP_FLOOR_CLEARANCE_M, r);
  const j3MinZM = floorSurfaceZM + Math.max(J3_FLOOR_CLEARANCE_M, r);
  const j4MinZM = floorSurfaceZM + Math.max(J4_FLOOR_CLEARANCE_M, r);
  const minSafeTcpZM = floorSurfaceZM + tcpFloorClearanceM;

  // Evaluate live zero-pose axes for J1 & J2
  const zeroJoints: Record<JointId, JointDef> = { ...joints };
  for (const jid of JOINT_ORDER) {
    const j = joints[jid];
    if (!isJointConfigured(j, transmissions)) continue;
    const tx = transmissions[j.transmissionId!];
    zeroJoints[jid] = {
      ...j,
      limits: null,
      motorAngleRad: model.invertOutputAngle(0, {
        ratio: tx.ratio,
        direction: j.direction,
        zeroOffsetRad: j.zeroOffset,
      }),
    };
  }

  const fk0 = computeForwardKinematics(placements, zeroJoints, transmissions, model);
  const ax1 = fk0.jointWorldAxes.find((a) => a.jointId === 'J1');
  const ax2 = fk0.jointWorldAxes.find((a) => a.jointId === 'J2');
  if (!ax1 || !ax2) return null;

  const a1Len = Math.hypot(ax1.axisWorld[0], ax1.axisWorld[1], ax1.axisWorld[2]) || 1;
  const a1: Vec3 = [
    ax1.axisWorld[0] / a1Len,
    ax1.axisWorld[1] / a1Len,
    ax1.axisWorld[2] / a1Len,
  ];
  const p1 = ax1.originWorld;
  const p2 = ax2.originWorld;
  const proj = dot3([p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]], a1);
  const centerWorld: Vec3 = [
    p1[0] + proj * a1[0],
    p1[1] + proj * a1[1],
    p1[2] + proj * a1[2],
  ];

  const geom4 = extract4DofGeometry(placements, joints, transmissions, endEffector, undefined, model);
  if (geom4) {
    const { link1LengthM: L1, link2LengthM: L2, link3LengthM: L3, lateralOffsetM: dLat } = geom4;
    const cosM = Math.cos(SAFE_ELBOW_MARGIN_RAD);
    const rWristMax = Math.sqrt(Math.max(0, L1 * L1 + L2 * L2 + 2 * L1 * L2 * cosM));
    const rWristMin = Math.sqrt(Math.max(0, L1 * L1 + L2 * L2 - 2 * L1 * L2 * cosM));
    const outerRadiusM = Math.max(0.05, rWristMax + L3 - OUTER_SPHERE_MARGIN_M);
    const innerRadiusM = Math.max(
      MIN_BASE_CYLINDER_RADIUS_M,
      Math.max(0, rWristMin - L3) + INNER_SPHERE_MARGIN_M,
    );
    const baseCylinderRadiusM = Math.max(
      MIN_BASE_CYLINDER_RADIUS_M,
      Math.abs(dLat) + BASE_AXIS_MIN_RADIAL_M,
    );
    const maxSafeTcpZM =
      outerRadiusM > baseCylinderRadiusM
        ? centerWorld[2] + Math.sqrt(outerRadiusM * outerRadiusM - baseCylinderRadiusM * baseCylinderRadiusM)
        : centerWorld[2] + outerRadiusM;

    return {
      centerWorld,
      outerRadiusM,
      innerRadiusM: Math.min(innerRadiusM, outerRadiusM - 0.01),
      baseCylinderRadiusM,
      floorSurfaceZM,
      minSafeTcpZM,
      maxSafeTcpZM,
      j3MinZM,
      j4MinZM,
      tcpFloorClearanceM,
      maxGeometricReachM: geom4.maxReachM,
      dof: 4,
    };
  }

  const geom3 = extract3DofGeometry(placements, joints, transmissions, endEffector, undefined, model);
  if (geom3) {
    const { link1LengthM: L1, link2LengthM: L2, lateralOffsetM: dLat } = geom3;
    const cosM = Math.cos(SAFE_ELBOW_MARGIN_RAD);
    const rWristMax = Math.sqrt(Math.max(0, L1 * L1 + L2 * L2 + 2 * L1 * L2 * cosM));
    const rWristMin = Math.sqrt(Math.max(0, L1 * L1 + L2 * L2 - 2 * L1 * L2 * cosM));
    const outerRadiusM = Math.max(0.05, rWristMax - OUTER_SPHERE_MARGIN_M);
    const innerRadiusM = Math.max(
      MIN_BASE_CYLINDER_RADIUS_M,
      rWristMin + INNER_SPHERE_MARGIN_M,
    );
    const baseCylinderRadiusM = Math.max(
      MIN_BASE_CYLINDER_RADIUS_M,
      Math.abs(dLat) + BASE_AXIS_MIN_RADIAL_M,
    );
    const maxSafeTcpZM =
      outerRadiusM > baseCylinderRadiusM
        ? centerWorld[2] + Math.sqrt(outerRadiusM * outerRadiusM - baseCylinderRadiusM * baseCylinderRadiusM)
        : centerWorld[2] + outerRadiusM;

    return {
      centerWorld,
      outerRadiusM,
      innerRadiusM: Math.min(innerRadiusM, outerRadiusM - 0.01),
      baseCylinderRadiusM,
      floorSurfaceZM,
      minSafeTcpZM,
      maxSafeTcpZM,
      j3MinZM,
      j4MinZM,
      tcpFloorClearanceM,
      maxGeometricReachM: geom3.maxReachM,
      dof: 3,
    };
  }

  const geom2 = extract2DofGeometry(placements, joints, transmissions, endEffector, undefined, model);
  if (geom2) {
    const outerRadiusM = Math.max(0.05, geom2.effectiveRadiusM);
    const innerRadiusM = Math.max(0.03, outerRadiusM - 0.02);
    const baseCylinderRadiusM = Math.max(
      MIN_BASE_CYLINDER_RADIUS_M,
      Math.abs(geom2.lateralOffsetM) + BASE_AXIS_MIN_RADIAL_M,
    );
    const maxSafeTcpZM = centerWorld[2] + outerRadiusM;
    return {
      centerWorld,
      outerRadiusM,
      innerRadiusM,
      baseCylinderRadiusM,
      floorSurfaceZM,
      minSafeTcpZM,
      maxSafeTcpZM,
      j3MinZM,
      j4MinZM,
      tcpFloorClearanceM,
      maxGeometricReachM: outerRadiusM,
      dof: 2,
    };
  }

  return null;
}

/**
 * Exact horizontal annulus `[minRadiusM, maxRadiusM]` around the J1 yaw axis
 * on the plane `Z = zM` inside the mathematical 3D safe workspace sphere.
 */
export function getHorizontalRadiusRangeAtZ(
  sphere: SafeWorkspaceSphere,
  zM: number,
): { minRadiusM: number; maxRadiusM: number } {
  const dz = zM - sphere.centerWorld[2];
  const outerSq = sphere.outerRadiusM * sphere.outerRadiusM - dz * dz;
  if (outerSq <= 0) {
    return { minRadiusM: sphere.baseCylinderRadiusM, maxRadiusM: 0 };
  }
  const maxRadiusM = Math.sqrt(outerSq);
  const innerSq = sphere.innerRadiusM * sphere.innerRadiusM - dz * dz;
  const innerAtZ = innerSq > 0 ? Math.sqrt(innerSq) : 0;
  const minRadiusM = Math.max(sphere.baseCylinderRadiusM, innerAtZ);
  return { minRadiusM, maxRadiusM };
}

/**
 * Projects any 3D point analytically onto the nearest point inside the mathematical
 * 3D safe workspace sphere, above the flat solid floor, and outside the J1 base cylinder.
 */
export function projectPointToSafeSphereGeometry(
  point: Vec3,
  sphere: SafeWorkspaceSphere,
): Vec3 {
  const [cx, cy, cz] = sphere.centerWorld;
  const rMinBase = sphere.baseCylinderRadiusM;
  const zMin = sphere.minSafeTcpZM;
  const zMaxEffective =
    sphere.outerRadiusM > rMinBase
      ? cz + Math.sqrt(sphere.outerRadiusM * sphere.outerRadiusM - rMinBase * rMinBase)
      : cz + sphere.outerRadiusM;

  let z = clamp(point[2], zMin, Math.max(zMin, zMaxEffective));
  let dx = point[0] - cx;
  let dy = point[1] - cy;
  let rXy = Math.hypot(dx, dy);

  let ux: number;
  let uy: number;
  if (rXy < 1e-6) {
    // Deterministic outward direction along +X/-Y quadrant
    ux = Math.SQRT1_2;
    uy = -Math.SQRT1_2;
    rXy = rMinBase;
  } else {
    ux = dx / rXy;
    uy = dy / rXy;
  }

  // Clamp 3D sphere distance [innerRadiusM, outerRadiusM] first, keeping z >= zMin
  let dz = z - cz;
  let dist = Math.hypot(rXy, dz);
  if (dist > sphere.outerRadiusM && dist > 1e-9) {
    const scale = sphere.outerRadiusM / dist;
    rXy *= scale;
    dz *= scale;
    z = cz + dz;
    if (z < zMin) {
      z = zMin;
      const dzClamped = z - cz;
      const rSq = sphere.outerRadiusM * sphere.outerRadiusM - dzClamped * dzClamped;
      rXy = rSq > 0 ? Math.sqrt(rSq) : rMinBase;
    }
  } else if (dist < sphere.innerRadiusM) {
    if (dist > 1e-9) {
      const scale = sphere.innerRadiusM / dist;
      rXy *= scale;
      dz *= scale;
      z = cz + dz;
      if (z < zMin) {
        z = zMin;
        const dzClamped = z - cz;
        const rSq = sphere.innerRadiusM * sphere.innerRadiusM - dzClamped * dzClamped;
        rXy = rSq > 0 ? Math.sqrt(rSq) : rMinBase;
      }
    } else {
      z = Math.max(zMin, cz);
      const dzClamped = z - cz;
      const rSq = sphere.innerRadiusM * sphere.innerRadiusM - dzClamped * dzClamped;
      rXy = rSq > 0 ? Math.sqrt(rSq) : rMinBase;
    }
  }

  // Enforce J1 base cylinder clearance & horizontal ring at clamped Z
  const ring = getHorizontalRadiusRangeAtZ(sphere, z);
  if (ring.maxRadiusM < ring.minRadiusM) {
    // Near extreme top/bottom pole where inner or base cylinder squeezes annulus -> shift Z toward center
    const dzMax = Math.sqrt(Math.max(0, sphere.outerRadiusM * sphere.outerRadiusM - rMinBase * rMinBase));
    z = clamp(cz, zMin, cz + dzMax);
    const fixedRing = getHorizontalRadiusRangeAtZ(sphere, z);
    rXy = clamp(rXy, fixedRing.minRadiusM, Math.max(fixedRing.minRadiusM, fixedRing.maxRadiusM));
  } else {
    rXy = clamp(rXy, ring.minRadiusM, ring.maxRadiusM);
  }

  // Tiny inward safety nudge when sitting exactly on an edge so float rounding stays strictly inside
  const finalDist = Math.hypot(rXy, z - cz);
  if (finalDist > sphere.outerRadiusM - 1e-4) {
    const scale = (sphere.outerRadiusM - 0.0005) / finalDist;
    const candZ = cz + (z - cz) * scale;
    const candR = rXy * scale;
    if (candZ >= zMin && candR >= rMinBase) {
      z = candZ;
      rXy = candR;
    } else {
      const dzClamped = z - cz;
      const maxR = Math.sqrt(
        Math.max(0, (sphere.outerRadiusM - 0.0005) ** 2 - dzClamped * dzClamped),
      );
      rXy = Math.max(rMinBase, Math.min(rXy, maxR));
    }
  }

  return [cx + ux * rXy, cy + uy * rXy, z];
}

export interface SafeWorkspaceKinematicParams {
  placements: Record<string, ComponentPlacement>;
  joints: Record<JointId, JointDef>;
  transmissions: Record<string, TransmissionDef>;
  endEffector: EndEffectorConfig;
  pitchMode?: IkPitchMode;
  targetPitchRad?: number;
  enforceSafePosture?: boolean;
  j4LockEnabled?: boolean;
  j4LockedAngleDeg?: number;
  linkRadiusM?: number;
  model?: ITransmissionModel;
}

/**
 * Evaluates whether a world-space Pick/Place point lies strictly inside the
 * mathematical 3D safe workspace sphere and above the flat solid surface.
 * Strictly ignores all obstacles.
 */
export function evaluatePointInSafeWorkspace(
  pointWorld: Vec3,
  sphere: SafeWorkspaceSphere,
  kinematicParams?: SafeWorkspaceKinematicParams,
): SafePointEvaluation {
  const [cx, cy, cz] = sphere.centerWorld;
  const dx = pointWorld[0] - cx;
  const dy = pointWorld[1] - cy;
  const dz = pointWorld[2] - cz;
  const radialXyM = Math.hypot(dx, dy);
  const distFromCenterM = Math.hypot(radialXyM, dz);
  const zAboveFloorM = pointWorld[2] - sphere.floorSurfaceZM;
  const ring = getHorizontalRadiusRangeAtZ(sphere, pointWorld[2]);

  const tol = 0.0005; // 0.5 mm tolerance

  let violation: SafePointViolationKind = 'none';
  let reason: string | null = null;

  if (pointWorld[2] < sphere.minSafeTcpZM - tol) {
    violation = 'below_floor';
    reason = `Below safe solid surface height (Z = ${(pointWorld[2] * 1000).toFixed(1)} mm < min ${(sphere.minSafeTcpZM * 1000).toFixed(1)} mm; floor at ${(sphere.floorSurfaceZM * 1000).toFixed(0)} mm).`;
  } else if (distFromCenterM > sphere.outerRadiusM + tol) {
    violation = 'outside_outer_sphere';
    reason = `Outside 3D safe sphere range (R = ${(distFromCenterM * 1000).toFixed(1)} mm > max ${(sphere.outerRadiusM * 1000).toFixed(1)} mm).`;
  } else if (distFromCenterM < sphere.innerRadiusM - tol) {
    violation = 'inside_inner_sphere';
    reason = `Inside inner safe cavity (R = ${(distFromCenterM * 1000).toFixed(1)} mm < min ${(sphere.innerRadiusM * 1000).toFixed(1)} mm).`;
  } else if (radialXyM < sphere.baseCylinderRadiusM - tol) {
    violation = 'inside_base_cylinder';
    reason = `Too close to J1 base axis (XY = ${(radialXyM * 1000).toFixed(1)} mm < min ${(sphere.baseCylinderRadiusM * 1000).toFixed(1)} mm).`;
  }

  let nearestSafePoint =
    violation === 'none'
      ? ([pointWorld[0], pointWorld[1], pointWorld[2]] as Vec3)
      : projectPointToSafeSphereGeometry(pointWorld, sphere);

  if (kinematicParams) {
    const checkKinematic = (
      pt: Vec3,
    ): { ok: true } | { ok: false; violation: SafePointViolationKind; reason: string } => {
      const {
        placements,
        joints,
        transmissions,
        endEffector,
        pitchMode = 'auto',
        targetPitchRad = 0,
        enforceSafePosture = true,
        j4LockEnabled = false,
        j4LockedAngleDeg = 0,
        linkRadiusM = DEFAULT_LINK_RADIUS_M,
        model = defaultTransmissionModel,
      } = kinematicParams;

      const effPitchMode: IkPitchMode = j4LockEnabled ? 'fixed' : pitchMode;
      const effPitchRad = j4LockEnabled ? (j4LockedAngleDeg * Math.PI) / 180 : targetPitchRad;

      const geom4 = extract4DofGeometry(placements, joints, transmissions, endEffector, undefined, model);
      const geom3 = !geom4
        ? extract3DofGeometry(placements, joints, transmissions, endEffector, undefined, model)
        : null;

      if (!geom4 && !geom3) {
        return { ok: true };
      }

      const activeJointIds: JointId[] = geom4
        ? ['J1', 'J2', 'J3', 'J4']
        : ['J1', 'J2', 'J3'];
      const lateralOffsetM = geom4 ? geom4.lateralOffsetM : geom3!.lateralOffsetM;

      const res = geom4
        ? solveAnalytical4DofIk({
            placements,
            joints,
            transmissions,
            endEffector,
            targetPositionWorld: pt,
            options: {
              branchPreference: 'auto',
              pitchMode: effPitchMode,
              targetPitchRad: effPitchRad,
              enforceSafePosture,
              model,
            },
          })
        : solveAnalytical3DofIk({
            placements,
            joints,
            transmissions,
            endEffector,
            targetPositionWorld: pt,
            options: {
              branchPreference: 'auto',
              model,
            },
          });

      if (res.status !== 'reached') {
        return {
          ok: false,
          violation: 'kinematic_unreachable',
          reason:
            res.status === 'limit_clamped'
              ? `Unreachable within joint limits (${res.clampedJointIds.join(', ')}).`
              : `Outside reachable 3D safe workspace (${(res.positionErrorM * 1000).toFixed(1)} mm away).`,
        };
      }

      const posedJoints: Record<JointId, JointDef> = { ...joints };
      for (const jid of activeJointIds) {
        const m = res.solvedMotorAnglesRad[jid];
        if (m !== undefined && Number.isFinite(m)) {
          posedJoints[jid] = { ...posedJoints[jid], motorAngleRad: m };
        }
      }

      const fk = computeForwardKinematics(placements, posedJoints, transmissions, model);
      const floor = assessArmFloorClearanceFromFk(
        placements,
        fk,
        endEffector,
        sphere.floorSurfaceZM,
        linkRadiusM,
      );
      if (!floor.clear) {
        return {
          ok: false,
          violation: 'arm_below_floor',
          reason: `Arm (${floor.worstPart}) would cross below the flat solid surface (Z = ${(floor.worstZM * 1000).toFixed(1)} mm < ${(floor.minAllowedZM * 1000).toFixed(1)} mm).`,
        };
      }

      const sing = assessPoseSingularity({
        placements,
        joints: posedJoints,
        transmissions,
        endEffector,
        activeJointIds,
        lateralOffsetM,
        model,
      });
      if (sing.isSingular) {
        return {
          ok: false,
          violation: 'singular',
          reason: sing.reason ?? 'Point lies too close to a kinematic singularity.',
        };
      }

      return { ok: true };
    };

    const kinRes = checkKinematic(pointWorld);
    if (violation === 'none' && !kinRes.ok) {
      violation = kinRes.violation;
      reason = kinRes.reason;
    }

    // If we need a nearestSafePoint, verify it kinematically and pull inward along ray if needed
    if (violation !== 'none') {
      if (!checkKinematic(nearestSafePoint).ok) {
        const azLen = Math.hypot(dx, dy);
        const ux = azLen > 1e-6 ? dx / azLen : Math.SQRT1_2;
        const uy = azLen > 1e-6 ? dy / azLen : -Math.SQRT1_2;
        const rMid = Math.max(
          sphere.baseCylinderRadiusM + 0.02,
          0.5 * (sphere.innerRadiusM + sphere.outerRadiusM),
        );
        const anchor: Vec3 = [
          cx + ux * Math.min(rMid, sphere.outerRadiusM - 0.03),
          cy + uy * Math.min(rMid, sphere.outerRadiusM - 0.03),
          Math.max(sphere.minSafeTcpZM + 0.04, cz),
        ];
        const anchorGeom = projectPointToSafeSphereGeometry(anchor, sphere);
        if (checkKinematic(anchorGeom).ok) {
          let lo = 0;
          let hi = 1;
          let best = anchorGeom;
          for (let i = 0; i < 12; i++) {
            const t = 0.5 * (lo + hi);
            const cand = projectPointToSafeSphereGeometry(
              [
                nearestSafePoint[0] + (anchorGeom[0] - nearestSafePoint[0]) * t,
                nearestSafePoint[1] + (anchorGeom[1] - nearestSafePoint[1]) * t,
                nearestSafePoint[2] + (anchorGeom[2] - nearestSafePoint[2]) * t,
              ],
              sphere,
            );
            if (checkKinematic(cand).ok) {
              best = cand;
              hi = t;
            } else {
              lo = t;
            }
          }
          nearestSafePoint = best;
        } else {
          nearestSafePoint = anchorGeom;
        }
      }
    }
  }

  return {
    safe: violation === 'none',
    violation,
    reason,
    distFromCenterM,
    radialXyM,
    zAboveFloorM,
    maxHorizontalRadiusAtZM: ring.maxRadiusM,
    nearestSafePoint,
  };
}

export interface ClampJointMoveAboveFloorParams {
  placements: Record<string, ComponentPlacement>;
  prevJoints: Record<JointId, JointDef>;
  candidateJoints: Record<JointId, JointDef>;
  transmissions: Record<string, TransmissionDef>;
  endEffector: EndEffectorConfig | null;
  floorSurfaceZM?: number;
  linkRadiusM?: number;
  j4LockEnabled?: boolean;
  j4LockedAngleDeg?: number;
  model?: ITransmissionModel;
}

/**
 * Clamps any joint move (FK slider, numeric input, motor simulation, hardware
 * telemetry, or limit preview) so the robot never crosses below the flat solid surface.
 * Clean no-op when no assembly / end-effector is loaded.
 */
export function clampJointMoveAboveFloor(params: ClampJointMoveAboveFloorParams): {
  joints: Record<JointId, JointDef>;
  clamped: boolean;
  warning: string | null;
  clearance: ArmFloorClearanceResult;
} {
  const {
    placements,
    prevJoints,
    candidateJoints,
    transmissions,
    endEffector,
    floorSurfaceZM = DEFAULT_FLOOR_SURFACE_Z_M,
    linkRadiusM = DEFAULT_LINK_RADIUS_M,
    j4LockEnabled = false,
    j4LockedAngleDeg = 0,
    model = defaultTransmissionModel,
  } = params;

  const fallbackClear: ArmFloorClearanceResult = {
    clear: true,
    minClearanceM: Infinity,
    worstPart: 'TCP',
    worstZM: floorSurfaceZM + 1,
    minAllowedZM: floorSurfaceZM + Math.max(TCP_FLOOR_CLEARANCE_M, linkRadiusM),
    floorSurfaceZM,
  };

  if (!endEffector || !placements[endEffector.componentId]) {
    return {
      joints: candidateJoints,
      clamped: false,
      warning: null,
      clearance: fallbackClear,
    };
  }

  const candClr = assessArmFloorClearance(
    placements,
    candidateJoints,
    transmissions,
    endEffector,
    floorSurfaceZM,
    linkRadiusM,
    model,
  );
  if (candClr.clear) {
    return { joints: candidateJoints, clamped: false, warning: null, clearance: candClr };
  }

  const prevClr = assessArmFloorClearance(
    placements,
    prevJoints,
    transmissions,
    endEffector,
    floorSurfaceZM,
    linkRadiusM,
    model,
  );
  // Allow escaping upward if the arm started below the floor
  if (isEscapingFloorViolation(prevClr, candClr)) {
    return { joints: candidateJoints, clamped: false, warning: null, clearance: candClr };
  }

  const movedIds = JOINT_ORDER.filter(
    (jid) => Math.abs(candidateJoints[jid].motorAngleRad - prevJoints[jid].motorAngleRad) > 1e-9,
  );
  if (movedIds.length === 0 || !prevClr.clear) {
    return {
      joints: prevJoints,
      clamped: true,
      warning: `Stopped at flat solid surface — ${candClr.worstPart} would cross below Z = ${(candClr.minAllowedZM * 1000).toFixed(1)} mm.`,
      clearance: prevClr,
    };
  }

  const buildAt = (t: number): Record<JointId, JointDef> => {
    const out: Record<JointId, JointDef> = { ...prevJoints };
    for (const jid of movedIds) {
      const m0 = prevJoints[jid].motorAngleRad;
      const m1 = candidateJoints[jid].motorAngleRad;
      out[jid] = { ...prevJoints[jid], motorAngleRad: m0 + (m1 - m0) * t };
    }
    if (j4LockEnabled) {
      const side = detectJ4AzimuthSide(placements, out, transmissions, model);
      const sol = solveJ4ForGroundPitch(
        placements,
        out,
        transmissions,
        (j4LockedAngleDeg * Math.PI) / 180,
        model,
        side,
      );
      if (sol) {
        out.J4 = { ...out.J4, motorAngleRad: sol.motorAngleRad };
      }
    }
    return out;
  };

  let lo = 0;
  let hi = 1;
  let bestJoints = prevJoints;
  let bestClr = prevClr;
  for (let i = 0; i < 12; i++) {
    const mid = 0.5 * (lo + hi);
    const midJoints = buildAt(mid);
    const midClr = assessArmFloorClearance(
      placements,
      midJoints,
      transmissions,
      endEffector,
      floorSurfaceZM,
      linkRadiusM,
      model,
    );
    if (midClr.clear) {
      lo = mid;
      bestJoints = midJoints;
      bestClr = midClr;
    } else {
      hi = mid;
    }
  }

  return {
    joints: bestJoints,
    clamped: true,
    warning: `Stopped at flat solid surface — ${candClr.worstPart} would cross below Z = ${(candClr.minAllowedZM * 1000).toFixed(1)} mm.`,
    clearance: bestClr,
  };
}
