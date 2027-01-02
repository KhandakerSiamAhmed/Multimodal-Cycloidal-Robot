import {
  computeEndEffectorWorldPose,
  computeForwardKinematics,
  type ForwardKinematicsResult,
} from '../kinematics/KinematicsEngine';
import {
  defaultTransmissionModel,
  type ITransmissionModel,
} from '../transmission/TransmissionModel';
import type {
  ArmLinkCylinder,
  ComponentPlacement,
  EndEffectorConfig,
  JointDef,
  JointId,
  ObstacleCubeConfig,
  ObstacleCubeItem,
  ObstacleDetourStrategy,
  ObstacleGeneratorPreset,
  TransmissionDef,
  Vec3,
} from '../types';

export const OBSTACLE_MIN_SIZE_M = 0.02; // 20 mm
export const OBSTACLE_MAX_SIZE_M = 0.35; // 350 mm
export const OBSTACLE_MIN_SAFETY_RADIUS_M = 0.005; // 5 mm
export const OBSTACLE_MAX_SAFETY_RADIUS_M = 0.15; // 150 mm
export const DEFAULT_LINK_CYLINDER_RADIUS_M = 0.022; // 22 mm safety cylinder around each arm link
export const MIN_LINK_CYLINDER_RADIUS_M = 0.005; // 5 mm
export const MAX_LINK_CYLINDER_RADIUS_M = 0.06; // 60 mm
export const OBSTACLE_COORD_MIN_M = -0.6; // -600 mm
export const OBSTACLE_COORD_MAX_M = 0.6; // 600 mm
export const OBSTACLE_CLEARANCE_TOL_M = 0.0005; // 0.5 mm numerical tolerance
export const PLANNER_EXTRA_MARGIN_M = 0.004; // 4 mm geometric planning margin

export const DEFAULT_OBSTACLE_CUBE: ObstacleCubeConfig = {
  id: 'obs_1',
  name: 'Cube 1',
  enabled: true,
  centerWorld: [0.01, -0.18, 0.11], // 10, -180, 110 mm
  sizeM: [0.07, 0.07, 0.07], // 70 x 70 x 70 mm
  safetyRadiusM: 0.035, // 35 mm safety radius
  linkCylinderRadiusM: DEFAULT_LINK_CYLINDER_RADIUS_M,
};

export function createDefaultObstacleItem(
  linkCylinderRadiusM: number = DEFAULT_LINK_CYLINDER_RADIUS_M,
): ObstacleCubeItem {
  return {
    id: 'obs_1',
    name: 'Cube 1',
    enabled: true,
    centerWorld: [...DEFAULT_OBSTACLE_CUBE.centerWorld],
    sizeM: [...DEFAULT_OBSTACLE_CUBE.sizeM],
    safetyRadiusM: DEFAULT_OBSTACLE_CUBE.safetyRadiusM,
    linkCylinderRadiusM: clamp(
      linkCylinderRadiusM,
      MIN_LINK_CYLINDER_RADIUS_M,
      MAX_LINK_CYLINDER_RADIUS_M,
    ),
  };
}

export interface ArmLinkSegment {
  part: string;
  a: Vec3;
  b: Vec3;
}

export interface LinkClearanceEntry {
  part: string;
  clearanceM: number;
  clear: boolean;
}

export interface ArmObstacleClearance {
  clear: boolean;
  tcpClearanceM: number;
  armClearanceM: number;
  worstPart: string;
  worstObstacleName: string | null;
  linkClearances: LinkClearanceEntry[];
}

export interface ObstacleDetourCandidate {
  strategy: ObstacleDetourStrategy;
  points: Vec3[];
}

function clamp(v: number, lo: number, hi: number): number {
  return Math.max(lo, Math.min(hi, v));
}

function lerp3(a: Vec3, b: Vec3, t: number): Vec3 {
  return [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t];
}

function dist3(a: Vec3, b: Vec3): number {
  return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

function vec3Finite(v: unknown): v is Vec3 {
  return (
    Array.isArray(v) &&
    v.length === 3 &&
    Number.isFinite(v[0]) &&
    Number.isFinite(v[1]) &&
    Number.isFinite(v[2])
  );
}

/**
 * Normalizes a single obstacle, obstacle array, or null into a list of enabled obstacles.
 */
export function normalizeObstacleList(
  input: ObstacleCubeConfig | ObstacleCubeConfig[] | null | undefined,
): ObstacleCubeConfig[] {
  if (!input) return [];
  const arr = Array.isArray(input) ? input : [input];
  return arr.filter((o) => o && o.enabled);
}

export function getLinkCylinderRadiusM(obstacle: ObstacleCubeConfig): number {
  const raw =
    typeof obstacle.linkCylinderRadiusM === 'number' &&
    Number.isFinite(obstacle.linkCylinderRadiusM)
      ? obstacle.linkCylinderRadiusM
      : DEFAULT_LINK_CYLINDER_RADIUS_M;
  return clamp(raw, MIN_LINK_CYLINDER_RADIUS_M, MAX_LINK_CYLINDER_RADIUS_M);
}

export function sanitizeObstacleCube(
  patch: Partial<ObstacleCubeConfig> | null | undefined,
  base: ObstacleCubeConfig = DEFAULT_OBSTACLE_CUBE,
): ObstacleCubeConfig {
  const srcCenter = patch && vec3Finite(patch.centerWorld) ? patch.centerWorld : base.centerWorld;
  const srcSize = patch && vec3Finite(patch.sizeM) ? patch.sizeM : base.sizeM;
  const srcRadius =
    patch && typeof patch.safetyRadiusM === 'number' && Number.isFinite(patch.safetyRadiusM)
      ? patch.safetyRadiusM
      : base.safetyRadiusM;
  const srcLinkRadius =
    patch &&
    typeof patch.linkCylinderRadiusM === 'number' &&
    Number.isFinite(patch.linkCylinderRadiusM)
      ? patch.linkCylinderRadiusM
      : (base.linkCylinderRadiusM ?? DEFAULT_LINK_CYLINDER_RADIUS_M);
  const enabled =
    patch && typeof patch.enabled === 'boolean' ? patch.enabled : base.enabled;

  return {
    id: patch?.id ?? base.id,
    name: patch?.name ?? base.name,
    enabled,
    centerWorld: [
      clamp(srcCenter[0], OBSTACLE_COORD_MIN_M, OBSTACLE_COORD_MAX_M),
      clamp(srcCenter[1], OBSTACLE_COORD_MIN_M, OBSTACLE_COORD_MAX_M),
      clamp(srcCenter[2], OBSTACLE_COORD_MIN_M, OBSTACLE_COORD_MAX_M),
    ],
    sizeM: [
      clamp(srcSize[0], OBSTACLE_MIN_SIZE_M, OBSTACLE_MAX_SIZE_M),
      clamp(srcSize[1], OBSTACLE_MIN_SIZE_M, OBSTACLE_MAX_SIZE_M),
      clamp(srcSize[2], OBSTACLE_MIN_SIZE_M, OBSTACLE_MAX_SIZE_M),
    ],
    safetyRadiusM: clamp(srcRadius, OBSTACLE_MIN_SAFETY_RADIUS_M, OBSTACLE_MAX_SAFETY_RADIUS_M),
    linkCylinderRadiusM: clamp(
      srcLinkRadius,
      MIN_LINK_CYLINDER_RADIUS_M,
      MAX_LINK_CYLINDER_RADIUS_M,
    ),
  };
}

/**
 * Exact signed Euclidean distance from a 3D point to the surface of the axis-aligned
 * obstacle cube (negative inside the cube, 0 on the surface, positive outside).
 */
export function signedDistancePointToCube(point: Vec3, obstacle: ObstacleCubeConfig): number {
  const hx = Math.max(obstacle.sizeM[0] * 0.5, 0);
  const hy = Math.max(obstacle.sizeM[1] * 0.5, 0);
  const hz = Math.max(obstacle.sizeM[2] * 0.5, 0);

  const dx = Math.abs(point[0] - obstacle.centerWorld[0]) - hx;
  const dy = Math.abs(point[1] - obstacle.centerWorld[1]) - hy;
  const dz = Math.abs(point[2] - obstacle.centerWorld[2]) - hz;

  const outside = Math.hypot(Math.max(dx, 0), Math.max(dy, 0), Math.max(dz, 0));
  const inside = Math.min(Math.max(dx, dy, dz), 0);
  return outside + inside;
}

/**
 * Pure point clearance relative to the obstacle's safety radius envelope (without link cylinder).
 */
export function pointClearanceFromObstacle(point: Vec3, obstacle: ObstacleCubeConfig): number {
  return signedDistancePointToCube(point, obstacle) - obstacle.safetyRadiusM;
}

/**
 * TCP sphere clearance relative to a single obstacle cube + safety radius + link cylinder radius.
 */
export function tcpCylinderClearanceFromObstacle(
  tcp: Vec3,
  obstacle: ObstacleCubeConfig,
  linkRadiusOverride?: number,
): number {
  const lr =
    linkRadiusOverride !== undefined
      ? clamp(linkRadiusOverride, MIN_LINK_CYLINDER_RADIUS_M, MAX_LINK_CYLINDER_RADIUS_M)
      : getLinkCylinderRadiusM(obstacle);
  return signedDistancePointToCube(tcp, obstacle) - lr - obstacle.safetyRadiusM;
}

/**
 * Minimum TCP sphere clearance across ALL enabled obstacles.
 */
export function tcpCylinderClearanceFromObstacles(
  tcp: Vec3,
  obstaclesInput: ObstacleCubeConfig | ObstacleCubeConfig[] | null | undefined,
  linkRadiusOverride?: number,
): { clearanceM: number; worstObstacle: ObstacleCubeConfig | null } {
  const obstacles = normalizeObstacleList(obstaclesInput);
  if (obstacles.length === 0) return { clearanceM: Infinity, worstObstacle: null };
  let minClr = Infinity;
  let worst: ObstacleCubeConfig | null = null;
  for (const obs of obstacles) {
    const c = tcpCylinderClearanceFromObstacle(tcp, obs, linkRadiusOverride);
    if (c < minClr) {
      minClr = c;
      worst = obs;
    }
  }
  return { clearanceM: minClr, worstObstacle: worst };
}

/**
 * Minimum clearance from a link safety cylinder (capsule [a, b] with radiusM) to the
 * obstacle cube + obstacle safety radius.
 */
export function cylinderClearanceFromObstacle(
  a: Vec3,
  b: Vec3,
  radiusM: number,
  obstacle: ObstacleCubeConfig,
): number {
  return signedDistanceSegmentToCube(a, b, obstacle) - radiusM - obstacle.safetyRadiusM;
}

function segmentAabbIntersection(
  a: Vec3,
  b: Vec3,
  obstacle: ObstacleCubeConfig,
): [number, number] | null {
  let tMin = 0;
  let tMax = 1;
  for (let axis = 0; axis < 3; axis++) {
    const h = Math.max(obstacle.sizeM[axis] * 0.5, 0);
    const minB = obstacle.centerWorld[axis] - h;
    const maxB = obstacle.centerWorld[axis] + h;
    const d = b[axis] - a[axis];
    if (Math.abs(d) < 1e-12) {
      if (a[axis] < minB || a[axis] > maxB) return null;
    } else {
      let t1 = (minB - a[axis]) / d;
      let t2 = (maxB - a[axis]) / d;
      if (t1 > t2) {
        const tmp = t1;
        t1 = t2;
        t2 = tmp;
      }
      tMin = Math.max(tMin, t1);
      tMax = Math.min(tMax, t2);
      if (tMin > tMax) return null;
    }
  }
  return [tMin, tMax];
}

/**
 * Minimum signed Euclidean distance from line segment [a, b] to the obstacle cube surface.
 */
export function signedDistanceSegmentToCube(
  a: Vec3,
  b: Vec3,
  obstacle: ObstacleCubeConfig,
): number {
  const segLen = dist3(a, b);
  if (segLen < 1e-9) {
    return signedDistancePointToCube(a, obstacle);
  }

  const hit = segmentAabbIntersection(a, b, obstacle);
  if (hit !== null) {
    const [t0, t1] = hit;
    let bestT = (t0 + t1) * 0.5;
    let bestD = signedDistancePointToCube(lerp3(a, b, bestT), obstacle);
    const n = 16;
    for (let i = 0; i <= n; i++) {
      const t = t0 + ((t1 - t0) * i) / n;
      const d = signedDistancePointToCube(lerp3(a, b, t), obstacle);
      if (d < bestD) {
        bestD = d;
        bestT = t;
      }
    }
    const span = Math.max((t1 - t0) / n, 1e-6);
    let lo = Math.max(t0, bestT - span);
    let hi = Math.min(t1, bestT + span);
    const invPhi = (Math.sqrt(5) - 1) * 0.5;
    let c = hi - invPhi * (hi - lo);
    let dPt = lo + invPhi * (hi - lo);
    let fc = signedDistancePointToCube(lerp3(a, b, c), obstacle);
    let fd = signedDistancePointToCube(lerp3(a, b, dPt), obstacle);
    for (let i = 0; i < 16; i++) {
      if (fc < fd) {
        hi = dPt;
        dPt = c;
        fd = fc;
        c = hi - invPhi * (hi - lo);
        fc = signedDistancePointToCube(lerp3(a, b, c), obstacle);
      } else {
        lo = c;
        c = dPt;
        fc = fd;
        dPt = lo + invPhi * (hi - lo);
        fd = signedDistancePointToCube(lerp3(a, b, dPt), obstacle);
      }
    }
    return Math.min(bestD, fc, fd);
  }

  let lo = 0;
  let hi = 1;
  const invPhi = (Math.sqrt(5) - 1) * 0.5;
  let c = hi - invPhi * (hi - lo);
  let dPt = lo + invPhi * (hi - lo);
  let fc = signedDistancePointToCube(lerp3(a, b, c), obstacle);
  let fd = signedDistancePointToCube(lerp3(a, b, dPt), obstacle);
  for (let i = 0; i < 20; i++) {
    if (fc < fd) {
      hi = dPt;
      dPt = c;
      fd = fc;
      c = hi - invPhi * (hi - lo);
      fc = signedDistancePointToCube(lerp3(a, b, c), obstacle);
    } else {
      lo = c;
      c = dPt;
      fc = fd;
      dPt = lo + invPhi * (hi - lo);
      fd = signedDistancePointToCube(lerp3(a, b, dPt), obstacle);
    }
  }

  return Math.min(
    signedDistancePointToCube(a, obstacle),
    signedDistancePointToCube(b, obstacle),
    fc,
    fd,
  );
}

export function extractArmSegments(
  placements: Record<string, ComponentPlacement>,
  fk: ForwardKinematicsResult,
  endEffector: EndEffectorConfig,
): { tcp: Vec3 | null; segments: ArmLinkSegment[] } {
  const tcpPose = computeEndEffectorWorldPose(placements, fk.effectiveLocalTransforms, endEffector);
  const tcp: Vec3 | null = tcpPose
    ? [tcpPose.position[0], tcpPose.position[1], tcpPose.position[2]]
    : null;

  const origins: Partial<Record<JointId, Vec3>> = {};
  for (const ax of fk.jointWorldAxes) {
    origins[ax.jointId] = ax.originWorld;
  }

  const orderedNodes: Array<{ id: string; pos: Vec3 }> = [];
  if (origins.J2) orderedNodes.push({ id: 'J2', pos: origins.J2 });
  if (origins.J3) orderedNodes.push({ id: 'J3', pos: origins.J3 });
  if (origins.J4) orderedNodes.push({ id: 'J4', pos: origins.J4 });
  if (tcp) orderedNodes.push({ id: 'TCP', pos: tcp });

  const segments: ArmLinkSegment[] = [];
  for (let i = 0; i < orderedNodes.length - 1; i++) {
    const a = orderedNodes[i];
    const b = orderedNodes[i + 1];
    if (dist3(a.pos, b.pos) < 1e-4) continue;
    let part = `${a.id}->${b.id}`;
    if (a.id === 'J2' && b.id === 'J3') part = 'upper_arm';
    else if (a.id === 'J3' && b.id === 'J4') part = 'forearm';
    else if (a.id === 'J4' && b.id === 'TCP') part = 'wrist';
    segments.push({ part, a: a.pos, b: b.pos });
  }

  return { tcp, segments };
}

export function extractArmCylinders(
  placements: Record<string, ComponentPlacement>,
  fk: ForwardKinematicsResult,
  endEffector: EndEffectorConfig,
  linkRadiusM: number,
): { tcp: Vec3 | null; cylinders: ArmLinkCylinder[] } {
  const { tcp, segments } = extractArmSegments(placements, fk, endEffector);
  const r = clamp(linkRadiusM, MIN_LINK_CYLINDER_RADIUS_M, MAX_LINK_CYLINDER_RADIUS_M);
  return {
    tcp,
    cylinders: segments.map((s) => ({
      part: s.part,
      a: s.a,
      b: s.b,
      radiusM: r,
    })),
  };
}

/**
 * Evaluates full-arm cylindrical clearance against EVERY enabled obstacle.
 */
export function assessArmClearanceAgainstObstacles(
  placements: Record<string, ComponentPlacement>,
  joints: Record<JointId, JointDef>,
  transmissions: Record<string, TransmissionDef>,
  endEffector: EndEffectorConfig,
  obstaclesInput: ObstacleCubeConfig | ObstacleCubeConfig[] | null | undefined,
  linkRadiusOverride?: number,
  model: ITransmissionModel = defaultTransmissionModel,
): ArmObstacleClearance {
  const fk = computeForwardKinematics(placements, joints, transmissions, model);
  return assessArmClearanceAgainstObstaclesFromFk(
    placements,
    fk,
    endEffector,
    obstaclesInput,
    linkRadiusOverride,
  );
}

export function assessArmClearanceAgainstObstaclesFromFk(
  placements: Record<string, ComponentPlacement>,
  fk: ForwardKinematicsResult,
  endEffector: EndEffectorConfig,
  obstaclesInput: ObstacleCubeConfig | ObstacleCubeConfig[] | null | undefined,
  linkRadiusOverride?: number,
): ArmObstacleClearance {
  const obstacles = normalizeObstacleList(obstaclesInput);
  if (obstacles.length === 0) {
    return {
      clear: true,
      tcpClearanceM: Infinity,
      armClearanceM: Infinity,
      worstPart: 'TCP',
      worstObstacleName: null,
      linkClearances: [],
    };
  }

  const linkRadiusM =
    linkRadiusOverride !== undefined
      ? clamp(linkRadiusOverride, MIN_LINK_CYLINDER_RADIUS_M, MAX_LINK_CYLINDER_RADIUS_M)
      : getLinkCylinderRadiusM(obstacles[0]);

  const { tcp, cylinders } = extractArmCylinders(placements, fk, endEffector, linkRadiusM);

  let tcpClearanceM = Infinity;
  let armClearanceM = Infinity;
  let worstPart = 'TCP';
  let worstObstacleName: string | null = null;

  if (tcp) {
    const tc = tcpCylinderClearanceFromObstacles(tcp, obstacles, linkRadiusM);
    tcpClearanceM = tc.clearanceM;
    if (tc.clearanceM < armClearanceM) {
      armClearanceM = tc.clearanceM;
      worstPart = 'TCP';
      worstObstacleName = tc.worstObstacle?.name ?? tc.worstObstacle?.id ?? 'obstacle';
    }
  }

  const linkClearances: LinkClearanceEntry[] = [];
  for (const cyl of cylinders) {
    let minLinkClr = Infinity;
    let linkWorstName: string | null = null;
    for (const obs of obstacles) {
      const c = cylinderClearanceFromObstacle(cyl.a, cyl.b, cyl.radiusM, obs);
      if (c < minLinkClr) {
        minLinkClr = c;
        linkWorstName = obs.name ?? obs.id ?? 'obstacle';
      }
    }
    linkClearances.push({
      part: cyl.part,
      clearanceM: minLinkClr,
      clear: minLinkClr >= -OBSTACLE_CLEARANCE_TOL_M,
    });
    if (minLinkClr < armClearanceM) {
      armClearanceM = minLinkClr;
      worstPart = cyl.part;
      worstObstacleName = linkWorstName;
    }
  }

  if (!Number.isFinite(armClearanceM)) armClearanceM = 0;

  return {
    clear: armClearanceM >= -OBSTACLE_CLEARANCE_TOL_M,
    tcpClearanceM: Number.isFinite(tcpClearanceM) ? tcpClearanceM : armClearanceM,
    armClearanceM,
    worstPart,
    worstObstacleName,
    linkClearances,
  };
}

export function assessArmObstacleClearance(
  placements: Record<string, ComponentPlacement>,
  joints: Record<JointId, JointDef>,
  transmissions: Record<string, TransmissionDef>,
  endEffector: EndEffectorConfig,
  obstacle: ObstacleCubeConfig,
  model: ITransmissionModel = defaultTransmissionModel,
): ArmObstacleClearance {
  return assessArmClearanceAgainstObstacles(
    placements,
    joints,
    transmissions,
    endEffector,
    obstacle,
    undefined,
    model,
  );
}

export function assessArmObstacleClearanceFromFk(
  placements: Record<string, ComponentPlacement>,
  fk: ForwardKinematicsResult,
  endEffector: EndEffectorConfig,
  obstacle: ObstacleCubeConfig,
): ArmObstacleClearance {
  return assessArmClearanceAgainstObstaclesFromFk(placements, fk, endEffector, obstacle);
}

/**
 * Clamped cubic B-spline evaluator (Cox-de Boor recursion) interpolating endpoints exactly
 * while producing C² smooth multi-turn curves.
 */
export function sampleClampedCubicBSpline(controlPts: Vec3[], spacingM = 0.008): Vec3[] {
  const n = controlPts.length;
  if (n <= 2) return controlPts.map((p) => [p[0], p[1], p[2]]);

  const p = Math.min(3, n - 1);
  const m = n + p + 1;
  const knots: number[] = new Array(m).fill(0);
  const internalCount = n - p;
  for (let i = 0; i <= p; i++) knots[i] = 0;
  for (let i = 1; i < internalCount; i++) {
    knots[p + i] = i / internalCount;
  }
  for (let i = n; i < m; i++) knots[i] = 1;

  const evalBasis = (i: number, deg: number, u: number): number => {
    if (deg === 0) {
      if (u === 1) return i === n - 1 ? 1 : 0;
      return u >= knots[i] && u < knots[i + 1] ? 1 : 0;
    }
    const d1 = knots[i + deg] - knots[i];
    const d2 = knots[i + deg + 1] - knots[i + 1];
    let sum = 0;
    if (d1 > 1e-12) sum += ((u - knots[i]) / d1) * evalBasis(i, deg - 1, u);
    if (d2 > 1e-12) sum += ((knots[i + deg + 1] - u) / d2) * evalBasis(i + 1, deg - 1, u);
    return sum;
  };

  const evalPoint = (u: number): Vec3 => {
    let x = 0;
    let y = 0;
    let z = 0;
    for (let i = 0; i < n; i++) {
      const b = evalBasis(i, p, u);
      if (b === 0) continue;
      x += b * controlPts[i][0];
      y += b * controlPts[i][1];
      z += b * controlPts[i][2];
    }
    return [x, y, z];
  };

  let estLen = 0;
  for (let i = 0; i < n - 1; i++) estLen += dist3(controlPts[i], controlPts[i + 1]);
  const numSteps = Math.max(20, Math.min(92, Math.ceil(estLen / spacingM)));
  const out: Vec3[] = [[controlPts[0][0], controlPts[0][1], controlPts[0][2]]];
  for (let k = 1; k < numSteps; k++) {
    out.push(evalPoint(k / numSteps));
  }
  const last = controlPts[n - 1];
  out.push([last[0], last[1], last[2]]);
  return out;
}

function evalCubicBezier(p0: Vec3, p1: Vec3, p2: Vec3, p3: Vec3, u: number): Vec3 {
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
}

function sampleCubicBezier(p0: Vec3, p1: Vec3, p2: Vec3, p3: Vec3, spacingM = 0.008): Vec3[] {
  let len = 0;
  let prev = p0;
  for (let i = 1; i <= 16; i++) {
    const pt = evalCubicBezier(p0, p1, p2, p3, i / 16);
    len += dist3(prev, pt);
    prev = pt;
  }
  const numSteps = Math.max(18, Math.min(72, Math.ceil(len / spacingM)));
  const pts: Vec3[] = [p0];
  for (let k = 1; k < numSteps; k++) {
    pts.push(evalCubicBezier(p0, p1, p2, p3, k / numSteps));
  }
  pts.push(p3);
  return pts;
}

function isPolylineClearOfObstacles(points: Vec3[], obstacles: ObstacleCubeConfig[]): boolean {
  for (let i = 0; i < points.length; i++) {
    if (tcpCylinderClearanceFromObstacles(points[i], obstacles).clearanceM < -OBSTACLE_CLEARANCE_TOL_M) {
      return false;
    }
  }
  return true;
}

function computeChordBasisXY(
  start: Vec3,
  target: Vec3,
  refObs: ObstacleCubeConfig,
): { ux: number; uy: number; nx: number; ny: number; outerSign: 1 | -1 } {
  let vx = target[0] - start[0];
  let vy = target[1] - start[1];
  let len = Math.hypot(vx, vy);
  if (len < 1e-4) {
    vx = -refObs.centerWorld[1];
    vy = refObs.centerWorld[0];
    len = Math.hypot(vx, vy);
    if (len < 1e-4) {
      vx = 1;
      vy = 0;
      len = 1;
    }
  }
  const ux = vx / len;
  const uy = vy / len;
  const nx = -uy;
  const ny = ux;

  const midX = (start[0] + target[0]) * 0.5;
  const midY = (start[1] + target[1]) * 0.5;
  const dPlus = Math.hypot(midX + nx * 0.1, midY + ny * 0.1);
  const dMinus = Math.hypot(midX - nx * 0.1, midY - ny * 0.1);
  const outerSign: 1 | -1 = dPlus >= dMinus ? 1 : -1;
  return { ux, uy, nx, ny, outerSign };
}

function obsTotalPad(obs: ObstacleCubeConfig, marginM: number): number {
  return obs.safetyRadiusM + getLinkCylinderRadiusM(obs) + marginM;
}

function requiredLatOffsetForObs(
  start: Vec3,
  obs: ObstacleCubeConfig,
  nx: number,
  ny: number,
  sign: 1 | -1,
  marginM: number,
): number {
  const pad = obsTotalPad(obs, marginM);
  const effHx = obs.sizeM[0] * 0.5 + pad;
  const effHy = obs.sizeM[1] * 0.5 + pad;
  const sNx = nx * sign;
  const sNy = ny * sign;
  const boxProj = Math.abs(sNx) * effHx + Math.abs(sNy) * effHy;
  const cProj = (obs.centerWorld[0] - start[0]) * sNx + (obs.centerWorld[1] - start[1]) * sNy;
  return cProj + boxProj;
}

type EscapeBias = 'up' | 'outer' | 'plus_n' | 'minus_n';

function pushPointOutOfObstacles(
  pt: Vec3,
  obstacles: ObstacleCubeConfig[],
  marginM: number,
  bias: EscapeBias,
  outerNormal: [number, number],
  normal: [number, number],
): Vec3 {
  let cur: Vec3 = [pt[0], pt[1], pt[2]];
  for (const obs of obstacles) {
    const pad = obsTotalPad(obs, marginM);
    const effHx = obs.sizeM[0] * 0.5 + pad;
    const effHy = obs.sizeM[1] * 0.5 + pad;
    const effHz = obs.sizeM[2] * 0.5 + pad;
    const rx = cur[0] - obs.centerWorld[0];
    const ry = cur[1] - obs.centerWorld[1];
    const rz = cur[2] - obs.centerWorld[2];
    if (effHx - Math.abs(rx) <= 0 || effHy - Math.abs(ry) <= 0 || effHz - Math.abs(rz) <= 0) {
      continue;
    }
    const push = 0.002;
    if (bias === 'up') {
      cur = [cur[0], cur[1], obs.centerWorld[2] + effHz + push];
    } else if (bias === 'outer') {
      const step = Math.max(effHx, effHy) + push;
      const dot = rx * outerNormal[0] + ry * outerNormal[1];
      const needed = Math.max(0.01, step - dot);
      cur = [cur[0] + outerNormal[0] * needed, cur[1] + outerNormal[1] * needed, cur[2]];
    } else {
      const sgn = bias === 'plus_n' ? 1 : -1;
      const dirX = normal[0] * sgn;
      const dirY = normal[1] * sgn;
      const boxProj = Math.abs(dirX) * effHx + Math.abs(dirY) * effHy;
      const curProj = rx * dirX + ry * dirY;
      const needed = Math.max(0.01, boxProj + push - curProj);
      cur = [cur[0] + dirX * needed, cur[1] + dirY * needed, cur[2]];
    }
  }
  return cur;
}

/**
 * Generates crisp multi-turn road-overtake and multi-cube slalom S-bend paths
 * smoothed with clamped cubic B-splines and pre-filtered against ALL enabled obstacles.
 */
export function generateRoadOvertakeCurves(
  start: Vec3,
  target: Vec3,
  obstaclesInput: ObstacleCubeConfig | ObstacleCubeConfig[] | null | undefined,
  liftHeightM: number,
  marginM: number = PLANNER_EXTRA_MARGIN_M,
): ObstacleDetourCandidate[] {
  const obstacles = normalizeObstacleList(obstaclesInput);
  if (obstacles.length === 0) return [];
  const xyLen = Math.hypot(target[0] - start[0], target[1] - start[1]);
  if (xyLen < 0.04) return [];

  const { ux, uy, nx, ny, outerSign } = computeChordBasisXY(start, target, obstacles[0]);
  const outerNx = nx * outerSign;
  const outerNy = ny * outerSign;
  const baseZ = Math.max(start[2], target[2]);
  const leadDist = clamp(0.045, 0.025, 0.35 * xyLen);
  const bsplineBoost = 1.22;

  // Measure each obstacle along the road chord (s)
  const projected = obstacles.map((obs) => {
    const pad = obsTotalPad(obs, marginM);
    const effHx = obs.sizeM[0] * 0.5 + pad;
    const effHy = obs.sizeM[1] * 0.5 + pad;
    const effHz = obs.sizeM[2] * 0.5 + pad;
    const sC = (obs.centerWorld[0] - start[0]) * ux + (obs.centerWorld[1] - start[1]) * uy;
    const hU = Math.abs(ux) * effHx + Math.abs(uy) * effHy;
    const zTop = obs.centerWorld[2] + effHz;
    const latOuter = requiredLatOffsetForObs(start, obs, nx, ny, outerSign, marginM);
    const latInner = requiredLatOffsetForObs(start, obs, nx, ny, (outerSign === 1 ? -1 : 1) as 1 | -1, marginM);
    return {
      obs,
      sC,
      sEnter: sC - hU,
      sExit: sC + hU,
      zTop,
      latOuter,
      latInner,
      cLat: (obs.centerWorld[0] - start[0]) * nx + (obs.centerWorld[1] - start[1]) * ny,
    };
  });

  const relevant = projected
    .filter((p) => p.sExit >= -0.02 && p.sEnter <= xyLen + 0.02)
    .sort((a, b) => a.sC - b.sC);
  const activeSet = relevant.length > 0 ? relevant : projected;

  const clusterEnter = Math.max(0, Math.min(...activeSet.map((p) => p.sEnter)));
  const clusterExit = Math.min(xyLen, Math.max(...activeSet.map((p) => p.sExit)));
  const maxZTop = Math.max(...activeSet.map((p) => p.zTop));
  const maxLatOuter = Math.max(0.03, ...activeSet.map((p) => p.latOuter));
  const maxLatInner = Math.max(0.03, ...activeSet.map((p) => p.latInner));

  const laneAt = (s: number, latOffset: number, sNx: number, sNy: number, z: number): Vec3 => {
    const t = clamp(s / xyLen, 0, 1);
    const zBase = start[2] + (target[2] - start[2]) * t;
    return [
      start[0] + ux * s + sNx * latOffset,
      start[1] + uy * s + sNy * latOffset,
      Math.max(zBase, z),
    ];
  };

  const candidates: ObstacleDetourCandidate[] = [];
  const tryAdd = (strategy: ObstacleDetourStrategy, controlPts: Vec3[]) => {
    const pts = sampleClampedCubicBSpline(controlPts, 0.008);
    if (pts.length >= 2 && isPolylineClearOfObstacles(pts, obstacles)) {
      candidates.push({ strategy, points: pts });
    }
  };

  const sPre = Math.max(0, clusterEnter - leadDist);
  const sPassStart = Math.max(0, clusterEnter - 0.01);
  const sPassEnd = Math.min(xyLen, clusterExit + 0.01);
  const sPost = Math.min(xyLen, clusterExit + leadDist);

  // 1 & 2. Clustered Outer & Inner Road-Overtake S-Bends
  const sides: Array<{ sign: 1 | -1; reqLat: number; strategy: ObstacleDetourStrategy }> = [
    { sign: outerSign, reqLat: maxLatOuter, strategy: 'overtake_outer' },
    { sign: (outerSign === 1 ? -1 : 1) as 1 | -1, reqLat: maxLatInner, strategy: 'overtake_side' },
  ];
  const extras = [0.006, 0.028, 0.055];
  const laneHeights = [baseZ + 0.35 * liftHeightM, baseZ + 0.75 * liftHeightM];

  for (const { sign, reqLat, strategy } of sides) {
    const sNx = nx * sign;
    const sNy = ny * sign;
    for (const extra of extras) {
      const lat = (reqLat + extra) * bsplineBoost;
      for (const zH of laneHeights) {
        const ctrl: Vec3[] = [start];
        if (sPre > 0.018 && sPre < sPassStart - 0.005) ctrl.push(laneAt(sPre, 0, sNx, sNy, zH));
        ctrl.push(laneAt(sPassStart > 0.01 && sPassStart < xyLen - 0.01 ? sPassStart : xyLen * 0.33, lat, sNx, sNy, zH));
        ctrl.push(laneAt(sPassEnd > sPassStart + 0.01 && sPassEnd < xyLen - 0.01 ? sPassEnd : xyLen * 0.67, lat, sNx, sNy, zH));
        if (sPost < xyLen - 0.018 && sPost > sPassEnd + 0.005) ctrl.push(laneAt(sPost, 0, sNx, sNy, zH));
        ctrl.push(target);
        tryAdd(strategy, ctrl);
      }
    }
  }

  // 3. Multi-Cube Slalom S-Bend (weave past each obstacle sequentially on its easier side)
  if (relevant.length >= 2) {
    for (const flipPattern of [false, true]) {
      for (const extra of [0.01, 0.032]) {
        const ctrl: Vec3[] = [start];
        for (let i = 0; i < relevant.length; i++) {
          const item = relevant[i];
          const preferPlus = flipPattern ? i % 2 === 1 : item.cLat <= 0;
          const sign: 1 | -1 = preferPlus ? 1 : -1;
          const sNx = nx * sign;
          const sNy = ny * sign;
          const req = sign === outerSign ? item.latOuter : item.latInner;
          const lat = (Math.max(0.025, req) + extra) * bsplineBoost;
          const sMid = clamp(item.sC, 0.02, xyLen - 0.02);
          ctrl.push(laneAt(sMid, lat, sNx, sNy, baseZ + 0.45 * liftHeightM));
        }
        ctrl.push(target);
        tryAdd('slalom_overtake', ctrl);
      }
    }
  }

  // 4. Over-Roof Road-Overtake
  for (const extraZ of [0.008, 0.032, 0.065]) {
    const cruiseZ = Math.max(maxZTop + extraZ + 0.012, baseZ + liftHeightM);
    const ctrl: Vec3[] = [start];
    if (sPre > 0.018 && sPre < sPassStart - 0.005) ctrl.push(laneAt(sPre, 0, outerNx, outerNy, start[2]));
    ctrl.push(laneAt(Math.max(0.01, sPassStart), 0, outerNx, outerNy, cruiseZ));
    ctrl.push(laneAt(Math.min(xyLen - 0.01, sPassEnd), 0, outerNx, outerNy, cruiseZ));
    if (sPost < xyLen - 0.018 && sPost > sPassEnd + 0.005) ctrl.push(laneAt(sPost, 0, outerNx, outerNy, target[2]));
    ctrl.push(target);
    tryAdd('overtake_over', ctrl);
  }

  // 5. Diagonal Road-Overtake
  for (const diagFrac of [0.55, 0.85]) {
    const avgCz = activeSet.reduce((s, p) => s + p.obs.centerWorld[2], 0) / activeSet.length;
    const cruiseZ = Math.max(baseZ + liftHeightM, avgCz + (maxZTop - avgCz) * diagFrac);
    const lat = (maxLatOuter * 0.85 + 0.012) * bsplineBoost;
    const ctrl: Vec3[] = [start];
    if (sPre > 0.018 && sPre < sPassStart - 0.005) ctrl.push(laneAt(sPre, 0, outerNx, outerNy, baseZ + 0.25 * liftHeightM));
    ctrl.push(laneAt(Math.max(0.01, sPassStart), lat, outerNx, outerNy, cruiseZ));
    ctrl.push(laneAt(Math.min(xyLen - 0.01, sPassEnd), lat, outerNx, outerNy, cruiseZ));
    if (sPost < xyLen - 0.018 && sPost > sPassEnd + 0.005) ctrl.push(laneAt(sPost, 0, outerNx, outerNy, baseZ + 0.25 * liftHeightM));
    ctrl.push(target);
    tryAdd('overtake_diag', ctrl);
  }

  return candidates;
}

/**
 * Generates smooth fallback curves (single-arch Beziers and iterative multi-obstacle
 * potential-push + Laplacian smoothing).
 */
export function generateObstacleFallbackCurves(
  start: Vec3,
  target: Vec3,
  obstaclesInput: ObstacleCubeConfig | ObstacleCubeConfig[] | null | undefined,
  liftHeightM: number,
  marginM: number = PLANNER_EXTRA_MARGIN_M,
): ObstacleDetourCandidate[] {
  const obstacles = normalizeObstacleList(obstaclesInput);
  if (obstacles.length === 0) return [];

  const maxZTop = Math.max(
    ...obstacles.map((o) => o.centerWorld[2] + o.sizeM[2] * 0.5 + obsTotalPad(o, marginM)),
  );
  const baseZ = Math.max(start[2], target[2]);
  const zAvg = (start[2] + target[2]) * 0.5;
  const { nx, ny, outerSign } = computeChordBasisXY(start, target, obstacles[0]);
  const outerNx = nx * outerSign;
  const outerNy = ny * outerSign;

  const candidates: ObstacleDetourCandidate[] = [];
  const tryAdd = (strategy: ObstacleDetourStrategy, pts: Vec3[]) => {
    if (pts.length >= 2 && isPolylineClearOfObstacles(pts, obstacles)) {
      candidates.push({ strategy, points: pts });
    }
  };

  for (const extraZ of [0.008, 0.035, 0.075, 0.12]) {
    const desiredApex = Math.max(maxZTop + extraZ, baseZ + liftHeightM);
    const zCtrl = (desiredApex - 0.25 * zAvg) / 0.75;
    tryAdd('arch_over', sampleCubicBezier(start, [start[0], start[1], zCtrl], [target[0], target[1], zCtrl], target));
    tryAdd(
      'arch_over',
      sampleCubicBezier(
        start,
        [start[0] + outerNx * 0.035, start[1] + outerNy * 0.035, zCtrl],
        [target[0] + outerNx * 0.035, target[1] + outerNy * 0.035, zCtrl],
        target,
      ),
    );
  }

  const biases: EscapeBias[] = ['up', 'outer', 'plus_n', 'minus_n'];
  const nPts = 30;
  for (const bias of biases) {
    const pts: Vec3[] = [];
    for (let i = 0; i < nPts; i++) {
      const t = i / (nPts - 1);
      const b = lerp3(start, target, t);
      pts.push([b[0], b[1], b[2] + Math.sin(t * Math.PI) * liftHeightM * 0.65]);
    }
    for (let iter = 0; iter < 30; iter++) {
      for (let i = 1; i < nPts - 1; i++) {
        pts[i] = pushPointOutOfObstacles(pts[i], obstacles, marginM, bias, [outerNx, outerNy], [nx, ny]);
      }
      const sm: Vec3[] = [pts[0]];
      for (let i = 1; i < nPts - 1; i++) {
        sm.push([
          0.25 * pts[i - 1][0] + 0.5 * pts[i][0] + 0.25 * pts[i + 1][0],
          0.25 * pts[i - 1][1] + 0.5 * pts[i][1] + 0.25 * pts[i + 1][1],
          0.25 * pts[i - 1][2] + 0.5 * pts[i][2] + 0.25 * pts[i + 1][2],
        ]);
      }
      sm.push(pts[nPts - 1]);
      for (let i = 0; i < nPts; i++) pts[i] = sm[i];
    }
    for (let i = 1; i < nPts - 1; i++) {
      pts[i] = pushPointOutOfObstacles(pts[i], obstacles, marginM, bias, [outerNx, outerNy], [nx, ny]);
    }
    tryAdd('potential_push', pts);
  }

  return candidates;
}

export function generateObstacleDetourCurves(
  start: Vec3,
  target: Vec3,
  obstaclesInput: ObstacleCubeConfig | ObstacleCubeConfig[] | null | undefined,
  liftHeightM: number,
  marginM: number = PLANNER_EXTRA_MARGIN_M,
): ObstacleDetourCandidate[] {
  return [
    ...generateRoadOvertakeCurves(start, target, obstaclesInput, liftHeightM, marginM),
    ...generateObstacleFallbackCurves(start, target, obstaclesInput, liftHeightM, marginM),
  ];
}

export function generateJointViaCandidates(
  start: Vec3,
  target: Vec3,
  obstaclesInput: ObstacleCubeConfig | ObstacleCubeConfig[] | null | undefined,
  liftHeightM: number,
  marginM: number = PLANNER_EXTRA_MARGIN_M,
): Vec3[] {
  const obstacles = normalizeObstacleList(obstaclesInput);
  if (obstacles.length === 0) return [];
  const zTop = Math.max(
    ...obstacles.map((o) => o.centerWorld[2] + o.sizeM[2] * 0.5 + obsTotalPad(o, marginM)),
  );
  const baseZ = Math.max(start[2], target[2]);
  const midX = (start[0] + target[0]) * 0.5;
  const midY = (start[1] + target[1]) * 0.5;
  const { nx, ny, outerSign } = computeChordBasisXY(start, target, obstacles[0]);
  const innerSign: 1 | -1 = outerSign === 1 ? -1 : 1;
  const maxOuter = Math.max(...obstacles.map((o) => requiredLatOffsetForObs(start, o, nx, ny, outerSign, marginM))) + 0.025;
  const maxInner = Math.max(...obstacles.map((o) => requiredLatOffsetForObs(start, o, nx, ny, innerSign, marginM))) + 0.025;

  const raw: Vec3[] = [
    [midX, midY, Math.max(zTop + 0.03, baseZ + liftHeightM)],
    [midX + nx * outerSign * maxOuter, midY + ny * outerSign * maxOuter, baseZ + 0.5 * liftHeightM],
    [midX + nx * outerSign * maxOuter, midY + ny * outerSign * maxOuter, baseZ + liftHeightM],
    [midX + nx * innerSign * maxInner, midY + ny * innerSign * maxInner, baseZ + 0.5 * liftHeightM],
    [midX + nx * outerSign * maxOuter * 0.75, midY + ny * outerSign * maxOuter * 0.75, zTop + 0.02],
    [start[0], start[1], Math.max(zTop + 0.02, start[2] + liftHeightM)],
    [target[0], target[1], Math.max(zTop + 0.02, target[2] + liftHeightM)],
  ];
  return raw.filter((pt) => tcpCylinderClearanceFromObstacles(pt, obstacles).clearanceM >= 0);
}

// =========================================================================
// Smart Multi-Cube Obstacle Generator & Presets
// =========================================================================

function makeSeededRng(seed: number): () => number {
  let s = (seed | 0) || 0x13579bdf;
  return () => {
    s ^= s << 13;
    s ^= s >>> 17;
    s ^= s << 5;
    return (s >>> 0) / 4294967296;
  };
}

function getNextCubeIdAndName(existing: ObstacleCubeItem[]): { id: string; name: string } {
  const usedIds = new Set(existing.map((o) => o.id));
  const usedNums = new Set<number>();
  for (const o of existing) {
    const m = /^Cube (\d+)$/.exec(o.name.trim());
    if (m) usedNums.add(Number(m[1]));
  }
  let num = 1;
  while (usedNums.has(num)) num++;
  let idNum = existing.length + 1;
  while (usedIds.has(`obs_${idNum}`)) idNum++;
  return { id: `obs_${idNum}`, name: `Cube ${num}` };
}

function isCandidateCubeClear(
  candidate: ObstacleCubeConfig,
  existing: ObstacleCubeItem[],
  pickWorld: Vec3,
  placeWorld: Vec3,
  armCylinders?: ArmLinkCylinder[],
): boolean {
  if (tcpCylinderClearanceFromObstacle(pickWorld, candidate) < 0.015) return false;
  if (tcpCylinderClearanceFromObstacle(placeWorld, candidate) < 0.015) return false;
  // Avoid overlapping base center directly
  if (Math.hypot(candidate.centerWorld[0], candidate.centerWorld[1]) < 0.09) return false;
  // Avoid overlapping existing cubes (20 mm surface gap)
  for (const ex of existing) {
    const dx = Math.abs(candidate.centerWorld[0] - ex.centerWorld[0]) - (candidate.sizeM[0] + ex.sizeM[0]) * 0.5;
    const dy = Math.abs(candidate.centerWorld[1] - ex.centerWorld[1]) - (candidate.sizeM[1] + ex.sizeM[1]) * 0.5;
    const dz = Math.abs(candidate.centerWorld[2] - ex.centerWorld[2]) - (candidate.sizeM[2] + ex.sizeM[2]) * 0.5;
    if (dx < 0.02 && dy < 0.02 && dz < 0.02) return false;
  }
  if (armCylinders) {
    for (const cyl of armCylinders) {
      if (cylinderClearanceFromObstacle(cyl.a, cyl.b, cyl.radiusM, candidate) < 0.005) {
        return false;
      }
    }
  }
  return true;
}

export function createSmartObstacleCube(params: {
  existing: ObstacleCubeItem[];
  pickWorld: Vec3;
  placeWorld: Vec3;
  linkCylinderRadiusM: number;
  armCylinders?: ArmLinkCylinder[];
  patch?: Partial<ObstacleCubeConfig>;
  seed?: number;
}): ObstacleCubeItem {
  const { existing, pickWorld, placeWorld, linkCylinderRadiusM, armCylinders, patch, seed } = params;
  const { id, name } = getNextCubeIdAndName(existing);
  const baseSize: Vec3 = patch?.sizeM
    ? [...patch.sizeM]
    : [0.055, 0.055, 0.065];
  const baseRad = patch?.safetyRadiusM ?? 0.025;

  if (patch?.centerWorld) {
    const san = sanitizeObstacleCube(
      { ...patch, id, name, sizeM: baseSize, safetyRadiusM: baseRad, linkCylinderRadiusM },
      { ...DEFAULT_OBSTACLE_CUBE, id, name, linkCylinderRadiusM },
    );
    return { ...san, id, name };
  }

  // Deterministic candidate spots along/around Pick <-> Place
  const midX = (pickWorld[0] + placeWorld[0]) * 0.5;
  const midY = (pickWorld[1] + placeWorld[1]) * 0.5;
  const presets: Vec3[] = [
    [midX, midY, 0.11],
    [midX + 0.07, midY - 0.06, 0.11],
    [midX - 0.07, midY + 0.06, 0.11],
    [midX - 0.08, midY - 0.07, 0.11],
    [midX + 0.08, midY + 0.05, 0.12],
    [midX, midY - 0.12, 0.11],
    [midX + 0.12, midY - 0.11, 0.12],
    [midX - 0.12, midY - 0.11, 0.12],
    [midX, midY - 0.04, 0.19],
  ];

  for (const pos of presets) {
    const cand: ObstacleCubeItem = {
      id,
      name,
      enabled: true,
      centerWorld: pos,
      sizeM: baseSize,
      safetyRadiusM: baseRad,
      linkCylinderRadiusM,
    };
    if (isCandidateCubeClear(cand, existing, pickWorld, placeWorld, armCylinders)) {
      return cand;
    }
  }

  const rng = makeSeededRng((seed ?? existing.length * 7919 + 42) | 0);
  for (let i = 0; i < 60; i++) {
    const cand: ObstacleCubeItem = {
      id,
      name,
      enabled: true,
      centerWorld: [
        midX + (rng() - 0.5) * 0.34,
        midY + (rng() - 0.5) * 0.24,
        0.075 + rng() * 0.12,
      ],
      sizeM: baseSize,
      safetyRadiusM: baseRad,
      linkCylinderRadiusM,
    };
    if (isCandidateCubeClear(cand, existing, pickWorld, placeWorld, armCylinders)) {
      return cand;
    }
  }

  // Safe non-zero fallback
  return {
    id,
    name,
    enabled: true,
    centerWorld: [midX + 0.06 * ((existing.length % 3) - 1), midY - 0.11, 0.11],
    sizeM: baseSize,
    safetyRadiusM: baseRad,
    linkCylinderRadiusM,
  };
}

export function generateObstaclePresetCubes(
  preset: ObstacleGeneratorPreset,
  params: {
    pickWorld: Vec3;
    placeWorld: Vec3;
    linkCylinderRadiusM: number;
    armCylinders?: ArmLinkCylinder[];
    seed?: number;
  },
): ObstacleCubeItem[] {
  const { pickWorld, placeWorld, linkCylinderRadiusM, armCylinders, seed = 1 } = params;
  const midX = (pickWorld[0] + placeWorld[0]) * 0.5;
  const midY = (pickWorld[1] + placeWorld[1]) * 0.5;
  const dx = placeWorld[0] - pickWorld[0];
  const dy = placeWorld[1] - pickWorld[1];
  const len = Math.max(Math.hypot(dx, dy), 0.1);
  const ux = dx / len;
  const uy = dy / len;
  const nx = -uy;
  const ny = ux;

  const mk = (idx: number, pos: Vec3, sizeM: Vec3, safetyRadiusM: number): ObstacleCubeItem => ({
    id: `obs_${idx}`,
    name: `Cube ${idx}`,
    enabled: true,
    centerWorld: [
      clamp(pos[0], OBSTACLE_COORD_MIN_M, OBSTACLE_COORD_MAX_M),
      clamp(pos[1], OBSTACLE_COORD_MIN_M, OBSTACLE_COORD_MAX_M),
      clamp(pos[2], 0.05, 0.35),
    ],
    sizeM,
    safetyRadiusM,
    linkCylinderRadiusM,
  });

  if (preset === 'slalom') {
    return [
      mk(1, [midX - ux * 0.075 + nx * 0.035, midY - uy * 0.075 + ny * 0.035, 0.095], [0.05, 0.05, 0.08], 0.022),
      mk(2, [midX + ux * 0.075 - nx * 0.035, midY + uy * 0.075 - ny * 0.035, 0.095], [0.05, 0.05, 0.08], 0.022),
    ];
  }

  const dPlus = Math.hypot(midX + nx * 0.1, midY + ny * 0.1);
  const dMinus = Math.hypot(midX - nx * 0.1, midY - ny * 0.1);
  const outerSign = dPlus >= dMinus ? 1 : -1;
  const oNx = nx * outerSign;
  const oNy = ny * outerSign;

  if (preset === 'gate') {
    return [
      mk(1, [midX + oNx * 0.115, midY + oNy * 0.115, 0.1], [0.045, 0.045, 0.1], 0.018),
      mk(2, [midX - oNx * 0.04, midY - oNy * 0.04, 0.1], [0.045, 0.045, 0.1], 0.018),
    ];
  }

  if (preset === 'wall') {
    return [
      mk(1, [midX + oNx * 0.075, midY + oNy * 0.075, 0.11], [0.045, 0.065, 0.13], 0.02),
      mk(2, [midX - oNx * 0.015, midY - oNy * 0.015, 0.11], [0.045, 0.065, 0.13], 0.02),
    ];
  }

  // 'random_3' — 3 non-overlapping cubes clear of Pick, Place, and current arm
  const rng = makeSeededRng(seed * 2654435761 + 17);
  const out: ObstacleCubeItem[] = [];
  for (let i = 0; i < 3; i++) {
    const s = 0.04 + rng() * 0.03;
    const h = 0.045 + rng() * 0.045;
    const rad = 0.015 + rng() * 0.018;
    const placed = createSmartObstacleCube({
      existing: out,
      pickWorld,
      placeWorld,
      linkCylinderRadiusM,
      armCylinders,
      patch: { sizeM: [s, s, h], safetyRadiusM: Math.round(rad * 1000) / 1000 },
      seed: seed * 101 + i * 37,
    });
    out.push({ ...placed, id: `obs_${i + 1}`, name: `Cube ${i + 1}` });
  }
  return out;
}
