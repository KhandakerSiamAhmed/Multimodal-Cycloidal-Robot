import {
  createFastPoEFk,
  evaluateFastArmClearance,
  fastMotorsToOutput,
  fastOutputToMotors,
  solveFastJ4ForGroundPitch,
  type FastPoEFkKernel,
} from '../kinematics/FastPoEFk';
import {
  defaultTransmissionModel,
  type ITransmissionModel,
} from '../transmission/TransmissionModel';
import {
  assessFastArmFloorClearance,
  DEFAULT_FLOOR_SURFACE_Z_M,
  TCP_FLOOR_CLEARANCE_M,
} from '../kinematics/SafeWorkspace';
import {
  getLinkCylinderRadiusM,
  normalizeObstacleList,
  OBSTACLE_CLEARANCE_TOL_M,
  sampleClampedCubicBSpline,
  tcpCylinderClearanceFromObstacles,
} from './ObstacleAvoidance';
import type {
  ComponentPlacement,
  EndEffectorConfig,
  JointDef,
  JointId,
  ObstacleCubeConfig,
  TransmissionDef,
  Vec3,
} from '../types';

function dist3(a: Vec3, b: Vec3): number {
  return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

function lerp3(a: Vec3, b: Vec3, t: number): Vec3 {
  return [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t];
}

// =========================================================================
// 1. Bounded Multi-Obstacle 3D Voxel A* Planner (26-connected + B-spline)
// =========================================================================

export interface VoxelAStarParams {
  start: Vec3;
  goal: Vec3;
  obstacle?: ObstacleCubeConfig;
  obstacles?: ObstacleCubeConfig[];
  maxReachM?: number;
  shoulderOriginWorld?: Vec3;
  voxelSizeM?: number;
  floorSurfaceZM?: number;
  linkRadiusM?: number;
}

class MinHeap {
  private items: Array<{ key: number; priority: number }> = [];

  get size(): number {
    return this.items.length;
  }

  push(key: number, priority: number): void {
    this.items.push({ key, priority });
    let idx = this.items.length - 1;
    while (idx > 0) {
      const parent = (idx - 1) >> 1;
      if (this.items[parent].priority <= this.items[idx].priority) break;
      const tmp = this.items[parent];
      this.items[parent] = this.items[idx];
      this.items[idx] = tmp;
      idx = parent;
    }
  }

  pop(): number | null {
    if (this.items.length === 0) return null;
    const top = this.items[0].key;
    const last = this.items.pop()!;
    if (this.items.length > 0) {
      this.items[0] = last;
      let idx = 0;
      const len = this.items.length;
      while (true) {
        let smallest = idx;
        const left = (idx << 1) + 1;
        const right = left + 1;
        if (left < len && this.items[left].priority < this.items[smallest].priority) smallest = left;
        if (right < len && this.items[right].priority < this.items[smallest].priority) smallest = right;
        if (smallest === idx) break;
        const tmp = this.items[idx];
        this.items[idx] = this.items[smallest];
        this.items[smallest] = tmp;
        idx = smallest;
      }
    }
    return top;
  }
}

function isSegmentClearForAStar(
  a: Vec3,
  b: Vec3,
  obstacles: ObstacleCubeConfig[],
  minSafeZ: number,
): boolean {
  const len = dist3(a, b);
  const steps = Math.max(2, Math.ceil(len / 0.008));
  for (let i = 0; i <= steps; i++) {
    const pt = lerp3(a, b, i / steps);
    if (tcpCylinderClearanceFromObstacles(pt, obstacles).clearanceM < 0.002) return false;
    if (Math.hypot(pt[0], pt[1]) < 0.032) return false;
    if (pt[2] < minSafeZ) return false;
  }
  return true;
}

export function planVoxelAStar3D(params: VoxelAStarParams): Vec3[] | null {
  const {
    start,
    goal,
    maxReachM,
    shoulderOriginWorld,
    voxelSizeM = 0.02,
    floorSurfaceZM = DEFAULT_FLOOR_SURFACE_Z_M,
  } = params;
  const obstacles = normalizeObstacleList(params.obstacles ?? params.obstacle);
  if (obstacles.length === 0) return [start, goal];
  const effLinkRadius =
    params.linkRadiusM ?? getLinkCylinderRadiusM(obstacles[0]);
  const minSafeZ = floorSurfaceZM + Math.max(TCP_FLOOR_CLEARANCE_M, effLinkRadius);

  let minX = Math.min(start[0], goal[0]);
  let maxX = Math.max(start[0], goal[0]);
  let minY = Math.min(start[1], goal[1]);
  let maxY = Math.max(start[1], goal[1]);
  let minZ = Math.min(start[2], goal[2]);
  let maxZ = Math.max(start[2], goal[2]);

  for (const obs of obstacles) {
    const p = obs.safetyRadiusM + getLinkCylinderRadiusM(obs) + 0.02;
    minX = Math.min(minX, obs.centerWorld[0] - obs.sizeM[0] * 0.5 - p);
    maxX = Math.max(maxX, obs.centerWorld[0] + obs.sizeM[0] * 0.5 + p);
    minY = Math.min(minY, obs.centerWorld[1] - obs.sizeM[1] * 0.5 - p);
    maxY = Math.max(maxY, obs.centerWorld[1] + obs.sizeM[1] * 0.5 + p);
    minZ = Math.min(minZ, obs.centerWorld[2] - obs.sizeM[2] * 0.5 - p);
    maxZ = Math.max(maxZ, obs.centerWorld[2] + obs.sizeM[2] * 0.5 + p);
  }

  const pad = 0.14;
  minX -= pad;
  maxX += pad;
  minY -= pad;
  maxY += pad;
  minZ = Math.max(minSafeZ, minZ - pad * 0.5);
  maxZ += pad;

  const maxNx = 32;
  const maxNy = 32;
  const maxNz = 26;
  const effVoxel = Math.max(
    voxelSizeM,
    (maxX - minX) / (maxNx - 1),
    (maxY - minY) / (maxNy - 1),
    (maxZ - minZ) / (maxNz - 1),
  );

  const nx = Math.max(3, Math.min(maxNx, Math.ceil((maxX - minX) / effVoxel) + 1));
  const ny = Math.max(3, Math.min(maxNy, Math.ceil((maxY - minY) / effVoxel) + 1));
  const nz = Math.max(3, Math.min(maxNz, Math.ceil((maxZ - minZ) / effVoxel) + 1));
  const totalCells = nx * ny * nz;

  const toIdx = (ix: number, iy: number, iz: number) => ix + nx * (iy + ny * iz);
  const toWorld = (ix: number, iy: number, iz: number): Vec3 => [
    minX + ix * effVoxel,
    minY + iy * effVoxel,
    minZ + iz * effVoxel,
  ];
  const worldToGrid = (p: Vec3): [number, number, number] => [
    Math.max(0, Math.min(nx - 1, Math.round((p[0] - minX) / effVoxel))),
    Math.max(0, Math.min(ny - 1, Math.round((p[1] - minY) / effVoxel))),
    Math.max(0, Math.min(nz - 1, Math.round((p[2] - minZ) / effVoxel))),
  ];

  const freeCache = new Int8Array(totalCells);
  const isCellFree = (ix: number, iy: number, iz: number): boolean => {
    const id = toIdx(ix, iy, iz);
    const cached = freeCache[id];
    if (cached !== 0) return cached === 1;
    const p = toWorld(ix, iy, iz);
    let ok =
      tcpCylinderClearanceFromObstacles(p, obstacles).clearanceM >= 0.002 &&
      Math.hypot(p[0], p[1]) >= 0.035 &&
      p[2] >= minSafeZ;
    if (ok && maxReachM !== undefined && shoulderOriginWorld) {
      ok = dist3(p, shoulderOriginWorld) <= maxReachM;
    }
    freeCache[id] = ok ? 1 : -1;
    return ok;
  };

  const snapToNearestFree = (g: [number, number, number]): [number, number, number] | null => {
    if (isCellFree(g[0], g[1], g[2])) return g;
    let best: [number, number, number] | null = null;
    let bestD = Infinity;
    for (let dz = -2; dz <= 2; dz++) {
      for (let dy = -2; dy <= 2; dy++) {
        for (let dx = -2; dx <= 2; dx++) {
          const ix = g[0] + dx;
          const iy = g[1] + dy;
          const iz = g[2] + dz;
          if (ix < 0 || ix >= nx || iy < 0 || iy >= ny || iz < 0 || iz >= nz) continue;
          if (!isCellFree(ix, iy, iz)) continue;
          const d = dx * dx + dy * dy + dz * dz;
          if (d < bestD) {
            bestD = d;
            best = [ix, iy, iz];
          }
        }
      }
    }
    return best;
  };

  const startCell = snapToNearestFree(worldToGrid(start));
  const goalCell = snapToNearestFree(worldToGrid(goal));
  if (!startCell || !goalCell) return null;

  const startId = toIdx(startCell[0], startCell[1], startCell[2]);
  const goalId = toIdx(goalCell[0], goalCell[1], goalCell[2]);
  if (startId === goalId) {
    return isSegmentClearForAStar(start, goal, obstacles, minSafeZ) ? [start, goal] : null;
  }

  const gScore = new Float32Array(totalCells);
  gScore.fill(Infinity);
  const cameFrom = new Int32Array(totalCells);
  cameFrom.fill(-1);
  const cameDir = new Int8Array(totalCells);
  const closed = new Uint8Array(totalCells);

  const neighbors: Array<[number, number, number, number]> = [];
  for (let dz = -1; dz <= 1; dz++) {
    for (let dy = -1; dy <= 1; dy++) {
      for (let dx = -1; dx <= 1; dx++) {
        if (dx === 0 && dy === 0 && dz === 0) continue;
        neighbors.push([dx, dy, dz, Math.hypot(dx, dy, dz) * effVoxel]);
      }
    }
  }

  const goalW = toWorld(goalCell[0], goalCell[1], goalCell[2]);
  const open = new MinHeap();
  gScore[startId] = 0;
  open.push(startId, dist3(toWorld(startCell[0], startCell[1], startCell[2]), goalW));

  let found = false;
  let expanded = 0;
  const maxExpanded = Math.min(totalCells * 2, 24000);

  while (open.size > 0 && expanded < maxExpanded) {
    const curr = open.pop()!;
    if (curr === goalId) {
      found = true;
      break;
    }
    if (closed[curr]) continue;
    closed[curr] = 1;
    expanded++;

    const ix = curr % nx;
    const rem = (curr - ix) / nx;
    const iy = rem % ny;
    const iz = (rem - iy) / ny;
    const currG = gScore[curr];
    const prevDir = cameDir[curr];

    for (let ni = 0; ni < neighbors.length; ni++) {
      const [dx, dy, dz, stepCost] = neighbors[ni];
      const nxIdx = ix + dx;
      const nyIdx = iy + dy;
      const nzIdx = iz + dz;
      if (nxIdx < 0 || nxIdx >= nx || nyIdx < 0 || nyIdx >= ny || nzIdx < 0 || nzIdx >= nz) continue;
      const nextId = toIdx(nxIdx, nyIdx, nzIdx);
      if (closed[nextId] || !isCellFree(nxIdx, nyIdx, nzIdx)) continue;
      const turnPenalty = prevDir > 0 && prevDir !== ni + 1 ? 0.003 : 0;
      const tentG = currG + stepCost + turnPenalty;
      if (tentG < gScore[nextId]) {
        cameFrom[nextId] = curr;
        cameDir[nextId] = ni + 1;
        gScore[nextId] = tentG;
        open.push(nextId, tentG + dist3(toWorld(nxIdx, nyIdx, nzIdx), goalW));
      }
    }
  }

  if (!found) return null;

  const rawPts: Vec3[] = [];
  let trace = goalId;
  while (trace !== -1) {
    const ix = trace % nx;
    const rem = (trace - ix) / nx;
    const iy = rem % ny;
    const iz = (rem - iy) / ny;
    rawPts.push(toWorld(ix, iy, iz));
    trace = cameFrom[trace];
  }
  rawPts.reverse();
  rawPts[0] = [start[0], start[1], start[2]];
  rawPts[rawPts.length - 1] = [goal[0], goal[1], goal[2]];

  const shortcuts: Vec3[] = [rawPts[0]];
  let i = 0;
  while (i < rawPts.length - 1) {
    let furthest = i + 1;
    for (let j = rawPts.length - 1; j > i + 1; j--) {
      if (isSegmentClearForAStar(rawPts[i], rawPts[j], obstacles, minSafeZ)) {
        furthest = j;
        break;
      }
    }
    shortcuts.push(rawPts[furthest]);
    i = furthest;
  }

  const smoothed = sampleClampedCubicBSpline(shortcuts, 0.008);
  let splineClear = true;
  for (let k = 0; k < smoothed.length; k++) {
    if (tcpCylinderClearanceFromObstacles(smoothed[k], obstacles).clearanceM < -OBSTACLE_CLEARANCE_TOL_M) {
      splineClear = false;
      break;
    }
  }
  if (splineClear && smoothed.length >= 2) return smoothed;

  const dense: Vec3[] = [shortcuts[0]];
  for (let s = 0; s < shortcuts.length - 1; s++) {
    const a = shortcuts[s];
    const b = shortcuts[s + 1];
    const steps = Math.max(2, Math.ceil(dist3(a, b) / 0.008));
    for (let k = 1; k <= steps; k++) dense.push(lerp3(a, b, k / steps));
  }
  return dense;
}

// =========================================================================
// 2. Ultra-Fast Multi-Goal 4D Bi-RRT-Connect + OMPL 3-Stage Simplifier
// =========================================================================

export interface BiRrtConnectParams {
  placements: Record<string, ComponentPlacement>;
  joints: Record<JointId, JointDef>;
  transmissions: Record<string, TransmissionDef>;
  endEffector: EndEffectorConfig;
  activeJointIds: JointId[];
  startMotors: Partial<Record<JointId, number>>;
  goalMotors?: Partial<Record<JointId, number>>;
  goalMotorsList?: Array<Partial<Record<JointId, number>>>;
  fastFk?: FastPoEFkKernel | null;
  useAnalytical4: boolean;
  lateralOffsetM?: number;
  enforceSafePosture: boolean;
  allowOverheadBasePass?: boolean;
  j4LockEnabled?: boolean;
  j4LockedAngleDeg?: number;
  obstacle?: ObstacleCubeConfig;
  obstacles?: ObstacleCubeConfig[];
  maxIterations?: number;
  stepRad?: number;
  floorSurfaceZM?: number;
  linkRadiusM?: number;
  model?: ITransmissionModel;
}

export type BiRrtConnectResult =
  | {
      ok: true;
      motorWaypoints: Array<Partial<Record<JointId, number>>>;
      finalGoalIndex: number;
      minSigmaMPerRad: number;
      minObstacleClearanceM: number;
    }
  | { ok: false };

function makeXorshift32(seed: number): () => number {
  let state = seed | 0;
  if (state === 0) state = 0x9e3779b9;
  return () => {
    state ^= state << 13;
    state ^= state >>> 17;
    state ^= state << 5;
    return (state >>> 0) / 4294967296;
  };
}

function hashNumbers(values: number[]): number {
  let h = 2166136261 >>> 0;
  for (const v of values) {
    const q = Math.round(v * 10000);
    h ^= q & 0xffffffff;
    h = Math.imul(h, 16777619) >>> 0;
  }
  return h || 123456789;
}

interface RrtNode {
  q: number[];
  parent: number;
  goalIdx: number;
}

/**
 * Deterministic multi-goal bidirectional RRT-Connect planner running in C-space
 * powered by exact scalar PoE FK (~1,000x faster than matrix tree FK) with
 * OMPL-style 3-stage simplification (vertex reduction, partial edge shortcuts,
 * and 3-pass C-space smoothing).
 */
export function planBiRrtConnect4D(params: BiRrtConnectParams): BiRrtConnectResult {
  const {
    placements,
    joints,
    transmissions,
    endEffector,
    activeJointIds,
    startMotors,
    useAnalytical4,
    enforceSafePosture,
    j4LockEnabled = false,
    j4LockedAngleDeg = 0,
    maxIterations = 2000,
    stepRad = (16 * Math.PI) / 180,
    floorSurfaceZM = DEFAULT_FLOOR_SURFACE_Z_M,
    model = defaultTransmissionModel,
  } = params;

  const obstacles = normalizeObstacleList(params.obstacles ?? params.obstacle);
  const rawGoals =
    params.goalMotorsList && params.goalMotorsList.length > 0
      ? params.goalMotorsList
      : params.goalMotors
        ? [params.goalMotors]
        : [];
  if (activeJointIds.length === 0 || rawGoals.length === 0) return { ok: false };

  const kernel =
    params.fastFk ?? createFastPoEFk(placements, joints, transmissions, endEffector, model);
  if (!kernel) return { ok: false };

  const linkRadiusM =
    params.linkRadiusM ??
    (obstacles.length > 0 ? getLinkCylinderRadiusM(obstacles[0]) : 0.022);
  const dims = activeJointIds.length;
  const j1Idx = activeJointIds.indexOf('J1');
  const j2Idx = activeJointIds.indexOf('J2');
  const j3Idx = activeJointIds.indexOf('J3');
  const j4Idx = activeJointIds.indexOf('J4');
  const targetGroundPitchRad = (j4LockedAngleDeg * Math.PI) / 180;

  const motorsToQ = (motors: Partial<Record<JointId, number>>): number[] => {
    const outObj = fastMotorsToOutput(kernel, motors, model);
    return activeJointIds.map((jid) => outObj[jid] ?? 0);
  };

  const qToOutObj = (q: number[]): Partial<Record<JointId, number>> => {
    const out: Partial<Record<JointId, number>> = {};
    for (let i = 0; i < dims; i++) out[activeJointIds[i]] = q[i];
    return out;
  };

  const qDist = (a: number[], b: number[]): number => {
    let s = 0;
    for (let i = 0; i < dims; i++) {
      const d = a[i] - b[i];
      s += d * d;
    }
    return Math.sqrt(s);
  };

  const steer = (from: number[], to: number[], maxStep: number): number[] => {
    const d = qDist(from, to);
    if (d <= maxStep || d < 1e-9) return [...to];
    const t = maxStep / d;
    return from.map((v, i) => v + (to[i] - v) * t);
  };

  const checkQ = (q: number[]): { ok: true; qAdj: number[]; clr: number } | { ok: false } => {
    const outObj = qToOutObj(q);
    for (let i = 0; i < dims; i++) {
      const lim = joints[activeJointIds[i]].limits;
      const val = outObj[activeJointIds[i]] ?? 0;
      if (lim != null && (val < lim.min - 1e-5 || val > lim.max + 1e-5)) return { ok: false };
    }

    let qAdj = q;
    if (j4LockEnabled && j4Idx >= 0 && j2Idx >= 0 && j3Idx >= 0 && kernel.j4Frame) {
      const lockSol = solveFastJ4ForGroundPitch(
        kernel,
        q[j2Idx],
        q[j3Idx],
        targetGroundPitchRad,
        'back',
        q[j4Idx],
      );
      if (lockSol) {
        if (lockSol.clamped) return { ok: false };
        qAdj = [...q];
        qAdj[j4Idx] = lockSol.q4;
        outObj.J4 = lockSol.q4;
      }
    }

    const floor = assessFastArmFloorClearance(kernel, outObj, floorSurfaceZM, linkRadiusM);
    if (!floor.clear) return { ok: false };

    const res = evaluateFastArmClearance(kernel, outObj, obstacles, linkRadiusM);
    if (enforceSafePosture && useAnalytical4 && res.j3Z !== null && res.j3Z < 0.03) {
      return { ok: false };
    }
    if (!res.clear) return { ok: false };
    return { ok: true, qAdj, clr: res.armClearanceM };
  };

  const isEdgeValid = (
    qA: number[],
    qB: number[],
  ): { ok: true; minClr: number } | { ok: false } => {
    let maxD = 0;
    for (let i = 0; i < dims; i++) maxD = Math.max(maxD, Math.abs(qB[i] - qA[i]));
    const steps = Math.max(1, Math.min(48, Math.ceil(maxD / ((6 * Math.PI) / 180))));
    let minClr = Infinity;
    for (let k = 0; k <= steps; k++) {
      const t = k / steps;
      const qM = qA.map((v, i) => v + (qB[i] - v) * t);
      const st = checkQ(qM);
      if (!st.ok) return { ok: false };
      if (st.clr < minClr) minClr = st.clr;
    }
    return { ok: true, minClr };
  };

  const qStart = motorsToQ(startMotors);
  if (!checkQ(qStart).ok) return { ok: false };

  const validGoals: Array<{ q: number[]; origIdx: number }> = [];
  for (let gi = 0; gi < rawGoals.length; gi++) {
    const qg = motorsToQ(rawGoals[gi]);
    const st = checkQ(qg);
    if (st.ok) {
      validGoals.push({ q: st.qAdj, origIdx: gi });
    }
  }
  if (validGoals.length === 0) return { ok: false };

  // Fast direct check to any goal before growing trees
  for (const vg of validGoals) {
    const edge = isEdgeValid(qStart, vg.q);
    if (edge.ok) {
      const maxD = qDist(qStart, vg.q);
      const steps = Math.max(2, Math.min(48, Math.ceil(maxD / ((8 * Math.PI) / 180))));
      const wps: Array<Partial<Record<JointId, number>>> = [];
      for (let k = 1; k <= steps; k++) {
        const qM = qStart.map((v, i) => v + (vg.q[i] - v) * (k / steps));
        const st = checkQ(qM);
        const qFinal = st.ok ? st.qAdj : qM;
        wps.push(fastOutputToMotors(kernel, qToOutObj(qFinal), model));
      }
      return {
        ok: true,
        motorWaypoints: wps,
        finalGoalIndex: vg.origIdx,
        minSigmaMPerRad: 0.05,
        minObstacleClearanceM: Number.isFinite(edge.minClr) ? edge.minClr : 0,
      };
    }
  }

  // Sampling bounds: widen continuous J1 to [-pi, +pi] around start so back-swings succeed
  const lo: number[] = [];
  const hi: number[] = [];
  for (let i = 0; i < dims; i++) {
    const jid = activeJointIds[i];
    let minB = Math.min(qStart[i], ...validGoals.map((g) => g.q[i]));
    let maxB = Math.max(qStart[i], ...validGoals.map((g) => g.q[i]));
    if (i === j1Idx) {
      minB = Math.min(minB, qStart[i] - Math.PI);
      maxB = Math.max(maxB, qStart[i] + Math.PI);
    } else if (jid === 'J2' || jid === 'J3') {
      minB -= Math.PI * 0.55;
      maxB += Math.PI * 0.55;
    } else {
      minB -= Math.PI * 0.5;
      maxB += Math.PI * 0.5;
    }
    const lim = joints[jid].limits;
    if (lim != null) {
      minB = Math.max(minB, lim.min);
      maxB = Math.min(maxB, lim.max);
    }
    lo.push(minB);
    hi.push(Math.max(minB + 1e-4, maxB));
  }

  const hashInputs = [...qStart, ...validGoals[0].q, linkRadiusM];
  for (const obs of obstacles) {
    hashInputs.push(...obs.centerWorld, ...obs.sizeM, obs.safetyRadiusM);
  }
  const rng = makeXorshift32(hashNumbers(hashInputs));

  const nearestIdx = (tree: RrtNode[], q: number[]): number => {
    let best = 0;
    let bestD = Infinity;
    for (let i = 0; i < tree.length; i++) {
      const d = qDist(tree[i].q, q);
      if (d < bestD) {
        bestD = d;
        best = i;
      }
    }
    return best;
  };

  let treeA: RrtNode[] = [{ q: qStart, parent: -1, goalIdx: -1 }];
  let treeB: RrtNode[] = validGoals.map((vg) => ({ q: vg.q, parent: -1, goalIdx: vg.origIdx }));
  let swapped = false;

  let connectedPath: number[][] | null = null;
  let connectedGoalIdx = validGoals[0].origIdx;

  for (let iter = 0; iter < maxIterations; iter++) {
    const qRand =
      rng() < 0.18
        ? [...treeB[Math.floor(rng() * Math.min(treeB.length, validGoals.length))].q]
        : lo.map((l, i) => l + rng() * (hi[i] - l));

    const nIdx = nearestIdx(treeA, qRand);
    const qNew = steer(treeA[nIdx].q, qRand, stepRad);
    const stNew = checkQ(qNew);
    if (!stNew.ok || !isEdgeValid(treeA[nIdx].q, stNew.qAdj).ok) {
      const tmp = treeA;
      treeA = treeB;
      treeB = tmp;
      swapped = !swapped;
      continue;
    }

    const newIdxA = treeA.length;
    const goalIdxA = treeA[nIdx].goalIdx;
    treeA.push({ q: stNew.qAdj, parent: nIdx, goalIdx: goalIdxA });

    let bIdx = nearestIdx(treeB, stNew.qAdj);
    let bCurr = treeB[bIdx].q;
    let reached = false;
    for (let cs = 0; cs < 14; cs++) {
      const qStep = steer(bCurr, stNew.qAdj, stepRad);
      const stStep = checkQ(qStep);
      if (!stStep.ok || !isEdgeValid(bCurr, stStep.qAdj).ok) break;
      const nbIdx = treeB.length;
      treeB.push({ q: stStep.qAdj, parent: bIdx, goalIdx: treeB[bIdx].goalIdx });
      bIdx = nbIdx;
      bCurr = stStep.qAdj;
      if (qDist(bCurr, stNew.qAdj) < 1e-4) {
        reached = true;
        break;
      }
    }

    if (reached) {
      const trace = (tree: RrtNode[], idx: number): { pts: number[][]; rootGoalIdx: number } => {
        const out: number[][] = [];
        let c = idx;
        let gIdx = -1;
        while (c !== -1) {
          out.push(tree[c].q);
          gIdx = tree[c].goalIdx;
          c = tree[c].parent;
        }
        return { pts: out, rootGoalIdx: gIdx };
      };
      const tA = trace(treeA, newIdxA);
      const tB = trace(treeB, bIdx);
      if (!swapped) {
        connectedPath = [...tA.pts.reverse(), ...tB.pts.slice(1)];
        connectedGoalIdx = tB.rootGoalIdx >= 0 ? tB.rootGoalIdx : validGoals[0].origIdx;
      } else {
        connectedPath = [...tB.pts.reverse(), ...tA.pts.slice(1)];
        connectedGoalIdx = tA.rootGoalIdx >= 0 ? tA.rootGoalIdx : validGoals[0].origIdx;
      }
      break;
    }

    const tmp = treeA;
    treeA = treeB;
    treeB = tmp;
    swapped = !swapped;
  }

  if (!connectedPath || connectedPath.length < 2) return { ok: false };

  // OMPL-style 3-stage simplifier
  let qPath = connectedPath;

  // Stage 1: Vertex reduction (forward greedy + 40 random shortcuts)
  for (let pass = 0; pass < 40 && qPath.length > 2; pass++) {
    const i = Math.floor(rng() * (qPath.length - 2));
    const j = i + 2 + Math.floor(rng() * (qPath.length - i - 2));
    if (j >= qPath.length) continue;
    if (isEdgeValid(qPath[i], qPath[j]).ok) {
      qPath = [...qPath.slice(0, i + 1), ...qPath.slice(j)];
    }
  }
  const clean: number[][] = [qPath[0]];
  let ci = 0;
  while (ci < qPath.length - 1) {
    let furthest = ci + 1;
    for (let j = qPath.length - 1; j > ci + 1; j--) {
      if (isEdgeValid(qPath[ci], qPath[j]).ok) {
        furthest = j;
        break;
      }
    }
    clean.push(qPath[furthest]);
    ci = furthest;
  }
  qPath = clean;

  // Stage 2: Partial edge-to-edge shortcutting (40 attempts)
  for (let pass = 0; pass < 40 && qPath.length > 2; pass++) {
    const e1 = Math.floor(rng() * (qPath.length - 2));
    const e2 = e1 + 2 + Math.floor(rng() * Math.max(1, qPath.length - 1 - (e1 + 2)));
    if (e2 >= qPath.length - 1) continue;
    const t1 = 0.2 + rng() * 0.6;
    const t2 = 0.2 + rng() * 0.6;
    const p1 = qPath[e1].map((v, i) => v + (qPath[e1 + 1][i] - v) * t1);
    const p2 = qPath[e2].map((v, i) => v + (qPath[e2 + 1][i] - v) * t2);
    const s1 = checkQ(p1);
    const s2 = checkQ(p2);
    if (!s1.ok || !s2.ok) continue;
    if (
      isEdgeValid(qPath[e1], s1.qAdj).ok &&
      isEdgeValid(s1.qAdj, s2.qAdj).ok &&
      isEdgeValid(s2.qAdj, qPath[e2 + 1]).ok
    ) {
      qPath = [...qPath.slice(0, e1 + 1), s1.qAdj, s2.qAdj, ...qPath.slice(e2 + 1)];
    }
  }

  // Stage 3: 3-pass C-space midpoint smoothing
  if (qPath.length >= 2) {
    const subdivided: number[][] = [qPath[0]];
    for (let s = 0; s < qPath.length - 1; s++) {
      const mid = qPath[s].map((v, i) => 0.5 * (v + qPath[s + 1][i]));
      const stM = checkQ(mid);
      if (stM.ok) subdivided.push(stM.qAdj);
      subdivided.push(qPath[s + 1]);
    }
    qPath = subdivided;
    for (let pass = 0; pass < 3; pass++) {
      for (let k = 1; k < qPath.length - 1; k++) {
        const pulled = qPath[k].map((v, i) => 0.5 * v + 0.25 * (qPath[k - 1][i] + qPath[k + 1][i]));
        const stP = checkQ(pulled);
        if (stP.ok && isEdgeValid(qPath[k - 1], stP.qAdj).ok && isEdgeValid(stP.qAdj, qPath[k + 1]).ok) {
          qPath[k] = stP.qAdj;
        }
      }
    }
  }

  // Resample final clean path at <= 8° output steps
  const allWaypoints: Array<Partial<Record<JointId, number>>> = [];
  let minClrOverall = Infinity;
  for (let s = 0; s < qPath.length - 1; s++) {
    let maxD = 0;
    for (let i = 0; i < dims; i++) maxD = Math.max(maxD, Math.abs(qPath[s + 1][i] - qPath[s][i]));
    const steps = Math.max(1, Math.min(40, Math.ceil(maxD / ((8 * Math.PI) / 180))));
    for (let k = 1; k <= steps; k++) {
      const t = k / steps;
      const qM = qPath[s].map((v, i) => v + (qPath[s + 1][i] - v) * t);
      const st = checkQ(qM);
      if (!st.ok) return { ok: false };
      if (st.clr < minClrOverall) minClrOverall = st.clr;
      allWaypoints.push(fastOutputToMotors(kernel, qToOutObj(st.qAdj), model));
    }
  }

  if (allWaypoints.length === 0) return { ok: false };

  return {
    ok: true,
    motorWaypoints: allWaypoints,
    finalGoalIndex: connectedGoalIdx,
    minSigmaMPerRad: 0.05,
    minObstacleClearanceM: Number.isFinite(minClrOverall) ? minClrOverall : 0,
  };
}
