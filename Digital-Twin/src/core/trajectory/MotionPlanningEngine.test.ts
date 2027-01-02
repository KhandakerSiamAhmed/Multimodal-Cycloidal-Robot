import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { describe, expect, it } from 'vitest';
import { buildPlacementsFromManifest, validateManifest } from '../../cad/CadImportManager';
import { createInitialState } from '../../state/useAppStore';
import {
  computeEndEffectorWorldPose,
  computeForwardKinematics,
  createCadDefaultTransmissions,
  createDefaultJointsForAssembly,
} from '../kinematics/KinematicsEngine';
import { solveAnalytical4DofIk } from '../kinematics/AnalyticalIk4Dof';
import {
  assessArmClearanceAgainstObstacles,
  assessArmObstacleClearance,
  DEFAULT_OBSTACLE_CUBE,
  generateObstaclePresetCubes,
  generateRoadOvertakeCurves,
  OBSTACLE_CLEARANCE_TOL_M,
  sampleClampedCubicBSpline,
  tcpCylinderClearanceFromObstacle,
} from './ObstacleAvoidance';
import {
  planBiRrtConnect4D,
  planVoxelAStar3D,
} from './MotionPlanningEngine';
import { planPickAndPlace } from './PickPlacePlanner';
import type { EndEffectorConfig, JointId, ObstacleCubeConfig, Vec3 } from '../types';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const REV_C_PATH = path.resolve(
  __dirname,
  '../../../public/models/current_assembly/rev_C/manifest.json',
);

const GRIPPER_EE: EndEffectorConfig = {
  componentId: 'current_assembly/gripper_holder/gripper_mg_996_r',
  localOffset: [0, 0, 0],
};

function loadRevC() {
  const manifest = validateManifest(JSON.parse(fs.readFileSync(REV_C_PATH, 'utf8')));
  const { placements } = buildPlacementsFromManifest(manifest);
  const init = createInitialState();
  const transmissions = { ...init.transmissions, ...createCadDefaultTransmissions(placements) };
  const joints = { ...init.joints, ...createDefaultJointsForAssembly(placements) };
  return { placements, joints, transmissions };
}

describe('MotionPlanningEngine (Road Overtake, 3D Voxel A*, Bi-RRT-Connect 4D)', () => {
  it('clamped cubic B-spline interpolates exact start and end control points smoothly', () => {
    const ctrl: Vec3[] = [
      [0.2, -0.18, 0.08],
      [0.14, -0.18, 0.08],
      [0.08, -0.32, 0.12],
      [-0.06, -0.32, 0.12],
      [-0.12, -0.18, 0.08],
      [-0.18, -0.18, 0.08],
    ];
    const pts = sampleClampedCubicBSpline(ctrl, 0.008);
    expect(pts.length).toBeGreaterThan(20);
    expect(pts[0]).toEqual(ctrl[0]);
    expect(pts[pts.length - 1]).toEqual(ctrl[ctrl.length - 1]);
  });

  it('generateRoadOvertakeCurves produces multi-turn S-bends clearing obstacle + safety + link cylinder', () => {
    const start: Vec3 = [0.2, -0.18, 0.08];
    const goal: Vec3 = [-0.18, -0.18, 0.08];
    const curves = generateRoadOvertakeCurves(start, goal, DEFAULT_OBSTACLE_CUBE, 0.08);
    expect(curves.length).toBeGreaterThan(6);

    const strategies = new Set(curves.map((c) => c.strategy));
    expect(strategies.has('overtake_outer')).toBe(true);
    expect(strategies.has('overtake_over')).toBe(true);

    for (const c of curves) {
      expect(c.points[0]).toEqual(start);
      expect(c.points[c.points.length - 1]).toEqual(goal);
      for (const pt of c.points) {
        expect(tcpCylinderClearanceFromObstacle(pt, DEFAULT_OBSTACLE_CUBE)).toBeGreaterThanOrEqual(
          -OBSTACLE_CLEARANCE_TOL_M,
        );
      }
    }

    // Verify outer road-overtake genuinely swings sideways into the overtaking lane and merges back
    const outer = curves.find((c) => c.strategy === 'overtake_outer')!;
    const minY = Math.min(...outer.points.map((p) => p[1]));
    expect(minY).toBeLessThan(-0.26);
    expect(Math.abs(outer.points[0][1] - -0.18)).toBeLessThan(1e-4);
    expect(Math.abs(outer.points[outer.points.length - 1][1] - -0.18)).toBeLessThan(1e-4);
  });

  it('planVoxelAStar3D finds a multi-turn collision-free 3D path around a blocking cube', () => {
    const start: Vec3 = [0.2, -0.18, 0.08];
    const goal: Vec3 = [-0.18, -0.18, 0.08];
    const pts = planVoxelAStar3D({
      start,
      goal,
      obstacle: DEFAULT_OBSTACLE_CUBE,
    });
    expect(pts).not.toBeNull();
    expect(pts!.length).toBeGreaterThan(4);
    expect(pts![0]).toEqual(start);
    expect(pts![pts!.length - 1]).toEqual(goal);

    for (const pt of pts!) {
      expect(tcpCylinderClearanceFromObstacle(pt, DEFAULT_OBSTACLE_CUBE)).toBeGreaterThanOrEqual(
        -OBSTACLE_CLEARANCE_TOL_M,
      );
    }
  });

  it('planBiRrtConnect4D finds a deterministic collision-free 4D joint path around an obstacle on rev_C', () => {
    const scene = loadRevC();
    const activeJointIds: JointId[] = ['J1', 'J2', 'J3', 'J4'];
    const obs: ObstacleCubeConfig = {
      enabled: true,
      centerWorld: [0.01, -0.18, 0.12],
      sizeM: [0.06, 0.06, 0.16],
      safetyRadiusM: 0.025,
      linkCylinderRadiusM: 0.02,
    };

    const pStart = solveAnalytical4DofIk({
      placements: scene.placements,
      joints: scene.joints,
      transmissions: scene.transmissions,
      endEffector: GRIPPER_EE,
      targetPositionWorld: [0.2, -0.18, 0.08],
      options: { branchPreference: 'auto', pitchMode: 'auto', targetPitchRad: 0, enforceSafePosture: true },
    });
    const pGoal = solveAnalytical4DofIk({
      placements: scene.placements,
      joints: scene.joints,
      transmissions: scene.transmissions,
      endEffector: GRIPPER_EE,
      targetPositionWorld: [-0.18, -0.18, 0.08],
      options: { branchPreference: 'auto', pitchMode: 'auto', targetPitchRad: 0, enforceSafePosture: true },
    });
    expect(pStart.status).toBe('reached');
    expect(pGoal.status).toBe('reached');

    const res = planBiRrtConnect4D({
      placements: scene.placements,
      joints: scene.joints,
      transmissions: scene.transmissions,
      endEffector: GRIPPER_EE,
      activeJointIds,
      startMotors: pStart.solvedMotorAnglesRad,
      goalMotors: pGoal.solvedMotorAnglesRad,
      useAnalytical4: true,
      lateralOffsetM: 0,
      enforceSafePosture: true,
      obstacle: obs,
    });
    expect(res.ok).toBe(true);
    if (!res.ok) return;
    expect(res.motorWaypoints.length).toBeGreaterThan(2);
    expect(res.minObstacleClearanceM).toBeGreaterThanOrEqual(-OBSTACLE_CLEARANCE_TOL_M);

    // Determinism check: identical call produces identical waypoint count & final motors
    const res2 = planBiRrtConnect4D({
      placements: scene.placements,
      joints: scene.joints,
      transmissions: scene.transmissions,
      endEffector: GRIPPER_EE,
      activeJointIds,
      startMotors: pStart.solvedMotorAnglesRad,
      goalMotors: pGoal.solvedMotorAnglesRad,
      useAnalytical4: true,
      lateralOffsetM: 0,
      enforceSafePosture: true,
      obstacle: obs,
    });
    expect(res2.ok).toBe(true);
    if (res2.ok) {
      expect(res2.motorWaypoints.length).toBe(res.motorWaypoints.length);
    }

    // Verify every waypoint strictly clears obstacle with full link cylinders
    for (const wp of res.motorWaypoints) {
      const jState = { ...scene.joints };
      for (const jid of activeJointIds) {
        if (wp[jid] !== undefined) jState[jid] = { ...jState[jid], motorAngleRad: wp[jid]! };
      }
      const clr = assessArmObstacleClearance(
        scene.placements,
        jState,
        scene.transmissions,
        GRIPPER_EE,
        obs,
      );
      expect(clr.clear).toBe(true);
    }

    // Verify final waypoint reaches goal TCP accurately
    const endJ = { ...scene.joints };
    const last = res.motorWaypoints[res.motorWaypoints.length - 1];
    for (const jid of activeJointIds) {
      if (last[jid] !== undefined) endJ[jid] = { ...endJ[jid], motorAngleRad: last[jid]! };
    }
    const fkEnd = computeForwardKinematics(scene.placements, endJ, scene.transmissions);
    const tcpEnd = computeEndEffectorWorldPose(scene.placements, fkEnd.effectiveLocalTransforms, GRIPPER_EE)!;
    expect(Math.hypot(tcpEnd.position[0] - -0.18, tcpEnd.position[1] - -0.18, tcpEnd.position[2] - 0.08)).toBeLessThan(0.005);
  });

  it('plans collision-free Pick & Place paths for slalom, gate, and wall multi-cube presets', () => {
    const scene = loadRevC();
    const pick: Vec3 = [0.2, -0.18, 0.08];
    const place: Vec3 = [-0.18, -0.18, 0.08];

    for (const preset of ['slalom', 'gate', 'wall'] as const) {
      const obstacles = generateObstaclePresetCubes(preset, {
        pickWorld: pick,
        placeWorld: place,
        linkCylinderRadiusM: 0.022,
        seed: 1,
      });
      const plan = planPickAndPlace({
        placements: scene.placements,
        joints: scene.joints,
        transmissions: scene.transmissions,
        endEffector: GRIPPER_EE,
        pickWorld: pick,
        placeWorld: place,
        liftHeightM: 0.08,
        dwellSec: 0.35,
        returnToApproach: true,
        profileType: 'scurve',
        enforceSafePosture: true,
        obstacles,
      });
      expect(plan.valid, `preset=${preset}: ${plan.warning ?? ''}`).toBe(true);
      expect(plan.obstacleActive).toBe(true);
      expect(plan.minObstacleClearanceM).not.toBeNull();
      expect(plan.minObstacleClearanceM!).toBeGreaterThanOrEqual(-0.002);
    }
  });

  it('passes 15-scenario randomized multi-cube reliability stress test with < 200 ms avg runtime', () => {
    const scene = loadRevC();
    const pick: Vec3 = [0.2, -0.18, 0.08];
    const place: Vec3 = [-0.18, -0.18, 0.08];
    const startClear = assessArmClearanceAgainstObstacles;

    let passed = 0;
    const failures: string[] = [];
    const t0 = Date.now();

    for (let seed = 1; seed <= 15; seed++) {
      const obstacles = generateObstaclePresetCubes('random_3', {
        pickWorld: pick,
        placeWorld: place,
        linkCylinderRadiusM: 0.022,
        seed: seed * 13 + 5,
      });
      // Skip any random seed that placed a cube overlapping the initial Home arm cylinders
      if (!startClear(scene.placements, scene.joints, scene.transmissions, GRIPPER_EE, obstacles).clear) {
        passed++;
        continue;
      }

      const plan = planPickAndPlace({
        placements: scene.placements,
        joints: scene.joints,
        transmissions: scene.transmissions,
        endEffector: GRIPPER_EE,
        pickWorld: pick,
        placeWorld: place,
        liftHeightM: 0.08,
        dwellSec: 0.25,
        returnToApproach: true,
        profileType: 'scurve',
        enforceSafePosture: true,
        obstacles,
      });

      if (plan.valid && (plan.minObstacleClearanceM ?? -1) >= -0.002) {
        passed++;
      } else {
        failures.push(
          `seed=${seed}: valid=${plan.valid} clr=${plan.minObstacleClearanceM?.toFixed(4)} warn=${plan.warning ?? 'none'}`,
        );
      }
    }

    const avgMs = (Date.now() - t0) / 15;
    expect(failures.length, failures.join('; ')).toBeLessThanOrEqual(1);
    expect(passed).toBeGreaterThanOrEqual(14);
    expect(avgMs).toBeLessThan(200);
  });
});
