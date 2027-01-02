import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { describe, expect, it } from 'vitest';
import { buildPlacementsFromManifest, validateManifest } from '../../cad/CadImportManager';
import { createInitialState } from '../../state/useAppStore';
import {
  createCadDefaultTransmissions,
  createDefaultJointsForAssembly,
} from '../kinematics/KinematicsEngine';
import {
  assessArmClearanceAgainstObstacles,
  assessArmObstacleClearance,
  createSmartObstacleCube,
  cylinderClearanceFromObstacle,
  DEFAULT_LINK_CYLINDER_RADIUS_M,
  DEFAULT_OBSTACLE_CUBE,
  generateJointViaCandidates,
  generateObstacleDetourCurves,
  generateObstaclePresetCubes,
  OBSTACLE_CLEARANCE_TOL_M,
  pointClearanceFromObstacle,
  sanitizeObstacleCube,
  signedDistancePointToCube,
  signedDistanceSegmentToCube,
  tcpCylinderClearanceFromObstacle,
} from './ObstacleAvoidance';
import type { EndEffectorConfig, ObstacleCubeConfig, ObstacleCubeItem } from '../types';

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

describe('ObstacleAvoidance geometry', () => {
  const cube: ObstacleCubeConfig = {
    enabled: true,
    centerWorld: [0, 0, 0],
    sizeM: [0.1, 0.1, 0.1], // half-extent = 0.05
    safetyRadiusM: 0.03,
    linkCylinderRadiusM: DEFAULT_LINK_CYLINDER_RADIUS_M,
  };

  it('computes exact signed distance from point to cube (face, edge, corner, surface, interior)', () => {
    // Outside +X face
    expect(signedDistancePointToCube([0.08, 0, 0], cube)).toBeCloseTo(0.03, 6);
    expect(pointClearanceFromObstacle([0.08, 0, 0], cube)).toBeCloseTo(0.0, 6);
    // Outside edge (+X, +Y)
    expect(signedDistancePointToCube([0.08, 0.09, 0], cube)).toBeCloseTo(0.05, 6);
    // Outside corner (+X, +Y, +Z)
    expect(signedDistancePointToCube([0.08, 0.09, 0.17], cube)).toBeCloseTo(0.13, 6);
    // On surface
    expect(signedDistancePointToCube([0.05, 0.02, -0.04], cube)).toBeCloseTo(0, 6);
    // Inside center
    expect(signedDistancePointToCube([0, 0, 0], cube)).toBeCloseTo(-0.05, 6);
    // Inside near face
    expect(signedDistancePointToCube([0.04, 0, 0], cube)).toBeCloseTo(-0.01, 6);
  });

  it('computes exact signed distance from segment to cube (parallel, skew, intersecting)', () => {
    // Parallel segment at x = 0.09 -> dist = 0.04
    expect(signedDistanceSegmentToCube([0.09, -0.2, 0], [0.09, 0.2, 0], cube)).toBeCloseTo(0.04, 5);
    // Skew segment passing over (+X, +Z) edge
    expect(signedDistanceSegmentToCube([0.08, -0.1, 0.09], [0.08, 0.1, 0.09], cube)).toBeCloseTo(
      0.05,
      5,
    );
    // Intersecting segment piercing right through cube center -> negative penetration depth
    const hitDist = signedDistanceSegmentToCube([-0.2, 0, 0], [0.2, 0, 0], cube);
    expect(hitDist).toBeLessThan(-0.049);
    expect(hitDist).toBeCloseTo(-0.05, 3);

    // Cylinder clearance subtracts both link cylinder radius AND safety radius
    const cylClr = cylinderClearanceFromObstacle([0.09, -0.2, 0], [0.09, 0.2, 0], 0.02, cube);
    expect(cylClr).toBeCloseTo(0.04 - 0.02 - 0.03, 5);
    expect(tcpCylinderClearanceFromObstacle([0.09, 0, 0], cube)).toBeCloseTo(
      0.04 - DEFAULT_LINK_CYLINDER_RADIUS_M - 0.03,
      5,
    );
  });

  it('sanitizes and clamps obstacle configs safely', () => {
    const out = sanitizeObstacleCube({
      centerWorld: [5, -5, 0.1],
      sizeM: [0.001, 2.0, 0.08],
      safetyRadiusM: 0.9,
      linkCylinderRadiusM: 0.5,
    });
    expect(out.centerWorld).toEqual([0.6, -0.6, 0.1]);
    expect(out.sizeM).toEqual([0.02, 0.35, 0.08]);
    expect(out.safetyRadiusM).toBe(0.15);
    expect(out.linkCylinderRadiusM).toBe(0.06);
    expect(out.enabled).toBe(DEFAULT_OBSTACLE_CUBE.enabled);
  });

  it('assesses full-arm clearance on rev_C for clear and colliding obstacle positions', () => {
    const scene = loadRevC();
    // Default obstacle should be clear of Home pose
    const homeClear = assessArmObstacleClearance(
      scene.placements,
      scene.joints,
      scene.transmissions,
      GRIPPER_EE,
      DEFAULT_OBSTACLE_CUBE,
    );
    expect(homeClear.clear).toBe(true);
    expect(homeClear.linkClearances.length).toBeGreaterThanOrEqual(2);

    // Place obstacle directly on top of Home J3 origin
    const blocking: ObstacleCubeConfig = {
      enabled: true,
      centerWorld: [0.15, -0.18, 0.17],
      sizeM: [0.08, 0.08, 0.08],
      safetyRadiusM: 0.04,
      linkCylinderRadiusM: DEFAULT_LINK_CYLINDER_RADIUS_M,
    };
    const homeHit = assessArmObstacleClearance(
      scene.placements,
      scene.joints,
      scene.transmissions,
      GRIPPER_EE,
      blocking,
    );
    expect(homeHit.clear).toBe(false);
    expect(homeHit.armClearanceM).toBeLessThan(0);
  });

  it('generates smooth Cartesian-clear detour curves and joint-via points around a blocking cube', () => {
    const start: [number, number, number] = [0.2, -0.18, 0.08];
    const target: [number, number, number] = [-0.18, -0.18, 0.08];
    const curves = generateObstacleDetourCurves(start, target, DEFAULT_OBSTACLE_CUBE, 0.08);
    expect(curves.length).toBeGreaterThan(5);
    for (const c of curves) {
      expect(c.points.length).toBeGreaterThan(5);
      for (const pt of c.points) {
        expect(tcpCylinderClearanceFromObstacle(pt, DEFAULT_OBSTACLE_CUBE)).toBeGreaterThanOrEqual(
          -OBSTACLE_CLEARANCE_TOL_M,
        );
      }
    }
    const strategies = new Set(curves.map((c) => c.strategy));
    expect(strategies.has('overtake_outer') || strategies.has('arch_over')).toBe(true);

    const via = generateJointViaCandidates(start, target, DEFAULT_OBSTACLE_CUBE, 0.08);
    expect(via.length).toBeGreaterThan(0);
    for (const pt of via) {
      expect(tcpCylinderClearanceFromObstacle(pt, DEFAULT_OBSTACLE_CUBE)).toBeGreaterThanOrEqual(0);
    }
  });

  it('spawns smart non-overlapping obstacle cubes and preset formations clear of Pick/Place/arm', () => {
    const pick: [number, number, number] = [0.2, -0.18, 0.08];
    const place: [number, number, number] = [-0.18, -0.18, 0.08];
    const existing: ObstacleCubeItem[] = [];

    for (let i = 0; i < 4; i++) {
      const next = createSmartObstacleCube({
        existing,
        pickWorld: pick,
        placeWorld: place,
        linkCylinderRadiusM: DEFAULT_LINK_CYLINDER_RADIUS_M,
        seed: i + 1,
      });
      expect(next.id).toBe(`obs_${i + 1}`);
      expect(next.name).toBe(`Cube ${i + 1}`);
      expect(tcpCylinderClearanceFromObstacle(pick, next)).toBeGreaterThanOrEqual(0.01);
      expect(tcpCylinderClearanceFromObstacle(place, next)).toBeGreaterThanOrEqual(0.01);
      existing.push(next);
    }

    for (const preset of ['slalom', 'gate', 'wall', 'random_3'] as const) {
      const cubes = generateObstaclePresetCubes(preset, {
        pickWorld: pick,
        placeWorld: place,
        linkCylinderRadiusM: DEFAULT_LINK_CYLINDER_RADIUS_M,
        seed: 7,
      });
      expect(cubes.length).toBe(preset === 'random_3' ? 3 : 2);
      for (const c of cubes) {
        expect(c.enabled).toBe(true);
        expect(tcpCylinderClearanceFromObstacle(pick, c)).toBeGreaterThanOrEqual(-0.005);
        expect(tcpCylinderClearanceFromObstacle(place, c)).toBeGreaterThanOrEqual(-0.005);
      }
    }

    // Multi-obstacle clearance check catches closest offending cube name
    const scene = loadRevC();
    const multiClear = assessArmClearanceAgainstObstacles(
      scene.placements,
      scene.joints,
      scene.transmissions,
      GRIPPER_EE,
      [
        {
          id: 'far_1',
          name: 'Far Cube',
          enabled: true,
          centerWorld: [0.45, 0.35, 0.12],
          sizeM: [0.05, 0.05, 0.05],
          safetyRadiusM: 0.02,
          linkCylinderRadiusM: 0.022,
        },
        {
          id: 'hit_2',
          name: 'Blocking Cube',
          enabled: true,
          centerWorld: [0.15, -0.18, 0.17],
          sizeM: [0.08, 0.08, 0.08],
          safetyRadiusM: 0.04,
          linkCylinderRadiusM: 0.022,
        },
      ],
    );
    expect(multiClear.clear).toBe(false);
    expect(multiClear.worstObstacleName).toBe('Blocking Cube');
  });
});
