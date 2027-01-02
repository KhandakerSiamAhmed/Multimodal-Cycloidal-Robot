import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { describe, expect, it } from 'vitest';
import { buildPlacementsFromManifest, validateManifest } from '../../cad/CadImportManager';
import { createInitialState } from '../../state/useAppStore';
import {
  createCadDefaultTransmissions,
  createDefaultJointsForAssembly,
} from './KinematicsEngine';
import {
  assessArmFloorClearance,
  clampJointMoveAboveFloor,
  computeSafeWorkspaceSphere,
  DEFAULT_FLOOR_SURFACE_Z_M,
  evaluatePointInSafeWorkspace,
  getFloorSurfaceZM,
  getHorizontalRadiusRangeAtZ,
  projectPointToSafeSphereGeometry,
} from './SafeWorkspace';
import type { EndEffectorConfig, Vec3 } from '../types';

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
  const floorSurfaceZM = getFloorSurfaceZM(manifest);
  return { manifest, placements, joints, transmissions, floorSurfaceZM };
}

describe('SafeWorkspace (mathematical 3D sphere & flat solid floor)', () => {
  it('computes exact CAD-derived 3D safe workspace sphere and floor height for rev_C', () => {
    const { manifest, placements, joints, transmissions, floorSurfaceZM } = loadRevC();
    expect(floorSurfaceZM).toBeCloseTo(DEFAULT_FLOOR_SURFACE_Z_M, 5);
    expect(floorSurfaceZM).toBeCloseTo(-0.01, 5);
    expect(getFloorSurfaceZM(null)).toBeCloseTo(-0.01, 5);

    const sphere = computeSafeWorkspaceSphere({
      placements,
      joints,
      transmissions,
      endEffector: GRIPPER_EE,
      floorSurfaceZM: getFloorSurfaceZM(manifest),
    });
    expect(sphere).not.toBeNull();
    expect(sphere!.dof).toBe(4);
    expect(sphere!.centerWorld[0]).toBeCloseTo(-0.00015, 3);
    expect(sphere!.centerWorld[1]).toBeCloseTo(-0.0019, 3);
    expect(sphere!.centerWorld[2]).toBeCloseTo(0.19075, 3);
    expect(sphere!.outerRadiusM).toBeGreaterThan(0.38);
    expect(sphere!.outerRadiusM).toBeLessThan(0.415);
    expect(sphere!.innerRadiusM).toBeGreaterThanOrEqual(0.06);
    expect(sphere!.innerRadiusM).toBeLessThan(0.1);
    expect(sphere!.baseCylinderRadiusM).toBeGreaterThanOrEqual(0.06);
    expect(sphere!.floorSurfaceZM).toBeCloseTo(-0.01, 5);
    expect(sphere!.minSafeTcpZM).toBeCloseTo(0.03, 5);
    expect(sphere!.j3MinZM).toBeCloseTo(0.05, 5);
    expect(sphere!.j4MinZM).toBeCloseTo(0.028, 5);
    expect(sphere!.maxSafeTcpZM).toBeGreaterThan(0.55);

    const ringAtShoulder = getHorizontalRadiusRangeAtZ(sphere!, sphere!.centerWorld[2]);
    expect(ringAtShoulder.maxRadiusM).toBeCloseTo(sphere!.outerRadiusM, 5);
    expect(ringAtShoulder.minRadiusM).toBeGreaterThanOrEqual(sphere!.baseCylinderRadiusM);
  });

  it('accepts safe interior points and ignores obstacles completely', () => {
    const { placements, joints, transmissions, floorSurfaceZM } = loadRevC();
    const sphere = computeSafeWorkspaceSphere({
      placements,
      joints,
      transmissions,
      endEffector: GRIPPER_EE,
      floorSurfaceZM,
    })!;

    const safePoints: Vec3[] = [
      [0.2, -0.18, 0.08],
      [-0.18, -0.18, 0.08],
      [0.22, -0.14, 0.19],
      [-0.2, -0.16, 0.25],
      [0.15, -0.2, 0.35],
    ];

    for (const pt of safePoints) {
      const ev = evaluatePointInSafeWorkspace(pt, sphere, {
        placements,
        joints,
        transmissions,
        endEffector: GRIPPER_EE,
        enforceSafePosture: true,
      });
      expect(ev.safe).toBe(true);
      expect(ev.violation).toBe('none');
      expect(ev.reason).toBeNull();
    }
  });

  it('rejects out-of-sphere, inner-cavity, base-axis, and below-floor points and projects them inside safely', () => {
    const { placements, joints, transmissions, floorSurfaceZM } = loadRevC();
    const sphere = computeSafeWorkspaceSphere({
      placements,
      joints,
      transmissions,
      endEffector: GRIPPER_EE,
      floorSurfaceZM,
    })!;
    const kinParams = {
      placements,
      joints,
      transmissions,
      endEffector: GRIPPER_EE,
      enforceSafePosture: true,
    };

    const cases: Array<{ pt: Vec3; expectedViolation: string }> = [
      { pt: [0.6, 0.0, 0.15], expectedViolation: 'outside_outer_sphere' },
      { pt: [0.2, -0.18, -0.02], expectedViolation: 'below_floor' },
      { pt: [0.2, -0.18, 0.0], expectedViolation: 'below_floor' },
      { pt: [0.2, -0.18, 0.02], expectedViolation: 'below_floor' },
      { pt: [0.02, -0.02, 0.19], expectedViolation: 'inside_inner_sphere' },
      { pt: [0.01, -0.01, 0.35], expectedViolation: 'inside_base_cylinder' },
    ];

    for (const c of cases) {
      const ev = evaluatePointInSafeWorkspace(c.pt, sphere, kinParams);
      expect(ev.safe).toBe(false);
      expect(ev.violation).toBe(c.expectedViolation);
      expect(ev.reason).toBeTruthy();

      const projectedGeom = projectPointToSafeSphereGeometry(c.pt, sphere);
      expect(projectedGeom[2]).toBeGreaterThanOrEqual(sphere.minSafeTcpZM - 1e-4);

      const recheck = evaluatePointInSafeWorkspace(ev.nearestSafePoint, sphere, kinParams);
      expect(recheck.safe).toBe(true);
    }
  });

  it('detects floor violations and clamps joint moves cleanly at the flat solid surface boundary', () => {
    const { placements, joints, transmissions, floorSurfaceZM } = loadRevC();
    const homeFloor = assessArmFloorClearance(
      placements,
      joints,
      transmissions,
      GRIPPER_EE,
      floorSurfaceZM,
    );
    expect(homeFloor.clear).toBe(true);

    // Drive J2 downward aggressively so the arm attempts to pass through the floor
    const tx2 = transmissions[joints.J2.transmissionId!];
    const downwardCandidate = {
      ...joints,
      J2: {
        ...joints.J2,
        motorAngleRad: ((95 * Math.PI) / 180) * tx2.ratio * joints.J2.direction,
      },
    };
    const candFloor = assessArmFloorClearance(
      placements,
      downwardCandidate,
      transmissions,
      GRIPPER_EE,
      floorSurfaceZM,
    );
    expect(candFloor.clear).toBe(false);

    const clamped = clampJointMoveAboveFloor({
      placements,
      prevJoints: joints,
      candidateJoints: downwardCandidate,
      transmissions,
      endEffector: GRIPPER_EE,
      floorSurfaceZM,
    });
    expect(clamped.clamped).toBe(true);
    expect(clamped.warning).toMatch(/flat solid surface/i);
    expect(clamped.clearance.clear).toBe(true);
    expect(clamped.clearance.worstZM).toBeGreaterThanOrEqual(
      clamped.clearance.minAllowedZM - 0.0006,
    );

    // Empty components must be a safe no-op (synthetic unit test safety)
    const noop = clampJointMoveAboveFloor({
      placements: {},
      prevJoints: joints,
      candidateJoints: downwardCandidate,
      transmissions,
      endEffector: GRIPPER_EE,
      floorSurfaceZM,
    });
    expect(noop.clamped).toBe(false);
    expect(noop.joints).toBe(downwardCandidate);
  });
});
