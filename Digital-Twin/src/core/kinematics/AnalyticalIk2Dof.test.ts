import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { describe, expect, it } from 'vitest';
import { buildPlacementsFromManifest, validateManifest } from '../../cad/CadImportManager';
import { createInitialState } from '../../state/useAppStore';
import {
  extract2DofGeometry,
  solveAnalytical2DofIk,
} from './AnalyticalIk2Dof';
import { getDefaultEndEffector, solveInverseKinematics } from './InverseKinematicsSolver';
import {
  computeEndEffectorWorldPose,
  computeForwardKinematics,
  createRevADefaultJoints,
} from './KinematicsEngine';
import type { Vec3 } from '../types';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const MANIFEST_PATH = path.resolve(
  __dirname,
  '../../../public/models/current_assembly/rev_A/manifest.json',
);
const DEG = Math.PI / 180;

function loadRealSetup() {
  const manifest = validateManifest(JSON.parse(fs.readFileSync(MANIFEST_PATH, 'utf8')));
  const { placements } = buildPlacementsFromManifest(manifest);
  const init = createInitialState();
  const defaults = createRevADefaultJoints(placements);
  const joints = { ...init.joints, ...defaults };
  const ee = getDefaultEndEffector(placements, joints, init.transmissions)!;
  return { placements, joints, transmissions: init.transmissions, ee };
}

describe('AnalyticalIk2Dof (rev_A)', () => {
  it('extracts exact CAD reach geometry with zero fabricated parameters', () => {
    const { placements, joints, transmissions, ee } = loadRealSetup();
    const geom = extract2DofGeometry(placements, joints, transmissions, ee);
    expect(geom).not.toBeNull();
    expect(geom!.joint1Id).toBe('J1');
    expect(geom!.joint2Id).toBe('J2');
    expect(geom!.effectiveRadiusM).toBeGreaterThan(0.15);
    expect(geom!.effectiveRadiusM).toBeLessThan(0.22);
    expect(geom!.zMinWorldM).toBeLessThan(geom!.zMaxWorldM);
  });

  it('round-trips FK -> closed-form Analytical IK with sub-0.5 mm error and 11:1 / 22:1 ratios', () => {
    const { placements, joints, transmissions, ee } = loadRealSetup();
    const poses: Array<[number, number]> = [
      [35, -25],
      [-110, 40],
      [0, 0],
      [175, 130],
    ];

    for (const [j1Deg, j2Deg] of poses) {
      const targetJoints = {
        ...joints,
        J1: { ...joints.J1, motorAngleRad: j1Deg * DEG * 11 },
        J2: { ...joints.J2, motorAngleRad: j2Deg * DEG * 22 },
      };
      const targetFk = computeForwardKinematics(placements, targetJoints, transmissions);
      const targetPos = computeEndEffectorWorldPose(
        placements,
        targetFk.effectiveLocalTransforms,
        ee,
      )!.position;

      const res = solveAnalytical2DofIk({
        placements,
        joints,
        transmissions,
        endEffector: ee,
        targetPositionWorld: targetPos,
      });

      expect(res.solverUsed).toBe('analytical_2dof');
      expect(res.status).toBe('reached');
      expect(res.reachable).toBe(true);
      expect(res.iterations).toBe(0);
      expect(res.positionErrorM).toBeLessThan(0.0005);
      expect(res.solvedMotorAnglesRad.J1).toBeCloseTo(res.solvedOutputAnglesRad.J1! * 11, 5);
      expect(res.solvedMotorAnglesRad.J2).toBeCloseTo(res.solvedOutputAnglesRad.J2! * 22, 5);
    }
  });

  it('finds two distinct exact branches and honours branchPreference 0 and 1', () => {
    const { placements, joints, transmissions, ee } = loadRealSetup();
    const targetJoints = {
      ...joints,
      J1: { ...joints.J1, motorAngleRad: 35 * DEG * 11 },
      J2: { ...joints.J2, motorAngleRad: -25 * DEG * 22 },
    };
    const targetFk = computeForwardKinematics(placements, targetJoints, transmissions);
    const targetPos = computeEndEffectorWorldPose(
      placements,
      targetFk.effectiveLocalTransforms,
      ee,
    )!.position;

    const r0 = solveAnalytical2DofIk({
      placements,
      joints,
      transmissions,
      endEffector: ee,
      targetPositionWorld: targetPos,
      options: { branchPreference: 0 },
    });
    const r1 = solveAnalytical2DofIk({
      placements,
      joints,
      transmissions,
      endEffector: ee,
      targetPositionWorld: targetPos,
      options: { branchPreference: 1 },
    });

    expect(r0.branches).toHaveLength(2);
    expect(r0.selectedBranchIndex).toBe(0);
    expect(r1.selectedBranchIndex).toBe(1);
    expect(r0.positionErrorM).toBeLessThan(0.0005);
    expect(r1.positionErrorM).toBeLessThan(0.0005);

    const diff =
      Math.abs(r0.solvedOutputAnglesRad.J1! - r1.solvedOutputAnglesRad.J1!) +
      Math.abs(r0.solvedOutputAnglesRad.J2! - r1.solvedOutputAnglesRad.J2!);
    expect(diff).toBeGreaterThan(0.5);

    // Confirm both branches reproduce the exact target when evaluated by FK
    for (const r of [r0, r1]) {
      const checkJoints = {
        ...joints,
        J1: { ...joints.J1, motorAngleRad: r.solvedMotorAnglesRad.J1! },
        J2: { ...joints.J2, motorAngleRad: r.solvedMotorAnglesRad.J2! },
      };
      const fk = computeForwardKinematics(placements, checkJoints, transmissions);
      const p = computeEndEffectorWorldPose(placements, fk.effectiveLocalTransforms, ee)!.position;
      const err = Math.hypot(
        p[0] - targetPos[0],
        p[1] - targetPos[1],
        p[2] - targetPos[2],
      );
      expect(err).toBeLessThan(0.0005);
    }
  });

  it('handles non-zero zeroOffset and inverted direction = -1 accurately', () => {
    const { placements, joints, transmissions, ee } = loadRealSetup();
    const customJoints = {
      ...joints,
      J1: { ...joints.J1, direction: -1 as const, zeroOffset: 15 * DEG, motorAngleRad: 0 },
      J2: { ...joints.J2, direction: -1 as const, zeroOffset: -20 * DEG, motorAngleRad: 0 },
    };

    // Desired output angles (42°, -33°)
    const targetJoints = {
      ...customJoints,
      J1: { ...customJoints.J1, motorAngleRad: -1 * 11 * (42 * DEG - 15 * DEG) },
      J2: { ...customJoints.J2, motorAngleRad: -1 * 22 * (-33 * DEG + 20 * DEG) },
    };
    const targetFk = computeForwardKinematics(placements, targetJoints, transmissions);
    const targetPos = computeEndEffectorWorldPose(
      placements,
      targetFk.effectiveLocalTransforms,
      ee,
    )!.position;

    const res = solveAnalytical2DofIk({
      placements,
      joints: customJoints,
      transmissions,
      endEffector: ee,
      targetPositionWorld: targetPos,
    });

    expect(res.status).toBe('reached');
    expect(res.positionErrorM).toBeLessThan(0.0005);

    const checkJoints = {
      ...customJoints,
      J1: { ...customJoints.J1, motorAngleRad: res.solvedMotorAnglesRad.J1! },
      J2: { ...customJoints.J2, motorAngleRad: res.solvedMotorAnglesRad.J2! },
    };
    const checkFk = computeForwardKinematics(placements, checkJoints, transmissions);
    const checkPos = computeEndEffectorWorldPose(
      placements,
      checkFk.effectiveLocalTransforms,
      ee,
    )!.position;
    expect(
      Math.hypot(
        checkPos[0] - targetPos[0],
        checkPos[1] - targetPos[1],
        checkPos[2] - targetPos[2],
      ),
    ).toBeLessThan(0.0005);
  });

  it('clamps to configured joint limits and reports limit_clamped', () => {
    const { placements, joints, transmissions, ee } = loadRealSetup();
    const targetJoints = {
      ...joints,
      J1: { ...joints.J1, motorAngleRad: 0 },
      J2: { ...joints.J2, motorAngleRad: 60 * DEG * 22 },
    };
    const targetFk = computeForwardKinematics(placements, targetJoints, transmissions);
    const targetPos = computeEndEffectorWorldPose(
      placements,
      targetFk.effectiveLocalTransforms,
      ee,
    )!.position;

    const limitedJoints = {
      ...joints,
      J2: { ...joints.J2, limits: { min: -20 * DEG, max: 20 * DEG } },
    };
    const res = solveAnalytical2DofIk({
      placements,
      joints: limitedJoints,
      transmissions,
      endEffector: ee,
      targetPositionWorld: targetPos,
    });

    expect(res.status).toBe('limit_clamped');
    expect(res.reachable).toBe(false);
    expect(res.clampedJointIds).toContain('J2');
    expect(res.solvedOutputAnglesRad.J2!).toBeGreaterThanOrEqual(-20 * DEG - 1e-6);
    expect(res.solvedOutputAnglesRad.J2!).toBeLessThanOrEqual(20 * DEG + 1e-6);
  });

  it('matches numerical DLS closest-pose residual on unreachable 3D target', () => {
    const { placements, joints, transmissions, ee } = loadRealSetup();
    const target: Vec3 = [0.5, -0.5, 0.4];

    const aRes = solveAnalytical2DofIk({
      placements,
      joints,
      transmissions,
      endEffector: ee,
      targetPositionWorld: target,
    });
    const nRes = solveInverseKinematics({
      placements,
      joints,
      transmissions,
      endEffector: ee,
      targetPositionWorld: target,
      options: { multiStart: true },
    });

    expect(aRes.status).toBe('unreachable');
    expect(aRes.reachable).toBe(false);
    expect(Number.isFinite(aRes.solvedMotorAnglesRad.J1!)).toBe(true);
    expect(Number.isFinite(aRes.solvedMotorAnglesRad.J2!)).toBe(true);
    expect(Math.abs(aRes.positionErrorM - nRes.positionErrorM)).toBeLessThan(0.0005);
  });

  it('remains finite at J1 axial singularity', () => {
    const { placements, joints, transmissions, ee } = loadRealSetup();
    const res = solveAnalytical2DofIk({
      placements,
      joints,
      transmissions,
      endEffector: ee,
      targetPositionWorld: [-0.00015, -0.0019, 0.36],
    });
    expect(Number.isFinite(res.positionErrorM)).toBe(true);
    expect(Number.isFinite(res.solvedMotorAnglesRad.J1!)).toBe(true);
    expect(Number.isFinite(res.solvedMotorAnglesRad.J2!)).toBe(true);
  });

  it('returns no_driving_joints safely when J2 is unconfigured', () => {
    const { placements, joints, transmissions, ee } = loadRealSetup();
    const partialJoints = {
      ...joints,
      J2: { ...joints.J2, status: 'unconfigured' as const },
    };
    const res = solveAnalytical2DofIk({
      placements,
      joints: partialJoints,
      transmissions,
      endEffector: ee,
      targetPositionWorld: [0.1, 0, 0.2],
    });
    expect(res.status).toBe('no_driving_joints');
    expect(res.reachable).toBe(false);
    expect(res.solverUsed).toBe('analytical_2dof');
  });
});
