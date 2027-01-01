import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { describe, expect, it } from 'vitest';
import { buildPlacementsFromManifest, validateManifest } from '../../cad/CadImportManager';
import { createInitialState } from '../../state/useAppStore';
import {
  extract3DofGeometry,
  solveAnalytical3DofIk,
} from './AnalyticalIk3Dof';
import { getDefaultEndEffector } from './InverseKinematicsSolver';
import {
  computeEndEffectorWorldPose,
  computeForwardKinematics,
  createCadDefaultTransmissions,
  createDefaultJointsForAssembly,
} from './KinematicsEngine';
import type { EndEffectorConfig, Vec3 } from '../types';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const MANIFEST_PATH = path.resolve(
  __dirname,
  '../../../public/models/current_assembly/rev_B/manifest.json',
);
const DEG = Math.PI / 180;

function loadRevBSetup() {
  const manifest = validateManifest(JSON.parse(fs.readFileSync(MANIFEST_PATH, 'utf8')));
  const { placements } = buildPlacementsFromManifest(manifest);
  const init = createInitialState();
  const transmissions = { ...init.transmissions, ...createCadDefaultTransmissions(placements) };
  const joints = { ...init.joints, ...createDefaultJointsForAssembly(placements) };
  const ee = getDefaultEndEffector(placements, joints, transmissions)!;
  return { placements, joints, transmissions, ee };
}

describe('AnalyticalIk3Dof (rev_B 4-DOF)', () => {
  it('extracts exact CAD link geometry for J1–J3 with zero fabricated parameters', () => {
    const { placements, joints, transmissions, ee } = loadRevBSetup();
    expect(ee.componentId).toBe('current_assembly/servo_horn');

    const geom = extract3DofGeometry(placements, joints, transmissions, ee);
    expect(geom).not.toBeNull();
    expect(geom!.jointIds).toEqual(['J1', 'J2', 'J3']);
    expect(geom!.link1LengthM).toBeCloseTo(0.234, 2);
    expect(geom!.link2LengthM).toBeCloseTo(0.1635, 2);
    expect(geom!.minReachM).toBeCloseTo(Math.abs(geom!.link1LengthM - geom!.link2LengthM), 5);
    expect(geom!.maxReachM).toBeCloseTo(geom!.link1LengthM + geom!.link2LengthM, 5);
    expect(geom!.zMinWorldM).toBeLessThan(geom!.zMaxWorldM);
  });

  it('round-trips FK -> closed-form Analytical 3-DOF IK across 5 diverse 3D poses', () => {
    const { placements, joints, transmissions, ee } = loadRevBSetup();
    const poses: Array<[number, number, number]> = [
      [0, 0, 0],
      [35, -25, 45],
      [-115, 20, -60],
      [150, -40, 80],
      [-45, 55, -110],
    ];

    for (const [j1Deg, j2Deg, j3Deg] of poses) {
      const targetJoints = {
        ...joints,
        J1: { ...joints.J1, motorAngleRad: j1Deg * DEG * 11 },
        J2: { ...joints.J2, motorAngleRad: j2Deg * DEG * 22 },
        J3: { ...joints.J3, motorAngleRad: j3Deg * DEG * 22 },
      };
      const targetFk = computeForwardKinematics(placements, targetJoints, transmissions);
      const targetPos = computeEndEffectorWorldPose(
        placements,
        targetFk.effectiveLocalTransforms,
        ee,
      )!.position;

      const res = solveAnalytical3DofIk({
        placements,
        joints,
        transmissions,
        endEffector: ee,
        targetPositionWorld: targetPos,
      });

      expect(res.solverUsed).toBe('analytical_3dof');
      expect(res.status).toBe('reached');
      expect(res.reachable).toBe(true);
      expect(res.iterations).toBe(0);
      expect(res.positionErrorM).toBeLessThan(0.0005);
      expect(res.solvedMotorAnglesRad.J1).toBeCloseTo(res.solvedOutputAnglesRad.J1! * 11, 5);
      expect(res.solvedMotorAnglesRad.J2).toBeCloseTo(res.solvedOutputAnglesRad.J2! * 22, 5);
      expect(res.solvedMotorAnglesRad.J3).toBeCloseTo(res.solvedOutputAnglesRad.J3! * 22, 5);
    }
  });

  it('finds up to 4 exact branches and honours branchPreference 0..3', () => {
    const { placements, joints, transmissions, ee } = loadRevBSetup();
    const targetJoints = {
      ...joints,
      J1: { ...joints.J1, motorAngleRad: 35 * DEG * 11 },
      J2: { ...joints.J2, motorAngleRad: -25 * DEG * 22 },
      J3: { ...joints.J3, motorAngleRad: 50 * DEG * 22 },
    };
    const targetFk = computeForwardKinematics(placements, targetJoints, transmissions);
    const targetPos = computeEndEffectorWorldPose(
      placements,
      targetFk.effectiveLocalTransforms,
      ee,
    )!.position;

    const r0 = solveAnalytical3DofIk({
      placements,
      joints,
      transmissions,
      endEffector: ee,
      targetPositionWorld: targetPos,
      options: { branchPreference: 0 },
    });
    expect(r0.branches!.length).toBeGreaterThanOrEqual(4);

    const seenConfigs: Array<[number, number, number]> = [];
    for (const idx of [0, 1, 2, 3] as const) {
      const r = solveAnalytical3DofIk({
        placements,
        joints,
        transmissions,
        endEffector: ee,
        targetPositionWorld: targetPos,
        options: { branchPreference: idx },
      });
      expect(r.selectedBranchIndex).toBe(idx);
      expect(r.status).toBe('reached');
      expect(r.positionErrorM).toBeLessThan(0.0005);

      // Verify exact FK reproduction
      const checkJoints = {
        ...joints,
        J1: { ...joints.J1, motorAngleRad: r.solvedMotorAnglesRad.J1! },
        J2: { ...joints.J2, motorAngleRad: r.solvedMotorAnglesRad.J2! },
        J3: { ...joints.J3, motorAngleRad: r.solvedMotorAnglesRad.J3! },
      };
      const fk = computeForwardKinematics(placements, checkJoints, transmissions);
      const p = computeEndEffectorWorldPose(placements, fk.effectiveLocalTransforms, ee)!.position;
      expect(Math.hypot(p[0] - targetPos[0], p[1] - targetPos[1], p[2] - targetPos[2])).toBeLessThan(
        0.0005,
      );

      seenConfigs.push([
        r.solvedOutputAnglesRad.J1!,
        r.solvedOutputAnglesRad.J2!,
        r.solvedOutputAnglesRad.J3!,
      ]);
    }

    // All 4 branches must be distinct
    for (let i = 0; i < seenConfigs.length; i++) {
      for (let j = i + 1; j < seenConfigs.length; j++) {
        const diff =
          Math.abs(seenConfigs[i][0] - seenConfigs[j][0]) +
          Math.abs(seenConfigs[i][1] - seenConfigs[j][1]) +
          Math.abs(seenConfigs[i][2] - seenConfigs[j][2]);
        expect(diff).toBeGreaterThan(0.3);
      }
    }
  });

  it('respects non-zero localOffset on servo_horn with non-zero J4 wrist angle', () => {
    const { placements, joints, transmissions } = loadRevBSetup();
    const eeOffset: EndEffectorConfig = {
      componentId: 'current_assembly/servo_horn',
      localOffset: [0.05, 0.02, 0.01],
    };
    const withJ4 = {
      ...joints,
      J4: { ...joints.J4, motorAngleRad: -40 * DEG },
    };
    const targetJoints = {
      ...withJ4,
      J1: { ...withJ4.J1, motorAngleRad: 28 * DEG * 11 },
      J2: { ...withJ4.J2, motorAngleRad: -15 * DEG * 22 },
      J3: { ...withJ4.J3, motorAngleRad: 35 * DEG * 22 },
    };
    const fkTarget = computeForwardKinematics(placements, targetJoints, transmissions);
    const targetPos = computeEndEffectorWorldPose(
      placements,
      fkTarget.effectiveLocalTransforms,
      eeOffset,
    )!.position;

    const res = solveAnalytical3DofIk({
      placements,
      joints: withJ4,
      transmissions,
      endEffector: eeOffset,
      targetPositionWorld: targetPos,
    });
    expect(res.status).toBe('reached');
    expect(res.positionErrorM).toBeLessThan(0.0005);
  });

  it('handles non-zero zeroOffset and direction = -1 accurately', () => {
    const { placements, joints, transmissions, ee } = loadRevBSetup();
    const customJoints = {
      ...joints,
      J1: { ...joints.J1, direction: -1 as const, zeroOffset: 12 * DEG, motorAngleRad: 0 },
      J2: { ...joints.J2, direction: -1 as const, zeroOffset: -18 * DEG, motorAngleRad: 0 },
      J3: { ...joints.J3, direction: -1 as const, zeroOffset: 25 * DEG, motorAngleRad: 0 },
    };
    const targetJoints = {
      ...customJoints,
      J1: { ...customJoints.J1, motorAngleRad: -1 * 11 * (40 * DEG - 12 * DEG) },
      J2: { ...customJoints.J2, motorAngleRad: -1 * 22 * (-22 * DEG + 18 * DEG) },
      J3: { ...customJoints.J3, motorAngleRad: -1 * 22 * (55 * DEG - 25 * DEG) },
    };
    const fkTarget = computeForwardKinematics(placements, targetJoints, transmissions);
    const targetPos = computeEndEffectorWorldPose(
      placements,
      fkTarget.effectiveLocalTransforms,
      ee,
    )!.position;

    const res = solveAnalytical3DofIk({
      placements,
      joints: customJoints,
      transmissions,
      endEffector: ee,
      targetPositionWorld: targetPos,
    });
    expect(res.status).toBe('reached');
    expect(res.positionErrorM).toBeLessThan(0.0005);
  });

  it('clamps to configured joint limits and returns closest pose on unreachable targets', () => {
    const { placements, joints, transmissions, ee } = loadRevBSetup();
    const targetJoints = {
      ...joints,
      J1: { ...joints.J1, motorAngleRad: 0 },
      J2: { ...joints.J2, motorAngleRad: 30 * DEG * 22 },
      J3: { ...joints.J3, motorAngleRad: 85 * DEG * 22 },
    };
    const fkTarget = computeForwardKinematics(placements, targetJoints, transmissions);
    const targetPos = computeEndEffectorWorldPose(
      placements,
      fkTarget.effectiveLocalTransforms,
      ee,
    )!.position;

    const limitedJoints = {
      ...joints,
      J3: { ...joints.J3, limits: { min: -25 * DEG, max: 25 * DEG } },
    };
    const clamped = solveAnalytical3DofIk({
      placements,
      joints: limitedJoints,
      transmissions,
      endEffector: ee,
      targetPositionWorld: targetPos,
    });
    expect(clamped.status).toBe('limit_clamped');
    expect(clamped.reachable).toBe(false);
    expect(clamped.clampedJointIds).toContain('J3');
    expect(clamped.solvedOutputAnglesRad.J3!).toBeGreaterThanOrEqual(-25 * DEG - 1e-6);
    expect(clamped.solvedOutputAnglesRad.J3!).toBeLessThanOrEqual(25 * DEG + 1e-6);

    const farTarget: Vec3 = [0.8, -0.8, 0.7];
    const unreach = solveAnalytical3DofIk({
      placements,
      joints,
      transmissions,
      endEffector: ee,
      targetPositionWorld: farTarget,
    });
    expect(unreach.status).toBe('unreachable');
    expect(unreach.reachable).toBe(false);
    expect(Number.isFinite(unreach.positionErrorM)).toBe(true);
    expect(Number.isFinite(unreach.solvedMotorAnglesRad.J1!)).toBe(true);
    expect(Number.isFinite(unreach.solvedMotorAnglesRad.J2!)).toBe(true);
    expect(Number.isFinite(unreach.solvedMotorAnglesRad.J3!)).toBe(true);
  });

  it('maintains 0 branch flips and smooth steps strictly inside the safe workspace', () => {
    const { placements, joints, transmissions, ee } = loadRevBSetup();
    const steps = 25;
    let curJoints = {
      ...joints,
      J1: { ...joints.J1, motorAngleRad: 0 },
      J2: { ...joints.J2, motorAngleRad: 0 },
      J3: { ...joints.J3, motorAngleRad: 0 },
    };

    let prevKey: string | undefined;
    let maxStepDeg = 0;

    for (let i = 0; i <= steps; i++) {
      const f = i / steps;
      const target: Vec3 = [
        0.05 + 0.18 * f,
        -0.30 + 0.10 * f,
        0.25 + 0.04 * Math.sin(f * Math.PI),
      ];
      const res = solveAnalytical3DofIk({
        placements,
        joints: curJoints,
        transmissions,
        endEffector: ee,
        targetPositionWorld: target,
        options: { branchPreference: 'auto', preferredBranchKey: prevKey ?? null },
      });

      expect(res.status).toBe('reached');
      const chosen = res.branches![res.selectedBranchIndex!];
      if (i > 0) {
        if (prevKey && chosen.branchKey) {
          expect(chosen.branchKey).toBe(prevKey);
        }
        const d1 = Math.abs(res.solvedOutputAnglesRad.J1! - curJoints.J1.motorAngleRad / 11);
        const d2 = Math.abs(res.solvedOutputAnglesRad.J2! - curJoints.J2.motorAngleRad / 22);
        const d3 = Math.abs(res.solvedOutputAnglesRad.J3! - curJoints.J3.motorAngleRad / 22);
        maxStepDeg = Math.max(maxStepDeg, (Math.hypot(d1, d2, d3) * 180) / Math.PI);
      }
      prevKey = chosen.branchKey ?? prevKey;
      curJoints = {
        ...curJoints,
        J1: { ...curJoints.J1, motorAngleRad: res.solvedMotorAnglesRad.J1! },
        J2: { ...curJoints.J2, motorAngleRad: res.solvedMotorAnglesRad.J2! },
        J3: { ...curJoints.J3, motorAngleRad: res.solvedMotorAnglesRad.J3! },
      };
    }

    expect(maxStepDeg).toBeLessThan(8);
  });

  it('remembers pre-boundary branch (Front Up vs Front Dn) across outer-boundary excursion', () => {
    const { placements, joints, transmissions, ee } = loadRevBSetup();
    const tgtOut: Vec3 = [0.3276, -0.2343, 0.2317]; // 5.8 mm outside max reach
    const tgtIn: Vec3 = [0.3185, -0.2196, 0.2388]; // 9.2 mm back inside

    for (const expectedKey of ['front:up', 'front:dn'] as const) {
      // Go outside boundary first (forces β = 0°)
      const outRes = solveAnalytical3DofIk({
        placements,
        joints,
        transmissions,
        endEffector: ee,
        targetPositionWorld: tgtOut,
        options: { branchPreference: 'auto', preferredBranchKey: expectedKey },
      });
      expect(outRes.status).toBe('unreachable');
      const outJoints = {
        ...joints,
        J1: { ...joints.J1, motorAngleRad: outRes.solvedMotorAnglesRad.J1! },
        J2: { ...joints.J2, motorAngleRad: outRes.solvedMotorAnglesRad.J2! },
        J3: { ...joints.J3, motorAngleRad: outRes.solvedMotorAnglesRad.J3! },
      };
      // Re-enter workspace with remembered branchKey
      const inRes = solveAnalytical3DofIk({
        placements,
        joints: outJoints,
        transmissions,
        endEffector: ee,
        targetPositionWorld: tgtIn,
        options: { branchPreference: 'auto', preferredBranchKey: expectedKey },
      });
      expect(inRes.status).toBe('reached');
      expect(inRes.branches![inRes.selectedBranchIndex!].branchKey).toBe(expectedKey);
    }
  });

  it('holds J1 steady inside the axial dead-zone (rho < 5 mm)', () => {
    const { placements, joints, transmissions, ee } = loadRevBSetup();
    const startJoints = {
      ...joints,
      J1: { ...joints.J1, motorAngleRad: 35 * DEG * 11 },
    };
    const res = solveAnalytical3DofIk({
      placements,
      joints: startJoints,
      transmissions,
      endEffector: ee,
      targetPositionWorld: [-0.00015, -0.0019, 0.36], // right on J1 vertical axis
      options: { branchPreference: 'auto' },
    });
    expect(Number.isFinite(res.positionErrorM)).toBe(true);
    expect(res.solvedOutputAnglesRad.J1! / DEG).toBeCloseTo(35, 3);
  });
});
