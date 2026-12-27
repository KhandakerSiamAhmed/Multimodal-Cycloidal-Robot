import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { describe, expect, it } from 'vitest';
import { buildPlacementsFromManifest, validateManifest } from '../../cad/CadImportManager';
import { createInitialState } from '../../state/useAppStore';
import {
  computePositionJacobian,
  getDefaultEndEffector,
  getDrivingJointIds,
  solveInverseKinematics,
} from './InverseKinematicsSolver';
import {
  computeEndEffectorWorldPose,
  computeForwardKinematics,
  createRevADefaultJoints,
} from './KinematicsEngine';
import type {
  ComponentPlacement,
  EndEffectorConfig,
  JointDef,
  JointId,
  TransmissionDef,
  Vec3,
} from '../types';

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
  return { placements, joints, transmissions: init.transmissions };
}

function makePlacement(
  id: string,
  parentId: string | null,
  pos: Vec3,
): ComponentPlacement {
  const t = { position: pos, rotation: [0, 0, 0, 1] as [number, number, number, number] };
  return {
    id,
    name: id,
    parentId,
    assetNodeId: id,
    sourceType: 'manifest',
    localTransform: { position: [...t.position], rotation: [...t.rotation] },
    importedTransform: { position: [...t.position], rotation: [...t.rotation] },
    visible: true,
    locked: false,
  };
}

function buildSynthetic4DofArm(): {
  placements: Record<string, ComponentPlacement>;
  joints: Record<JointId, JointDef>;
  transmissions: Record<string, TransmissionDef>;
  endEffector: EndEffectorConfig;
} {
  const placements: Record<string, ComponentPlacement> = {
    base: makePlacement('base', null, [0, 0, 0]),
    link1: makePlacement('link1', 'base', [0, 0, 0.1]),
    link2: makePlacement('link2', 'link1', [0, 0, 0.15]),
    link3: makePlacement('link3', 'link2', [0.25, 0, 0]),
    link4: makePlacement('link4', 'link3', [0.2, 0, 0]),
    tip: makePlacement('tip', 'link4', [0.1, 0, 0]),
  };

  const transmissions: Record<string, TransmissionDef> = {
    TX1: { id: 'TX1', name: 'J1 11:1', ratio: 11, verified: true },
    TX2: { id: 'TX2', name: 'J2 22:1', ratio: 22, verified: true },
    TX3: { id: 'TX3', name: 'J3 15:1', ratio: 15, verified: true },
    TX4: { id: 'TX4', name: 'J4 8:1', ratio: 8, verified: true },
  };

  const joints: Record<JointId, JointDef> = {
    J1: {
      id: 'J1',
      name: 'Base',
      status: 'verified',
      parentComponentId: 'base',
      childComponentId: 'link1',
      origin: { position: [0, 0, 0.1], rotation: [0, 0, 0, 1] },
      axis: [0, 0, 1],
      limits: null,
      zeroOffset: 10 * DEG,
      direction: 1,
      transmissionId: 'TX1',
      motorAngleRad: 0,
      motorVelocityRadPerSec: 0,
    },
    J2: {
      id: 'J2',
      name: 'Shoulder',
      status: 'verified',
      parentComponentId: 'link1',
      childComponentId: 'link2',
      origin: { position: [0, 0, 0.15], rotation: [0, 0, 0, 1] },
      axis: [0, 1, 0],
      limits: { min: -120 * DEG, max: 120 * DEG },
      zeroOffset: -5 * DEG,
      direction: -1,
      transmissionId: 'TX2',
      motorAngleRad: 0,
      motorVelocityRadPerSec: 0,
    },
    J3: {
      id: 'J3',
      name: 'Elbow',
      status: 'verified',
      parentComponentId: 'link2',
      childComponentId: 'link3',
      origin: { position: [0.25, 0, 0], rotation: [0, 0, 0, 1] },
      axis: [0, 1, 0],
      limits: { min: -150 * DEG, max: 150 * DEG },
      zeroOffset: 0,
      direction: 1,
      transmissionId: 'TX3',
      motorAngleRad: 0,
      motorVelocityRadPerSec: 0,
    },
    J4: {
      id: 'J4',
      name: 'Wrist',
      status: 'verified',
      parentComponentId: 'link3',
      childComponentId: 'link4',
      origin: { position: [0.2, 0, 0], rotation: [0, 0, 0, 1] },
      axis: [0, 1, 0],
      limits: { min: -120 * DEG, max: 120 * DEG },
      zeroOffset: 15 * DEG,
      direction: -1,
      transmissionId: 'TX4',
      motorAngleRad: 0,
      motorVelocityRadPerSec: 0,
    },
  };

  return {
    placements,
    joints,
    transmissions,
    endEffector: { componentId: 'tip', localOffset: [0.05, 0, 0] },
  };
}

describe('InverseKinematicsSolver', () => {
  it('matches finite-difference Jacobian on real rev_A at a non-zero pose', () => {
    const { placements, joints, transmissions } = loadRealSetup();
    const ee = getDefaultEndEffector(placements, joints, transmissions);
    expect(ee).not.toBeNull();
    expect(ee!.componentId).toBe('current_assembly/shoulder_assembly/2020');

    const j1Out = 28 * DEG;
    const j2Out = -18 * DEG;
    joints.J1 = { ...joints.J1, motorAngleRad: j1Out * 11 };
    joints.J2 = { ...joints.J2, motorAngleRad: j2Out * 22 };

    const fk = computeForwardKinematics(placements, joints, transmissions);
    const eePose = computeEndEffectorWorldPose(placements, fk.effectiveLocalTransforms, ee);
    expect(eePose).not.toBeNull();

    const activeIds: JointId[] = ['J1', 'J2'];
    const J = computePositionJacobian(eePose!.position, activeIds, fk.jointWorldAxes);

    const eps = 1e-5;
    for (let col = 0; col < activeIds.length; col++) {
      const jid = activeIds[col];
      const ratio = transmissions[joints[jid].transmissionId!].ratio;

      const plusJoints = {
        ...joints,
        [jid]: { ...joints[jid], motorAngleRad: joints[jid].motorAngleRad + eps * ratio },
      };
      const minusJoints = {
        ...joints,
        [jid]: { ...joints[jid], motorAngleRad: joints[jid].motorAngleRad - eps * ratio },
      };

      const fkPlus = computeForwardKinematics(placements, plusJoints, transmissions);
      const fkMinus = computeForwardKinematics(placements, minusJoints, transmissions);
      const pPlus = computeEndEffectorWorldPose(placements, fkPlus.effectiveLocalTransforms, ee)!;
      const pMinus = computeEndEffectorWorldPose(placements, fkMinus.effectiveLocalTransforms, ee)!;

      for (let row = 0; row < 3; row++) {
        const fd = (pPlus.position[row] - pMinus.position[row]) / (2 * eps);
        expect(J[row][col]).toBeCloseTo(fd, 4);
      }
    }
  });

  it('round-trips FK -> IK on real rev_A (2-DOF J1 11:1 + J2 22:1)', () => {
    const { placements, joints, transmissions } = loadRealSetup();
    const ee = getDefaultEndEffector(placements, joints, transmissions)!;

    const testCases: Array<{ j1Deg: number; j2Deg: number }> = [
      { j1Deg: 35, j2Deg: -25 },
      { j1Deg: -110, j2Deg: 40 },
    ];

    for (const tc of testCases) {
      const targetJoints = {
        ...joints,
        J1: { ...joints.J1, motorAngleRad: tc.j1Deg * DEG * 11 },
        J2: { ...joints.J2, motorAngleRad: tc.j2Deg * DEG * 22 },
      };
      const targetFk = computeForwardKinematics(placements, targetJoints, transmissions);
      const targetPose = computeEndEffectorWorldPose(
        placements,
        targetFk.effectiveLocalTransforms,
        ee,
      )!;

      // Reset to zero before solving
      const startJoints = {
        ...joints,
        J1: { ...joints.J1, motorAngleRad: 0 },
        J2: { ...joints.J2, motorAngleRad: 0 },
      };

      const res = solveInverseKinematics({
        placements,
        joints: startJoints,
        transmissions,
        endEffector: ee,
        targetPositionWorld: targetPose.position,
        options: { multiStart: true },
      });

      expect(res.status).toBe('reached');
      expect(res.reachable).toBe(true);
      expect(res.positionErrorM).toBeLessThan(0.0005);
      expect(res.activeJointIds).toEqual(['J1', 'J2']);

      // Respect 11:1 and 22:1 transmission ratios
      expect(res.solvedMotorAnglesRad.J1).toBeCloseTo(res.solvedOutputAnglesRad.J1! * 11, 5);
      expect(res.solvedMotorAnglesRad.J2).toBeCloseTo(res.solvedOutputAnglesRad.J2! * 22, 5);

      // Re-apply motor angles to FK and verify achieved TCP matches target
      const checkJoints = {
        ...startJoints,
        J1: { ...startJoints.J1, motorAngleRad: res.solvedMotorAnglesRad.J1! },
        J2: { ...startJoints.J2, motorAngleRad: res.solvedMotorAnglesRad.J2! },
      };
      const checkFk = computeForwardKinematics(placements, checkJoints, transmissions);
      const checkPose = computeEndEffectorWorldPose(
        placements,
        checkFk.effectiveLocalTransforms,
        ee,
      )!;
      const err = Math.hypot(
        checkPose.position[0] - targetPose.position[0],
        checkPose.position[1] - targetPose.position[1],
        checkPose.position[2] - targetPose.position[2],
      );
      expect(err).toBeLessThan(0.0005);
    }
  });

  it('returns closest reachable pose for unreachable 3D target on 2-DOF rev_A', () => {
    const { placements, joints, transmissions } = loadRealSetup();
    const ee = getDefaultEndEffector(placements, joints, transmissions)!;

    const target: Vec3 = [0.5, -0.5, 0.4];
    const initFk = computeForwardKinematics(placements, joints, transmissions);
    const initPos = computeEndEffectorWorldPose(placements, initFk.effectiveLocalTransforms, ee)!
      .position;
    const initErr = Math.hypot(
      target[0] - initPos[0],
      target[1] - initPos[1],
      target[2] - initPos[2],
    );

    const res = solveInverseKinematics({
      placements,
      joints,
      transmissions,
      endEffector: ee,
      targetPositionWorld: target,
      options: { multiStart: true },
    });

    expect(res.status).toBe('unreachable');
    expect(res.reachable).toBe(false);
    expect(Number.isFinite(res.solvedMotorAnglesRad.J1!)).toBe(true);
    expect(Number.isFinite(res.solvedMotorAnglesRad.J2!)).toBe(true);
    expect(res.positionErrorM).toBeLessThan(initErr);
  });

  it('clamps active joints to configured limits and reports limit_clamped', () => {
    const { placements, joints, transmissions } = loadRealSetup();
    const ee = getDefaultEndEffector(placements, joints, transmissions)!;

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

    const res = solveInverseKinematics({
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

  it('stays stable and finite near J1 axis singularity', () => {
    const { placements, joints, transmissions } = loadRealSetup();
    const ee = getDefaultEndEffector(placements, joints, transmissions)!;

    // Target nearly directly above the J1 axis
    const res = solveInverseKinematics({
      placements,
      joints,
      transmissions,
      endEffector: ee,
      targetPositionWorld: [0.001, -0.002, 0.35],
    });

    expect(Number.isFinite(res.positionErrorM)).toBe(true);
    expect(Number.isFinite(res.solvedMotorAnglesRad.J1!)).toBe(true);
    expect(Number.isFinite(res.solvedMotorAnglesRad.J2!)).toBe(true);
  });

  it('scales automatically to a synthetic 4-DOF serial chain without mutating placements', () => {
    const { placements, joints, transmissions, endEffector } = buildSynthetic4DofArm();
    const snapshot = JSON.stringify(placements);

    expect(getDrivingJointIds(endEffector.componentId, placements, joints, transmissions)).toEqual([
      'J1',
      'J2',
      'J3',
      'J4',
    ]);

    const targetPoseJoints: Record<JointId, JointDef> = {
      ...joints,
      J1: { ...joints.J1, motorAngleRad: (40 * DEG - joints.J1.zeroOffset) * 11 * joints.J1.direction },
      J2: { ...joints.J2, motorAngleRad: (-35 * DEG - joints.J2.zeroOffset) * 22 * joints.J2.direction },
      J3: { ...joints.J3, motorAngleRad: (55 * DEG - joints.J3.zeroOffset) * 15 * joints.J3.direction },
      J4: { ...joints.J4, motorAngleRad: (-25 * DEG - joints.J4.zeroOffset) * 8 * joints.J4.direction },
    };
    const targetFk = computeForwardKinematics(placements, targetPoseJoints, transmissions);
    const targetPos = computeEndEffectorWorldPose(
      placements,
      targetFk.effectiveLocalTransforms,
      endEffector,
    )!.position;

    const res = solveInverseKinematics({
      placements,
      joints,
      transmissions,
      endEffector,
      targetPositionWorld: targetPos,
      options: { multiStart: true },
    });

    expect(res.activeJointIds).toEqual(['J1', 'J2', 'J3', 'J4']);
    expect(res.status).toBe('reached');
    expect(res.reachable).toBe(true);
    expect(res.positionErrorM).toBeLessThan(0.0005);
    expect(JSON.stringify(placements)).toBe(snapshot);
  });

  it('guards non-driven and missing components', () => {
    const { placements, joints, transmissions } = loadRealSetup();
    const nonDriven = solveInverseKinematics({
      placements,
      joints,
      transmissions,
      endEffector: {
        componentId: 'current_assembly/base_assembly/bottom_plate',
        localOffset: [0, 0, 0],
      },
      targetPositionWorld: [0.1, 0, 0.2],
    });
    expect(nonDriven.status).toBe('no_driving_joints');
    expect(nonDriven.reachable).toBe(false);

    const missing = solveInverseKinematics({
      placements,
      joints,
      transmissions,
      endEffector: { componentId: 'does/not/exist', localOffset: [0, 0, 0] },
      targetPositionWorld: [0.1, 0, 0.2],
    });
    expect(missing.status).toBe('invalid_end_effector');
    expect(missing.reachable).toBe(false);
  });
});
