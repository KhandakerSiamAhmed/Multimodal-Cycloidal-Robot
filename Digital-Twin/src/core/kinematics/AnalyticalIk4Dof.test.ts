import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import * as THREE from 'three';
import { describe, expect, it } from 'vitest';
import { buildPlacementsFromManifest, validateManifest } from '../../cad/CadImportManager';
import { createInitialState } from '../../state/useAppStore';
import {
  computeEndEffectorWorldPose,
  computeForwardKinematics,
  computePostFkWorldMatrix,
  createCadDefaultTransmissions,
  createDefaultJointsForAssembly,
} from './KinematicsEngine';
import {
  computeCurrentToolPitchRad,
  extract4DofGeometry,
  solveAnalytical4DofIk,
} from './AnalyticalIk4Dof';
import type { EndEffectorConfig, JointId, Vec3 } from '../types';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const REV_A_PATH = path.resolve(__dirname, '../../../public/models/current_assembly/rev_A/manifest.json');
const REV_B_PATH = path.resolve(__dirname, '../../../public/models/current_assembly/rev_B/manifest.json');
const REV_C_PATH = path.resolve(__dirname, '../../../public/models/current_assembly/rev_C/manifest.json');
const DEG = Math.PI / 180;
const GRIPPER_EE: EndEffectorConfig = {
  componentId: 'current_assembly/gripper_holder/gripper_mg_996_r',
  localOffset: [0, 0, 0],
};

function loadAssembly(manifestPath: string) {
  const manifest = validateManifest(JSON.parse(fs.readFileSync(manifestPath, 'utf8')));
  const { placements } = buildPlacementsFromManifest(manifest);
  const init = createInitialState();
  const transmissions = { ...init.transmissions, ...createCadDefaultTransmissions(placements) };
  const joints = { ...init.joints, ...createDefaultJointsForAssembly(placements) };
  return { placements, joints, transmissions };
}

function fkTargetAndPitch(
  placements: ReturnType<typeof loadAssembly>['placements'],
  joints: ReturnType<typeof loadAssembly>['joints'],
  transmissions: ReturnType<typeof loadAssembly>['transmissions'],
  anglesDeg: [number, number, number, number],
  ee: EndEffectorConfig = GRIPPER_EE,
) {
  const ids: JointId[] = ['J1', 'J2', 'J3', 'J4'];
  const posed = { ...joints };
  for (let i = 0; i < 4; i++) {
    const jid = ids[i];
    const tx = transmissions[posed[jid].transmissionId!];
    posed[jid] = {
      ...posed[jid],
      motorAngleRad: anglesDeg[i] * DEG * tx.ratio * posed[jid].direction + posed[jid].zeroOffset,
    };
  }
  const fk = computeForwardKinematics(placements, posed, transmissions);
  const pose = computeEndEffectorWorldPose(placements, fk.effectiveLocalTransforms, ee)!;
  const j4Origin = fk.jointWorldAxes.find((a) => a.jointId === 'J4')!.originWorld;
  const toolVec = new THREE.Vector3(
    pose.position[0] - j4Origin[0],
    pose.position[1] - j4Origin[1],
    pose.position[2] - j4Origin[2],
  );
  const toolPitchRad = computeCurrentToolPitchRad(placements, posed, transmissions, ee)!;
  return { posed, position: pose.position as Vec3, j4Origin, toolVec, toolPitchRad };
}

describe('AnalyticalIk4Dof (rev_C R⊥R∥R∥R)', () => {
  it('extracts exact CAD link lengths for rev_C gripper TCP and returns null without wrist lever arm', () => {
    const revC = loadAssembly(REV_C_PATH);
    const geom = extract4DofGeometry(revC.placements, revC.joints, revC.transmissions, GRIPPER_EE);
    expect(geom).not.toBeNull();
    expect(geom!.jointIds).toEqual(['J1', 'J2', 'J3', 'J4']);
    expect(geom!.link1LengthM * 1000).toBeCloseTo(233.96, 1);
    expect(geom!.link2LengthM * 1000).toBeCloseTo(114.22, 1);
    expect(geom!.link3LengthM * 1000).toBeCloseTo(70.56, 1);
    expect(geom!.lateralOffsetM * 1000).toBeCloseTo(-7.18, 1);
    expect(geom!.maxReachM * 1000).toBeCloseTo(418.74, 1);
    expect(geom!.minReachM * 1000).toBeCloseTo(49.18, 1);

    // servo_horn origin sits on J4 pivot (L3 = 0) -> must fall back to 3-DOF
    expect(
      extract4DofGeometry(revC.placements, revC.joints, revC.transmissions, {
        componentId: 'current_assembly/servo_horn',
        localOffset: [0, 0, 0],
      }),
    ).toBeNull();

    // rev_A and rev_B must return null
    const revA = loadAssembly(REV_A_PATH);
    expect(
      extract4DofGeometry(revA.placements, revA.joints, revA.transmissions, {
        componentId: 'current_assembly/shoulder_assembly/2020',
        localOffset: [0, 0, 0],
      }),
    ).toBeNull();

    const revB = loadAssembly(REV_B_PATH);
    expect(
      extract4DofGeometry(revB.placements, revB.joints, revB.transmissions, {
        componentId: 'current_assembly/servo_horn',
        localOffset: [0, 0, 0],
      }),
    ).toBeNull();
  });

  it('recovers exact FK→IK round-trip poses across diverse 4-DOF configurations', () => {
    const { placements, joints, transmissions } = loadAssembly(REV_C_PATH);
    const poses: Array<[number, number, number, number]> = [
      [0, 0, 0, 0],
      [35, -20, 45, -30],
      [-60, 25, -55, 50],
      [110, -40, 70, -80],
      [-135, -15, -35, 25],
    ];

    for (const q of poses) {
      const sample = fkTargetAndPitch(placements, joints, transmissions, q);
      const res = solveAnalytical4DofIk({
        placements,
        joints,
        transmissions,
        endEffector: GRIPPER_EE,
        targetPositionWorld: sample.position,
        options: { pitchMode: 'auto' },
      });

      expect(res.solverUsed).toBe('analytical_4dof');
      expect(res.activeJointIds).toEqual(['J1', 'J2', 'J3', 'J4']);
      expect(res.status).toBe('reached');
      expect(res.reachable).toBe(true);
      expect(res.positionErrorM).toBeLessThan(0.0005);
      expect(res.branches?.length).toBeGreaterThanOrEqual(2);
    }
  });

  it('honors fixed tool pitch (0° horizontal, -90° straight DOWN, +90° straight UP, +45°)', () => {
    const { placements, joints, transmissions } = loadAssembly(REV_C_PATH);
    const target: Vec3 = [0.18, -0.18, 0.22];

    for (const pitchDeg of [0, -90, 90, 45]) {
      const res = solveAnalytical4DofIk({
        placements,
        joints,
        transmissions,
        endEffector: GRIPPER_EE,
        targetPositionWorld: target,
        options: { pitchMode: 'fixed', targetPitchRad: pitchDeg * DEG },
      });

      expect(res.status, `pitch ${pitchDeg}°`).toBe('reached');
      expect(res.positionErrorM).toBeLessThan(0.0005);
      expect((res.achievedToolPitchRad! * 180) / Math.PI).toBeCloseTo(pitchDeg, 1);

      // Verify actual 3D world direction of J4 -> TCP link matches World Z sign
      const solved = { ...joints };
      for (const jid of ['J1', 'J2', 'J3', 'J4'] as const) {
        solved[jid] = { ...solved[jid], motorAngleRad: res.solvedMotorAnglesRad[jid]! };
      }
      const fk = computeForwardKinematics(placements, solved, transmissions);
      const j4Pos = fk.jointWorldAxes.find((a) => a.jointId === 'J4')!.originWorld;
      const tcpPos = computeEndEffectorWorldPose(placements, fk.effectiveLocalTransforms, GRIPPER_EE)!
        .position;
      // Verify actual 3D longitudinal body axis (GripperHolder L local +Y) matches requested pitch
      const holderMat = computePostFkWorldMatrix(
        'current_assembly/gripper_holder/gripper_holder_l',
        placements,
        fk.effectiveLocalTransforms,
      );
      const fwd = new THREE.Vector3(0, 1, 0).transformDirection(holderMat).normalize();
      expect(fwd.z).toBeCloseTo(Math.sin(pitchDeg * DEG), 3);
    }
  });

  it('reaches targets beyond 3-DOF reach (L1+L2 < R < L1+L2+L3) by extending J4 in auto pitch mode', () => {
    const { placements, joints, transmissions } = loadAssembly(REV_C_PATH);
    const geom = extract4DofGeometry(placements, joints, transmissions, GRIPPER_EE)!;
    const fk0 = computeForwardKinematics(placements, joints, transmissions);
    const p2 = fk0.jointWorldAxes.find((a) => a.jointId === 'J2')!.originWorld;

    // 395 mm radial distance: strictly > L1+L2 (~348.2 mm) and < L1+L2+L3 (~418.7 mm)
    const target: Vec3 = [p2[0] + 0.395, p2[1] + geom.lateralOffsetM, p2[2]];
    const res = solveAnalytical4DofIk({
      placements,
      joints,
      transmissions,
      endEffector: GRIPPER_EE,
      targetPositionWorld: target,
      options: { pitchMode: 'auto' },
    });

    expect(res.status).toBe('reached');
    expect(res.reachable).toBe(true);
    expect(res.positionErrorM).toBeLessThan(0.0005);
  });

  it('reports unreachable with finite closest pose when target exceeds max reach', () => {
    const { placements, joints, transmissions } = loadAssembly(REV_C_PATH);
    const target: Vec3 = [0.6, 0.0, 0.3];
    const res = solveAnalytical4DofIk({
      placements,
      joints,
      transmissions,
      endEffector: GRIPPER_EE,
      targetPositionWorld: target,
      options: { pitchMode: 'auto' },
    });

    expect(res.status).toBe('unreachable');
    expect(res.reachable).toBe(false);
    expect(res.positionErrorM).toBeGreaterThan(0.1);
    for (const jid of ['J1', 'J2', 'J3', 'J4'] as const) {
      expect(Number.isFinite(res.solvedMotorAnglesRad[jid]!)).toBe(true);
    }
  });

  it('sweeps feasible pitch in auto mode to satisfy J4 limits and reports limit_clamped when blocked', () => {
    const { placements, joints, transmissions } = loadAssembly(REV_C_PATH);
    // Limit J4 to [-60°, +60°]
    const limitedJoints = {
      ...joints,
      J4: { ...joints.J4, limits: { min: -60 * DEG, max: 60 * DEG } },
    };

    const target: Vec3 = [0.22, -0.15, 0.25];
    const resAuto = solveAnalytical4DofIk({
      placements,
      joints: limitedJoints,
      transmissions,
      endEffector: GRIPPER_EE,
      targetPositionWorld: target,
      options: { pitchMode: 'auto' },
    });
    expect(resAuto.status).toBe('reached');
    expect(resAuto.positionErrorM).toBeLessThan(0.0005);
    const j4Out = resAuto.solvedOutputAnglesRad.J4!;
    expect(j4Out).toBeGreaterThanOrEqual(-60 * DEG - 1e-5);
    expect(j4Out).toBeLessThanOrEqual(60 * DEG + 1e-5);

    // Impossible tight limit on J2 -> reports limit_clamped cleanly
    const tightJoints = {
      ...joints,
      J2: { ...joints.J2, limits: { min: -2 * DEG, max: 2 * DEG } },
    };
    const resClamped = solveAnalytical4DofIk({
      placements,
      joints: tightJoints,
      transmissions,
      endEffector: GRIPPER_EE,
      targetPositionWorld: [0.05, -0.05, 0.50],
      options: { pitchMode: 'fixed', targetPitchRad: 0 },
    });
    expect(resClamped.status).toBe('limit_clamped');
    expect(resClamped.clampedJointIds.length).toBeGreaterThan(0);
  });

  it('selects wrapped 2πk in-range representative when joint limits are shifted (e.g. [0°, 360°])', () => {
    const { placements, joints, transmissions } = loadAssembly(REV_C_PATH);
    const sample = fkTargetAndPitch(placements, joints, transmissions, [-45, -20, 40, -15]);
    const shiftedJoints = {
      ...joints,
      J1: { ...joints.J1, limits: { min: 0, max: 360 * DEG } },
    };

    const res = solveAnalytical4DofIk({
      placements,
      joints: shiftedJoints,
      transmissions,
      endEffector: GRIPPER_EE,
      targetPositionWorld: sample.position,
      options: { pitchMode: 'fixed', targetPitchRad: sample.toolPitchRad },
    });

    expect(res.status).toBe('reached');
    expect(res.positionErrorM).toBeLessThan(0.0005);
    const j1Out = res.solvedOutputAnglesRad.J1!;
    expect(j1Out).toBeGreaterThanOrEqual(-1e-5);
    expect(j1Out).toBeLessThanOrEqual(360 * DEG + 1e-5);
  });

  it('returns multiple exact branches and honors explicit branch indices', () => {
    const { placements, joints, transmissions } = loadAssembly(REV_C_PATH);
    const sample = fkTargetAndPitch(placements, joints, transmissions, [25, -20, 40, -15]);
    const res = solveAnalytical4DofIk({
      placements,
      joints,
      transmissions,
      endEffector: GRIPPER_EE,
      targetPositionWorld: sample.position,
      options: { pitchMode: 'fixed', targetPitchRad: sample.toolPitchRad },
    });

    expect(res.branches).toBeDefined();
    expect(res.branches!.length).toBeGreaterThanOrEqual(2);
    for (let i = 0; i < res.branches!.length; i++) {
      const bi = solveAnalytical4DofIk({
        placements,
        joints,
        transmissions,
        endEffector: GRIPPER_EE,
        targetPositionWorld: sample.position,
        options: {
          pitchMode: 'fixed',
          targetPitchRad: sample.toolPitchRad,
          branchPreference: i as 0 | 1 | 2 | 3,
        },
      });
      expect(bi.selectedBranchIndex).toBe(i);
      expect(bi.positionErrorM).toBeLessThan(0.0005);
    }
  });
});
