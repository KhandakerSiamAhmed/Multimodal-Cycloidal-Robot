import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import * as THREE from 'three';
import { describe, expect, it } from 'vitest';
import { buildPlacementsFromManifest, validateManifest } from '../../cad/CadImportManager';
import { createInitialState } from '../../state/useAppStore';
import { composeLocalMatrix } from '../assembly/transforms';
import {
  computeForwardKinematics,
  computeJointOutput,
  computePostFkWorldMatrix,
  createCadDefaultTransmissions,
  createDefaultJointsForAssembly,
  createRevADefaultJoints,
} from './KinematicsEngine';
import type { ComponentPlacement, LocalTransform } from '../types';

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

function postFkWorldPos(
  id: string,
  placements: Record<string, ComponentPlacement>,
  overrides: Record<string, LocalTransform>,
): THREE.Vector3 {
  const chain: LocalTransform[] = [];
  let curr: string | null = id;
  while (curr !== null) {
    chain.push(overrides[curr] ?? placements[curr].localTransform);
    curr = placements[curr].parentId;
  }
  const world = new THREE.Matrix4().identity();
  for (let i = chain.length - 1; i >= 0; i--) {
    world.multiply(composeLocalMatrix(chain[i]));
  }
  return new THREE.Vector3().setFromMatrixPosition(world);
}

describe('KinematicsEngine (rev_A)', () => {
  it('moves shoulder_assembly and base output_carrier on J1 without moving stationary base parts', () => {
    const { placements, joints, transmissions } = loadRealSetup();
    const zero = computeForwardKinematics(placements, joints, transmissions);

    joints.J1 = { ...joints.J1, motorAngleRad: 360 * DEG };
    const fk = computeForwardKinematics(placements, joints, transmissions);
    expect(fk.jointStates.J1.outputAngleRad / DEG).toBeCloseTo(360 / 11, 4);

    // Stationary base parts untouched
    expect(fk.effectiveLocalTransforms['current_assembly/base_assembly/bottom_plate']).toBeUndefined();
    expect(fk.effectiveLocalTransforms['current_assembly/base_assembly/top_plate']).toBeUndefined();
    expect(fk.effectiveLocalTransforms['current_assembly/base_assembly/shaft']).toBeUndefined();

    // Driven parts changed
    expect(fk.effectiveLocalTransforms['current_assembly/shoulder_assembly']).toBeDefined();
    expect(fk.effectiveLocalTransforms['current_assembly/base_assembly/full/output_carrier']).toBeDefined();

    // World Z height of shoulder assembly stays constant during J1 rotation around World +Z
    const pBefore = postFkWorldPos('current_assembly/shoulder_assembly', placements, zero.effectiveLocalTransforms);
    const pAfter = postFkWorldPos('current_assembly/shoulder_assembly', placements, fk.effectiveLocalTransforms);
    expect(pAfter.z).toBeCloseTo(pBefore.z, 5);
    expect(Math.hypot(pAfter.x - pBefore.x, pAfter.y - pBefore.y)).toBeGreaterThan(0.005);
  });

  it('moves 2020_mount_new, 2020, and output_carrier_shoulder rigidly on J2 without moving housing', () => {
    const { placements, joints, transmissions } = loadRealSetup();
    const zero = computeForwardKinematics(placements, joints, transmissions);

    joints.J2 = { ...joints.J2, motorAngleRad: 360 * DEG };
    const fk = computeForwardKinematics(placements, joints, transmissions);
    expect(fk.jointStates.J2.outputAngleRad / DEG).toBeCloseTo(360 / 22, 4);

    // Stationary parts untouched
    expect(fk.effectiveLocalTransforms['current_assembly/shoulder_assembly/shoulder_gear_mount']).toBeUndefined();
    expect(fk.effectiveLocalTransforms['current_assembly/shoulder_assembly/motor_assembly']).toBeUndefined();
    expect(fk.effectiveLocalTransforms['current_assembly/base_assembly']).toBeUndefined();

    // Distance between 2020_mount_new and 2020 stays rigid
    const m0 = postFkWorldPos('current_assembly/shoulder_assembly/2020_mount_new', placements, zero.effectiveLocalTransforms);
    const e0 = postFkWorldPos('current_assembly/shoulder_assembly/2020', placements, zero.effectiveLocalTransforms);
    const m1 = postFkWorldPos('current_assembly/shoulder_assembly/2020_mount_new', placements, fk.effectiveLocalTransforms);
    const e1 = postFkWorldPos('current_assembly/shoulder_assembly/2020', placements, fk.effectiveLocalTransforms);
    expect(m1.distanceTo(e1)).toBeCloseTo(m0.distanceTo(e0), 5);
    expect(e1.distanceTo(e0)).toBeGreaterThan(0.01);
  });

  it('rotates J2 world axis when J1 rotates', () => {
    const { placements, joints, transmissions } = loadRealSetup();
    const zero = computeForwardKinematics(placements, joints, transmissions);
    const j2Axis0 = zero.jointWorldAxes.find((a) => a.jointId === 'J2')!;

    joints.J1 = { ...joints.J1, motorAngleRad: 11 * 90 * DEG }; // 90° output on 11:1
    const rotated = computeForwardKinematics(placements, joints, transmissions);
    const j2Axis1 = rotated.jointWorldAxes.find((a) => a.jointId === 'J2')!;

    const dot =
      j2Axis0.axisWorld[0] * j2Axis1.axisWorld[0] +
      j2Axis0.axisWorld[1] * j2Axis1.axisWorld[1] +
      j2Axis0.axisWorld[2] * j2Axis1.axisWorld[2];
    expect(dot).toBeCloseTo(0, 4); // 90° rotation -> orthogonal
  });

  it('leaves unconfigured J3/J4 inactive and enforces limits only when configured', () => {
    const { joints, transmissions } = loadRealSetup();
    expect(computeJointOutput(joints.J3, transmissions).configured).toBe(false);
    expect(computeJointOutput(joints.J4, transmissions).configured).toBe(false);

    // Continuous when limits == null
    const unlimited = computeJointOutput(
      { ...joints.J1, motorAngleRad: 11 * 540 * DEG, limits: null },
      transmissions,
    );
    expect(unlimited.outputAngleRad / DEG).toBeCloseTo(540, 4);
    expect(unlimited.clampedToLimit).toBeNull();

    // Clamped when limits set
    const limited = computeJointOutput(
      { ...joints.J1, motorAngleRad: 11 * 120 * DEG, limits: { min: -45 * DEG, max: 45 * DEG } },
      transmissions,
    );
    expect(limited.outputAngleRad / DEG).toBeCloseTo(45, 4);
    expect(limited.clampedToLimit).toBe('max');
  });
});

describe('KinematicsEngine (rev_B 4-DOF)', () => {
  const revBManifestPath = path.resolve(
    __dirname,
    '../../../public/models/current_assembly/rev_B/manifest.json',
  );

  function loadRevBSetup() {
    const manifest = validateManifest(JSON.parse(fs.readFileSync(revBManifestPath, 'utf8')));
    const { placements } = buildPlacementsFromManifest(manifest);
    const init = createInitialState();
    const transmissions = { ...init.transmissions, ...createCadDefaultTransmissions(placements) };
    const defaults = createDefaultJointsForAssembly(placements);
    const joints = { ...init.joints, ...defaults };
    return { placements, joints, transmissions };
  }

  it('configures J1–J4 dynamically with exact CAD axes and ratios', () => {
    const { joints, transmissions } = loadRevBSetup();
    expect(transmissions.TX_BASE).toMatchObject({ ratio: 11, verified: true });
    expect(transmissions.TX_SHOULDER).toMatchObject({ ratio: 22, verified: true });
    expect(transmissions.TX_ELBOW).toMatchObject({ ratio: 22, verified: false });
    expect(transmissions.TX_WRIST).toMatchObject({ ratio: 1, verified: false });

    for (const jid of ['J1', 'J2', 'J3', 'J4'] as const) {
      expect(joints[jid].status).toBe('provisional');
      expect(joints[jid].origin).toBeDefined();
      expect(joints[jid].axis).toBeDefined();
    }
  });

  it('preserves exact rigid-body distances across sibling links at combined 4-DOF pose', () => {
    const { placements, joints, transmissions } = loadRevBSetup();
    const zero = computeForwardKinematics(placements, joints, transmissions);

    const movedJoints = {
      ...joints,
      J1: { ...joints.J1, motorAngleRad: 45 * DEG * 11 },
      J2: { ...joints.J2, motorAngleRad: -25 * DEG * 22 },
      J3: { ...joints.J3, motorAngleRad: 50 * DEG * 22 },
      J4: { ...joints.J4, motorAngleRad: -35 * DEG * 1 },
    };
    const fk = computeForwardKinematics(placements, movedJoints, transmissions);

    expect(fk.jointStates.J1.outputAngleRad / DEG).toBeCloseTo(45, 4);
    expect(fk.jointStates.J2.outputAngleRad / DEG).toBeCloseTo(-25, 4);
    expect(fk.jointStates.J3.outputAngleRad / DEG).toBeCloseTo(50, 4);
    expect(fk.jointStates.J4.outputAngleRad / DEG).toBeCloseTo(-35, 4);

    // Link 0 stationary
    expect(fk.effectiveLocalTransforms['current_assembly/base_assembly/bottom_plate']).toBeUndefined();
    expect(fk.effectiveLocalTransforms['current_assembly/base_assembly/top_plate']).toBeUndefined();

    // Helper: check pairwise distance preservation
    const checkRigidGroup = (ids: string[]) => {
      for (let i = 0; i < ids.length; i++) {
        for (let j = i + 1; j < ids.length; j++) {
          const pA0 = postFkWorldPos(ids[i], placements, zero.effectiveLocalTransforms);
          const pB0 = postFkWorldPos(ids[j], placements, zero.effectiveLocalTransforms);
          const pA1 = postFkWorldPos(ids[i], placements, fk.effectiveLocalTransforms);
          const pB1 = postFkWorldPos(ids[j], placements, fk.effectiveLocalTransforms);
          expect(pA1.distanceTo(pB1)).toBeCloseTo(pA0.distanceTo(pB0), 5);
        }
      }
    };

    // Link 2 (upper arm + J3 drive)
    checkRigidGroup([
      'current_assembly/shoulder_assembly/2020',
      'current_assembly/j_3_gear/j_3_base',
      'current_assembly/j_3_motor_assembly',
    ]);

    // Link 3 (forearm + wrist housing)
    checkRigidGroup([
      'current_assembly/j_3_gear/j_3_output_carrier',
      'current_assembly/j_3_2020',
      'current_assembly/wrist_mount/mg_996_r_v_2',
      'current_assembly/wrist_servo_cover',
      'current_assembly/6000_zz',
    ]);

    // Link 4 (servo horn stays pinned to J4 pivot origin on mg_996_r_v_2)
    const j4AxisMoved = fk.jointWorldAxes.find((a) => a.jointId === 'J4')!;
    const hornPos = new THREE.Vector3().setFromMatrixPosition(
      computePostFkWorldMatrix('current_assembly/servo_horn', placements, fk.effectiveLocalTransforms),
    );
    expect(
      hornPos.distanceTo(
        new THREE.Vector3(j4AxisMoved.originWorld[0], j4AxisMoved.originWorld[1], j4AxisMoved.originWorld[2]),
      ),
    ).toBeLessThan(1e-4);

    // Parallel pitch axes J2, J3, J4 remain parallel after full 4-DOF motion
    const ax2 = fk.jointWorldAxes.find((a) => a.jointId === 'J2')!.axisWorld;
    const ax3 = fk.jointWorldAxes.find((a) => a.jointId === 'J3')!.axisWorld;
    const ax4 = fk.jointWorldAxes.find((a) => a.jointId === 'J4')!.axisWorld;
    const dot23 = ax2[0] * ax3[0] + ax2[1] * ax3[1] + ax2[2] * ax3[2];
    const dot24 = ax2[0] * ax4[0] + ax2[1] * ax4[1] + ax2[2] * ax4[2];
    expect(dot23).toBeCloseTo(1, 4);
    expect(dot24).toBeCloseTo(1, 4);
  });
});

describe('KinematicsEngine (rev_C 4-DOF + J4 gripper holder)', () => {
  const revCManifestPath = path.resolve(
    __dirname,
    '../../../public/models/current_assembly/rev_C/manifest.json',
  );

  function loadRevCSetup() {
    const manifest = validateManifest(JSON.parse(fs.readFileSync(revCManifestPath, 'utf8')));
    const { placements } = buildPlacementsFromManifest(manifest);
    const init = createInitialState();
    const transmissions = { ...init.transmissions, ...createCadDefaultTransmissions(placements) };
    const defaults = createDefaultJointsForAssembly(placements);
    const joints = { ...init.joints, ...defaults };
    return { placements, joints, transmissions };
  }

  it('configures J1–J4 provisional with parallel pitch axes and wires gripper_holder into J4', () => {
    const { joints, transmissions } = loadRevCSetup();
    for (const jid of ['J1', 'J2', 'J3', 'J4'] as const) {
      expect(joints[jid].status).toBe('provisional');
      expect(joints[jid].origin).toBeDefined();
      expect(joints[jid].axis).toBeDefined();
    }
    expect(joints.J4.childComponentId).toBe('current_assembly/servo_horn');
    expect(joints.J4.additionalDrivenIds).toContain('current_assembly/gripper_holder');
    expect(joints.J1.additionalDrivenIds).toContain('current_assembly/gripper_holder');
    expect(joints.J2.additionalDrivenIds).toContain('current_assembly/gripper_holder');
    expect(joints.J3.additionalDrivenIds).toContain('current_assembly/gripper_holder');

    const { placements } = loadRevCSetup();
    const fk0 = computeForwardKinematics(placements, joints, transmissions);
    const ax2 = fk0.jointWorldAxes.find((a) => a.jointId === 'J2')!.axisWorld;
    const ax3 = fk0.jointWorldAxes.find((a) => a.jointId === 'J3')!.axisWorld;
    const ax4 = fk0.jointWorldAxes.find((a) => a.jointId === 'J4')!.axisWorld;
    const dot23 = ax2[0] * ax3[0] + ax2[1] * ax3[1] + ax2[2] * ax3[2];
    const dot24 = ax2[0] * ax4[0] + ax2[1] * ax4[1] + ax2[2] * ax4[2];
    expect(dot23).toBeCloseTo(1, 4);
    expect(dot24).toBeCloseTo(1, 4);
  });

  it('moves gripper_holder rigidly with servo_horn on J4 while leaving Link 3 stationary', () => {
    const { placements, joints, transmissions } = loadRevCSetup();
    const zero = computeForwardKinematics(placements, joints, transmissions);

    // Rotate J4 alone
    const j4OnlyJoints = {
      ...joints,
      J4: { ...joints.J4, motorAngleRad: -40 * DEG * 1 },
    };
    const fkJ4 = computeForwardKinematics(placements, j4OnlyJoints, transmissions);

    for (const stationaryId of [
      'current_assembly/wrist_mount',
      'current_assembly/wrist_servo_cover',
      'current_assembly/6000_zz',
    ]) {
      const p0 = postFkWorldPos(stationaryId, placements, zero.effectiveLocalTransforms);
      const p1 = postFkWorldPos(stationaryId, placements, fkJ4.effectiveLocalTransforms);
      expect(p1.distanceTo(p0), stationaryId).toBeLessThan(1e-6);
    }
    expect(fkJ4.effectiveLocalTransforms['current_assembly/gripper_holder']).toBeDefined();

    const g0 = postFkWorldPos(
      'current_assembly/gripper_holder/gripper_mg_996_r',
      placements,
      zero.effectiveLocalTransforms,
    );
    const g1 = postFkWorldPos(
      'current_assembly/gripper_holder/gripper_mg_996_r',
      placements,
      fkJ4.effectiveLocalTransforms,
    );
    expect(g1.distanceTo(g0)).toBeGreaterThan(0.01);

    // Combined 4-DOF pose: Link 4 pairwise distances preserved
    const movedJoints = {
      ...joints,
      J1: { ...joints.J1, motorAngleRad: 45 * DEG * 11 },
      J2: { ...joints.J2, motorAngleRad: -25 * DEG * 22 },
      J3: { ...joints.J3, motorAngleRad: 50 * DEG * 22 },
      J4: { ...joints.J4, motorAngleRad: -35 * DEG * 1 },
    };
    const fk = computeForwardKinematics(placements, movedJoints, transmissions);

    const link4Ids = [
      'current_assembly/servo_horn',
      'current_assembly/gripper_holder/gripper_holder_l',
      'current_assembly/gripper_holder/gripper_holder_r',
      'current_assembly/gripper_holder/gripper_mg_996_r',
    ];
    for (let i = 0; i < link4Ids.length; i++) {
      for (let j = i + 1; j < link4Ids.length; j++) {
        const pA0 = postFkWorldPos(link4Ids[i], placements, zero.effectiveLocalTransforms);
        const pB0 = postFkWorldPos(link4Ids[j], placements, zero.effectiveLocalTransforms);
        const pA1 = postFkWorldPos(link4Ids[i], placements, fk.effectiveLocalTransforms);
        const pB1 = postFkWorldPos(link4Ids[j], placements, fk.effectiveLocalTransforms);
        expect(pA1.distanceTo(pB1)).toBeCloseTo(pA0.distanceTo(pB0), 5);
      }
    }
  });
});
