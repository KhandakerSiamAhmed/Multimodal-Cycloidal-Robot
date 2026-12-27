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
