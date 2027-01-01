import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import * as THREE from 'three';
import { describe, expect, it } from 'vitest';
import { buildPlacementsFromManifest, validateManifest } from '../../cad/CadImportManager';
import { createInitialState } from '../../state/useAppStore';
import {
  computeForwardKinematics,
  computePostFkWorldMatrix,
  createCadDefaultTransmissions,
  createDefaultJointsForAssembly,
} from './KinematicsEngine';
import {
  computeJ4GroundPitchRad,
  extractJ4OrientationFrame,
  solveJ4ForGroundPitch,
} from './J4OrientationLock';
import type { JointDef, JointId } from '../types';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const REV_A_PATH = path.resolve(__dirname, '../../../public/models/current_assembly/rev_A/manifest.json');
const REV_B_PATH = path.resolve(__dirname, '../../../public/models/current_assembly/rev_B/manifest.json');
const REV_C_PATH = path.resolve(__dirname, '../../../public/models/current_assembly/rev_C/manifest.json');
const DEG = Math.PI / 180;

function loadAssembly(manifestPath: string) {
  const manifest = validateManifest(JSON.parse(fs.readFileSync(manifestPath, 'utf8')));
  const { placements } = buildPlacementsFromManifest(manifest);
  const init = createInitialState();
  const transmissions = { ...init.transmissions, ...createCadDefaultTransmissions(placements) };
  const joints = { ...init.joints, ...createDefaultJointsForAssembly(placements) };
  return { placements, joints, transmissions };
}

function setPoseDeg(
  joints: Record<JointId, JointDef>,
  transmissions: ReturnType<typeof loadAssembly>['transmissions'],
  anglesDeg: [number, number, number, number],
): Record<JointId, JointDef> {
  const ids: JointId[] = ['J1', 'J2', 'J3', 'J4'];
  const next = { ...joints };
  for (let i = 0; i < 4; i++) {
    const jid = ids[i];
    const tx = transmissions[next[jid].transmissionId!];
    next[jid] = {
      ...next[jid],
      motorAngleRad: anglesDeg[i] * DEG * tx.ratio * next[jid].direction + next[jid].zeroOffset,
    };
  }
  return next;
}

describe('J4OrientationLock', () => {
  it('extracts ground pitch frame on rev_C (+10.12° at Home) and rev_B, returns null on rev_A', () => {
    const revC = loadAssembly(REV_C_PATH);
    const frameC = extractJ4OrientationFrame(revC.placements, revC.joints, revC.transmissions);
    expect(frameC).not.toBeNull();
    const homePitchDeg = (computeJ4GroundPitchRad(revC.placements, revC.joints, revC.transmissions)! * 180) / Math.PI;
    expect(homePitchDeg).toBeCloseTo(10.12, 1);

    const revB = loadAssembly(REV_B_PATH);
    expect(extractJ4OrientationFrame(revB.placements, revB.joints, revB.transmissions)).not.toBeNull();

    const revA = loadAssembly(REV_A_PATH);
    expect(extractJ4OrientationFrame(revA.placements, revA.joints, revA.transmissions)).toBeNull();
  });

  it('locks GripperHolder L body faces exactly parallel (0°), perpendicular (±90°), and angled across J1–J3 poses', () => {
    const { placements, joints, transmissions } = loadAssembly(REV_C_PATH);
    const poses: Array<[number, number, number, number]> = [
      [0, 0, 0, 0],
      [40, -25, 55, 0],
      [-75, 30, -60, 0],
      [120, -45, 70, 0],
    ];
    const targetsDeg = [0, -90, 90, -45, 35, 180];

    for (const q of poses) {
      const posed = setPoseDeg(joints, transmissions, q);
      for (const deg of targetsDeg) {
        const sol = solveJ4ForGroundPitch(placements, posed, transmissions, deg * DEG)!;
        expect(sol).not.toBeNull();
        expect(sol.clampedToLimit).toBeNull();
        const achievedDeg = (sol.achievedGroundPitchRad * 180) / Math.PI;
        if (Math.abs(deg) === 180) {
          expect(Math.abs(achievedDeg)).toBeCloseTo(180, 2);
        } else {
          expect(achievedDeg).toBeCloseTo(deg, 2);
        }

        const locked = {
          ...posed,
          J4: { ...posed.J4, motorAngleRad: sol.motorAngleRad },
        };
        const fk = computeForwardKinematics(placements, locked, transmissions);
        const mat = computePostFkWorldMatrix(
          'current_assembly/gripper_holder/gripper_holder_l',
          placements,
          fk.effectiveLocalTransforms,
        );
        const fwd = new THREE.Vector3(0, 1, 0).transformDirection(mat).normalize();
        const up = new THREE.Vector3(0, 0, 1).transformDirection(mat).normalize();

        expect(fwd.z, `pose ${q} target ${deg}° fwd.z`).toBeCloseTo(Math.sin(deg * DEG), 4);
        expect(up.z, `pose ${q} target ${deg}° up.z`).toBeCloseTo(Math.cos(deg * DEG), 4);
      }
    }
  });

  it('picks wrapped in-range representative and clamps cleanly when J4.limits blocks the target', () => {
    const { placements, joints, transmissions } = loadAssembly(REV_C_PATH);
    // Target 0° with J2 = -25°, J3 = +55° needs J4 ≈ -40.12° (within [-90°, +90°])
    const posed = setPoseDeg(joints, transmissions, [0, -25, 55, 0]);
    const limited = {
      ...posed,
      J4: { ...posed.J4, limits: { min: -90 * DEG, max: 90 * DEG } },
    };
    const inRangeSol = solveJ4ForGroundPitch(placements, limited, transmissions, 0)!;
    expect(inRangeSol.clampedToLimit).toBeNull();
    expect(inRangeSol.outputAngleRad).toBeGreaterThanOrEqual(-90 * DEG);
    expect(inRangeSol.outputAngleRad).toBeLessThanOrEqual(90 * DEG);
    expect((inRangeSol.achievedGroundPitchRad * 180) / Math.PI).toBeCloseTo(0, 2);

    // Impossible tight limit [0°, 5°] -> target -90° needs rawT4 ≈ +70°, clamps to max limit (5°)
    const tight = {
      ...posed,
      J4: { ...posed.J4, limits: { min: 0, max: 5 * DEG } },
    };
    const clampedSol = solveJ4ForGroundPitch(placements, tight, transmissions, -90 * DEG)!;
    expect(clampedSol.clampedToLimit).toBe('max');
    expect(clampedSol.outputAngleRad).toBeCloseTo(5 * DEG, 6);
  });
});
