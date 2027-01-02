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
  createRevADefaultJoints,
} from './KinematicsEngine';
import {
  createFastPoEFk,
  evaluateFastPoEFk,
  fastOutputToMotors,
  solveFastJ4ForGroundPitch,
} from './FastPoEFk';
import { solveJ4ForGroundPitch } from './J4OrientationLock';
import type { EndEffectorConfig, JointId, Vec3 } from '../types';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const MODELS_DIR = path.resolve(__dirname, '../../../public/models/current_assembly');

function makeRng(seed: number) {
  let s = seed | 0;
  return () => {
    s = (s * 1664525 + 1013904223) | 0;
    return (s >>> 0) / 0x100000000;
  };
}

function dist3(a: Vec3, b: Vec3): number {
  return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

function loadRevision(rev: 'rev_A' | 'rev_B' | 'rev_C', ee: EndEffectorConfig) {
  const manifest = validateManifest(
    JSON.parse(fs.readFileSync(path.join(MODELS_DIR, rev, 'manifest.json'), 'utf8')),
  );
  const { placements } = buildPlacementsFromManifest(manifest);
  const init = createInitialState();
  const transmissions =
    rev === 'rev_A'
      ? init.transmissions
      : { ...init.transmissions, ...createCadDefaultTransmissions(placements) };
  const joints =
    rev === 'rev_A'
      ? { ...init.joints, ...createRevADefaultJoints(placements) }
      : { ...init.joints, ...createDefaultJointsForAssembly(placements) };
  return { placements, joints, transmissions, ee };
}

describe('FastPoEFk', () => {
  const revisions: Array<{ rev: 'rev_A' | 'rev_B' | 'rev_C'; ee: EndEffectorConfig }> = [
    {
      rev: 'rev_A',
      ee: { componentId: 'current_assembly/shoulder_assembly/2020', localOffset: [0, 0, 0] },
    },
    {
      rev: 'rev_B',
      ee: { componentId: 'current_assembly/servo_horn', localOffset: [0.02, 0.01, 0] },
    },
    {
      rev: 'rev_C',
      ee: { componentId: 'current_assembly/gripper_holder/gripper_mg_996_r', localOffset: [0, 0, 0] },
    },
  ];

  for (const { rev, ee } of revisions) {
    it(`matches computeForwardKinematics within 0.1 mm across 20 random poses on ${rev}`, () => {
      const scene = loadRevision(rev, ee);
      const kernel = createFastPoEFk(
        scene.placements,
        scene.joints,
        scene.transmissions,
        scene.ee,
      );
      expect(kernel).not.toBeNull();
      const rng = makeRng(rev === 'rev_A' ? 101 : rev === 'rev_B' ? 202 : 303);

      let maxErr = 0;
      for (let i = 0; i < 20; i++) {
        const outAngles: Partial<Record<JointId, number>> = {};
        for (const jid of kernel!.activeJointIds) {
          outAngles[jid] = (rng() * 2 - 1) * Math.PI * 0.9;
        }
        const fast = evaluateFastPoEFk(kernel!, outAngles);

        const motors = fastOutputToMotors(kernel!, outAngles);
        const jState = { ...scene.joints };
        for (const jid of kernel!.activeJointIds) {
          jState[jid] = { ...jState[jid], motorAngleRad: motors[jid] ?? 0, limits: null };
        }
        const fk = computeForwardKinematics(scene.placements, jState, scene.transmissions);
        const tcpExact = computeEndEffectorWorldPose(
          scene.placements,
          fk.effectiveLocalTransforms,
          scene.ee,
        )!;
        const tcpErr = dist3(fast.tcp, tcpExact.position);
        maxErr = Math.max(maxErr, tcpErr);
        expect(tcpErr).toBeLessThan(1e-4);

        const p2Ax = fk.jointWorldAxes.find((a) => a.jointId === 'J2');
        const p3Ax = fk.jointWorldAxes.find((a) => a.jointId === 'J3');
        const p4Ax = fk.jointWorldAxes.find((a) => a.jointId === 'J4');
        if (fast.p2 && p2Ax) expect(dist3(fast.p2, p2Ax.originWorld)).toBeLessThan(1e-4);
        if (fast.p3 && p3Ax) expect(dist3(fast.p3, p3Ax.originWorld)).toBeLessThan(1e-4);
        if (fast.p4 && p4Ax) expect(dist3(fast.p4, p4Ax.originWorld)).toBeLessThan(1e-4);
      }
      expect(maxErr).toBeLessThan(1e-4);
    });
  }

  it('solveFastJ4ForGroundPitch matches solveJ4ForGroundPitch exactly on rev_C', () => {
    const ee: EndEffectorConfig = {
      componentId: 'current_assembly/gripper_holder/gripper_mg_996_r',
      localOffset: [0, 0, 0],
    };
    const scene = loadRevision('rev_C', ee);
    const kernel = createFastPoEFk(scene.placements, scene.joints, scene.transmissions, ee)!;
    const rng = makeRng(909);

    for (const side of ['front', 'back'] as const) {
      for (const pitchDeg of [-90, -30, 0, 30, 45]) {
        const q2 = (rng() * 2 - 1) * 1.1;
        const q3 = (rng() * 2 - 1) * 1.5;
        const pitchRad = (pitchDeg * Math.PI) / 180;
        const fastSol = solveFastJ4ForGroundPitch(kernel, q2, q3, pitchRad, side);
        expect(fastSol).not.toBeNull();

        const motors = fastOutputToMotors(kernel, { J1: 0.2, J2: q2, J3: q3, J4: 0 });
        const jState = { ...scene.joints };
        for (const jid of kernel.activeJointIds) {
          jState[jid] = { ...jState[jid], motorAngleRad: motors[jid] ?? 0, limits: null };
        }
        const refSol = solveJ4ForGroundPitch(
          scene.placements,
          jState,
          scene.transmissions,
          pitchRad,
          undefined,
          side,
        );
        expect(refSol).not.toBeNull();
        expect(fastSol!.q4).toBeCloseTo(refSol!.outputAngleRad, 4);
      }
    }
  });
});
