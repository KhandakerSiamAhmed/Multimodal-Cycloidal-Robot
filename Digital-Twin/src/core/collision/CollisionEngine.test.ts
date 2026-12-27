import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { NodeIO } from '@gltf-transform/core';
import { describe, expect, it } from 'vitest';
import { buildPlacementsFromManifest, validateManifest } from '../../cad/CadImportManager';
import { createInitialState } from '../../state/useAppStore';
import { createRevADefaultJoints } from '../kinematics/KinematicsEngine';
import {
  buildCollisionBaseline,
  detectCollisions,
} from './CollisionEngine';
import type { ComponentPlacement, PartLocalBounds } from '../types';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const REV_A_DIR = path.resolve(__dirname, '../../../public/models/current_assembly/rev_A');
const MANIFEST_PATH = path.join(REV_A_DIR, 'manifest.json');
const GLB_PATH = path.join(REV_A_DIR, 'model.glb');
const DEG = Math.PI / 180;

async function loadRealCollisionSetup() {
  const manifest = validateManifest(JSON.parse(fs.readFileSync(MANIFEST_PATH, 'utf8')));
  const { placements } = buildPlacementsFromManifest(manifest);
  const io = new NodeIO();
  const doc = await io.read(GLB_PATH);

  const localBounds: Record<string, PartLocalBounds> = {};
  for (const node of doc.getRoot().listNodes()) {
    const mesh = node.getMesh();
    if (!mesh) continue;
    let minX = Infinity, minY = Infinity, minZ = Infinity;
    let maxX = -Infinity, maxY = -Infinity, maxZ = -Infinity;
    for (const prim of mesh.listPrimitives()) {
      const pos = prim.getAttribute('POSITION');
      if (!pos) continue;
      const arr = pos.getArray();
      if (!arr) continue;
      for (let i = 0; i < arr.length; i += 3) {
        if (arr[i] < minX) minX = arr[i];
        if (arr[i] > maxX) maxX = arr[i];
        if (arr[i + 1] < minY) minY = arr[i + 1];
        if (arr[i + 1] > maxY) maxY = arr[i + 1];
        if (arr[i + 2] < minZ) minZ = arr[i + 2];
        if (arr[i + 2] > maxZ) maxZ = arr[i + 2];
      }
    }
    if (minX <= maxX) {
      localBounds[node.getName()] = {
        center: [(minX + maxX) * 0.5, (minY + maxY) * 0.5, (minZ + maxZ) * 0.5],
        halfExtents: [(maxX - minX) * 0.5, (maxY - minY) * 0.5, (maxZ - minZ) * 0.5],
      };
    }
  }

  const init = createInitialState();
  const defaults = createRevADefaultJoints(placements);
  const joints = { ...init.joints, ...defaults };
  const transmissions = init.transmissions;
  const baseline = buildCollisionBaseline(placements, localBounds, joints, transmissions);
  return { placements, localBounds, joints, transmissions, baseline };
}

describe('CollisionEngine (real rev_A CAD)', () => {
  it('produces zero false-positive collisions at rest (0°, 0°)', async () => {
    const { placements, localBounds, joints, transmissions, baseline } =
      await loadRealCollisionSetup();
    const report = detectCollisions({
      placements,
      localBounds,
      joints,
      transmissions,
      allowedPairs: baseline.allowedPairs,
      restBelowGroundIds: baseline.restBelowGroundIds,
    });
    expect(report.hasCollision).toBe(false);
    expect(report.contacts).toHaveLength(0);
    expect(report.checkedPairCount).toBeGreaterThan(50);
  });

  it('stays collision-free across a full 360° J1 base sweep when J2 = 0°', async () => {
    const { placements, localBounds, joints, transmissions, baseline } =
      await loadRealCollisionSetup();
    for (const deg of [0, 90, 180, 270]) {
      const sweptJoints = {
        ...joints,
        J1: { ...joints.J1, motorAngleRad: deg * DEG * 11 },
      };
      const report = detectCollisions({
        placements,
        localBounds,
        joints: sweptJoints,
        transmissions,
        allowedPairs: baseline.allowedPairs,
        restBelowGroundIds: baseline.restBelowGroundIds,
      });
      expect(report.hasCollision).toBe(false);
    }
  });

  it('detects real self-collision when J2 swings downward to 90°', async () => {
    const { placements, localBounds, joints, transmissions, baseline } =
      await loadRealCollisionSetup();
    const collidedJoints = {
      ...joints,
      J2: { ...joints.J2, motorAngleRad: 90 * DEG * 22 },
    };
    const report = detectCollisions({
      placements,
      localBounds,
      joints: collidedJoints,
      transmissions,
      allowedPairs: baseline.allowedPairs,
      restBelowGroundIds: baseline.restBelowGroundIds,
    });
    expect(report.hasCollision).toBe(true);
    expect(report.collidingComponentIds).toContain('current_assembly/shoulder_assembly/2020');
    expect(report.contacts[0].penetrationM).toBeGreaterThan(0.01);
  });

  it('reports no collision at clear poses (J2 = -45° and 240°)', async () => {
    const { placements, localBounds, joints, transmissions, baseline } =
      await loadRealCollisionSetup();
    for (const deg of [-45, 240]) {
      const clearJoints = {
        ...joints,
        J2: { ...joints.J2, motorAngleRad: deg * DEG * 22 },
      };
      const report = detectCollisions({
        placements,
        localBounds,
        joints: clearJoints,
        transmissions,
        allowedPairs: baseline.allowedPairs,
        restBelowGroundIds: baseline.restBelowGroundIds,
      });
      expect(report.hasCollision).toBe(false);
    }
  });

  it('detects ground-plane (Z=0) collisions on moving links only when enabled', async () => {
    const { placements, localBounds, joints, transmissions, baseline } =
      await loadRealCollisionSetup();
    // Place a long synthetic moving link attached to 2020 so its tip dips below Z = 0 when rotated down
    const extId = 'extra/long_probe';
    const modifiedPlacements: Record<string, ComponentPlacement> = {
      ...placements,
      [extId]: {
        id: extId,
        name: 'Long Probe',
        parentId: 'current_assembly/shoulder_assembly/2020',
        assetNodeId: null,
        sourceType: 'duplicate',
        localTransform: { position: [0, 0, -0.4], rotation: [0, 0, 0, 1] },
        importedTransform: { position: [0, 0, -0.4], rotation: [0, 0, 0, 1] },
        visible: true,
        locked: false,
      },
    };
    const modifiedBounds: Record<string, PartLocalBounds> = {
      ...localBounds,
      [extId]: { center: [0, 0, 0], halfExtents: [0.01, 0.01, 0.05] },
    };
    const downJoints = {
      ...joints,
      J2: { ...joints.J2, motorAngleRad: 90 * DEG * 22 },
    };

    const withGround = detectCollisions({
      placements: modifiedPlacements,
      localBounds: modifiedBounds,
      joints: downJoints,
      transmissions,
      allowedPairs: baseline.allowedPairs,
      restBelowGroundIds: baseline.restBelowGroundIds,
      checkGroundPlane: true,
    });
    expect(withGround.contacts.some((c) => c.kind === 'ground' && c.componentAId === extId)).toBe(
      true,
    );

    const noGround = detectCollisions({
      placements: modifiedPlacements,
      localBounds: modifiedBounds,
      joints: downJoints,
      transmissions,
      allowedPairs: baseline.allowedPairs,
      restBelowGroundIds: baseline.restBelowGroundIds,
      checkGroundPlane: false,
    });
    expect(noGround.contacts.some((c) => c.kind === 'ground')).toBe(false);
  });

  it('detects collision against an imported extra obstacle placed in the sweep path', async () => {
    const { placements, localBounds, joints, transmissions, baseline } =
      await loadRealCollisionSetup();
    const obsId = 'extra/obstacle_box';
    const withObs: Record<string, ComponentPlacement> = {
      ...placements,
      [obsId]: {
        id: obsId,
        name: 'Obstacle Box',
        parentId: null,
        assetNodeId: null,
        sourceType: 'imported_extra',
        localTransform: { position: [0.02, -0.18, 0.21], rotation: [0, 0, 0, 1] },
        importedTransform: { position: [0.02, -0.18, 0.21], rotation: [0, 0, 0, 1] },
        visible: true,
        locked: false,
      },
    };
    const boundsWithObs: Record<string, PartLocalBounds> = {
      ...localBounds,
      [obsId]: { center: [0, 0, 0], halfExtents: [0.04, 0.04, 0.04] },
    };

    // At rest, 2020 intersects the obstacle box placed directly at (20, -180, 210) mm
    const reportHit = detectCollisions({
      placements: withObs,
      localBounds: boundsWithObs,
      joints,
      transmissions,
      allowedPairs: baseline.allowedPairs,
      restBelowGroundIds: baseline.restBelowGroundIds,
    });
    expect(reportHit.hasCollision).toBe(true);
    expect(
      reportHit.contacts.some(
        (c) =>
          c.kind === 'part_pair' && (c.componentAId === obsId || c.componentBId === obsId),
      ),
    ).toBe(true);

    // Rotate J1 by 180° away from the obstacle -> clear!
    const rotatedJoints = {
      ...joints,
      J1: { ...joints.J1, motorAngleRad: 180 * DEG * 11 },
    };
    const reportClear = detectCollisions({
      placements: withObs,
      localBounds: boundsWithObs,
      joints: rotatedJoints,
      transmissions,
      allowedPairs: baseline.allowedPairs,
      restBelowGroundIds: baseline.restBelowGroundIds,
    });
    expect(reportClear.hasCollision).toBe(false);
  });
});
