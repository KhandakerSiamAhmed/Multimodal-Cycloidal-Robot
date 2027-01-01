import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { describe, expect, it } from 'vitest';
import { buildPlacementsFromManifest, validateManifest } from '../../cad/CadImportManager';
import { localToWorldTransform } from '../assembly/transforms';
import { createInitialState, useAppStore } from '../../state/useAppStore';
import {
  computeForwardKinematics,
  createRevADefaultJoints,
} from '../kinematics/KinematicsEngine';
import {
  applyConfigurationToManifest,
  checkConfigCompatibility,
  createConfiguration,
} from './ConfigurationManager';
import type { CadAssetCatalog, CadAssetManifest } from '../types';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const MANIFEST_PATH = path.resolve(
  __dirname,
  '../../../public/models/current_assembly/rev_A/manifest.json',
);
const CATALOG_PATH = path.resolve(__dirname, '../../../public/models/catalog.json');
const DEG = Math.PI / 180;

function loadRealManifest(): CadAssetManifest {
  return validateManifest(JSON.parse(fs.readFileSync(MANIFEST_PATH, 'utf8')));
}

describe('Phase 5: progressive CAD expansion', () => {
  it('ships a valid catalog.json indexing current_assembly@rev_A, rev_B, and rev_C (default)', () => {
    const catalog = JSON.parse(fs.readFileSync(CATALOG_PATH, 'utf8')) as CadAssetCatalog;
    expect(catalog.defaultAsset).toEqual({
      assetId: 'current_assembly',
      revision: 'rev_C',
    });
    const entry = catalog.assets.find((a) => a.assetId === 'current_assembly');
    expect(entry?.revisions.find((r) => r.revision === 'rev_A')).toMatchObject({
      revision: 'rev_A',
      path: '/models/current_assembly/rev_A',
      partInstanceCount: 33,
    });
    expect(entry?.revisions.find((r) => r.revision === 'rev_B')).toMatchObject({
      revision: 'rev_B',
      path: '/models/current_assembly/rev_B',
      partInstanceCount: 53,
    });
    expect(entry?.revisions.find((r) => r.revision === 'rev_C')).toMatchObject({
      revision: 'rev_C',
      path: '/models/current_assembly/rev_C',
      partInstanceCount: 56,
    });
  });

  it('adds an extra CAD component without breaking existing configs or J1/J2 FK', () => {
    const manifest = loadRealManifest();
    const { placements, rootIds, childrenByParent } = buildPlacementsFromManifest(manifest);
    const init = createInitialState();
    const joints = { ...init.joints, ...createRevADefaultJoints(placements) };

    useAppStore.setState({
      ...init,
      cadStatus: 'loaded',
      manifest,
      components: placements,
      rootComponentIds: rootIds,
      childrenByParent,
      joints,
    });

    // Attach a temporary extra component under the shoulder output mount
    useAppStore
      .getState()
      .addExtraComponent(
        'extra/test_link_1',
        'Test Link',
        'current_assembly/shoulder_assembly/2020_mount_new',
        'test_link.glb',
      );

    const state = useAppStore.getState();
    expect(state.components['extra/test_link_1']).toBeDefined();

    // Verify J1 (11:1) and J2 (22:1) FK remain exact
    const movedJoints = {
      ...state.joints,
      J1: { ...state.joints.J1, motorAngleRad: 360 * DEG },
      J2: { ...state.joints.J2, motorAngleRad: 360 * DEG },
    };
    const fk = computeForwardKinematics(state.components, movedJoints, state.transmissions);
    expect(fk.jointStates.J1.outputAngleRad / DEG).toBeCloseTo(360 / 11, 4);
    expect(fk.jointStates.J2.outputAngleRad / DEG).toBeCloseTo(360 / 22, 4);
    expect(fk.effectiveLocalTransforms['current_assembly/shoulder_assembly']).toBeDefined();
    expect(fk.effectiveLocalTransforms['current_assembly/shoulder_assembly/2020_mount_new']).toBeDefined();
  });

  it('detects rev_A -> rev_B mismatches, new/removed nodes, and modified STEP hashes without data loss', () => {
    const revA = loadRealManifest();
    const { placements } = buildPlacementsFromManifest(revA);
    const init = createInitialState();
    const joints = { ...init.joints, ...createRevADefaultJoints(placements) };

    // User customizes shaft placement and defines a relationship on rev_A
    const shaftId = 'current_assembly/base_assembly/shaft';
    const editedPlacements = {
      ...placements,
      [shaftId]: {
        ...placements[shaftId],
        name: 'Custom Shaft Label',
        localTransform: { position: [0.04, -0.05, 0.01] as [number, number, number], rotation: [0, 0, 0, 1] as [number, number, number, number] },
      },
    };
    const revAConfig = createConfiguration({
      id: 'cfg_rev_a',
      name: 'Working rev_A',
      manifest: revA,
      placements: editedPlacements,
      relationships: {
        rel_keep: {
          id: 'rel_keep',
          type: 'fixed',
          parentComponentId: 'current_assembly/base_assembly',
          childComponentId: shaftId,
          origin: { position: [0, 0, 0], rotation: [0, 0, 0, 1] },
        },
      },
      joints,
      transmissions: init.transmissions,
    });

    // Simulate a rev_B manifest: bumped revision, added elbow mount, removed jst_connector, modified STEP hash
    const revB: CadAssetManifest = {
      ...revA,
      revision: 'rev_B',
      sourceHashes: {
        ...revA.sourceHashes,
        'DigitalTwin2020 mount new.STEP': 'DEADBEEF_NEW_HASH_REV_B',
      },
      nodes: [
        ...revA.nodes.filter((n) => n.id !== 'current_assembly/base_assembly/jst_connector'),
        {
          id: 'current_assembly/shoulder_assembly/elbow_mount_rev_b',
          name: 'Elbow Mount Rev B',
          partFile: 'ElbowMount.STEP',
          parentId: 'current_assembly/shoulder_assembly',
          importedMatrix: [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0.1, 0.1, 0.2, 1],
        },
      ],
    };

    const report = checkConfigCompatibility(revAConfig, revB);
    expect(report.compatible).toBe(false);
    expect(report.revisionMismatches).toEqual([
      { assetId: 'current_assembly', expected: 'rev_A', actual: 'rev_B' },
    ]);
    expect(report.newInManifest).toContain('current_assembly/shoulder_assembly/elbow_mount_rev_b');
    expect(report.missingInManifest).toContain('current_assembly/base_assembly/jst_connector');
    expect(report.modifiedSourceFiles).toContain('DigitalTwin2020 mount new.STEP');

    // Partial apply keeps user's shaft edit, relationships, J1/J2 joints, and adds new rev_B node
    const applied = applyConfigurationToManifest(revAConfig, revB, init.joints, init.transmissions);
    expect(applied.placements[shaftId].name).toBe('Custom Shaft Label');
    expect(applied.placements[shaftId].localTransform.position).toEqual([0.04, -0.05, 0.01]);
    expect(
      applied.placements['current_assembly/shoulder_assembly/elbow_mount_rev_b'],
    ).toBeDefined();
    expect(applied.skippedIds).toContain('current_assembly/base_assembly/jst_connector');
    expect(applied.relationships.rel_keep).toBeDefined();
    expect(applied.joints.J1.transmissionId).toBe('TX_BASE');
    expect(applied.joints.J2.transmissionId).toBe('TX_SHOULDER');
  });

  it('migrates a real rev_A configuration onto the real rev_B manifest without data loss', () => {
    const revA = loadRealManifest();
    const revBPath = path.resolve(
      __dirname,
      '../../../public/models/current_assembly/rev_B/manifest.json',
    );
    const revB = validateManifest(JSON.parse(fs.readFileSync(revBPath, 'utf8')));
    const { placements } = buildPlacementsFromManifest(revA);
    const init = createInitialState();
    const joints = { ...init.joints, ...createRevADefaultJoints(placements) };

    const revAConfig = createConfiguration({
      id: 'cfg_real_rev_a',
      name: 'Real rev_A',
      manifest: revA,
      placements,
      relationships: {},
      joints,
      transmissions: init.transmissions,
    });

    const report = checkConfigCompatibility(revAConfig, revB);
    expect(report.compatible).toBe(false);
    expect(report.revisionMismatches).toEqual([
      { assetId: 'current_assembly', expected: 'rev_A', actual: 'rev_B' },
    ]);
    expect(report.newInManifest.length).toBe(22);
    expect(report.missingInManifest.length).toBe(0);
    expect(report.modifiedSourceFiles.length).toBeGreaterThan(0);

    const applied = applyConfigurationToManifest(revAConfig, revB, init.joints, init.transmissions);
    const pureRevB = buildPlacementsFromManifest(revB).placements;
    expect(Object.keys(applied.placements).length).toBe(60);
    expect(applied.placements['current_assembly/servo_horn']).toBeDefined();
    expect(applied.placements['current_assembly/j_3_gear']).toBeDefined();
    expect(applied.joints.J1.transmissionId).toBe('TX_BASE');
    expect(applied.joints.J2.transmissionId).toBe('TX_SHOULDER');

    // Root stays at rev_B's imported origin (not rev_A's shifted [-0.692, 1.395, -0.850])
    for (let i = 0; i < 3; i++) {
      expect(applied.placements['current_assembly'].localTransform.position[i]).toBeCloseTo(
        pureRevB['current_assembly'].importedTransform.position[i],
        6,
      );
    }

    // World poses of shoulder_assembly/2020 and j_3_output_carrier match pure rev_B (zero detachment)
    for (const checkId of [
      'current_assembly/shoulder_assembly/2020',
      'current_assembly/j_3_gear/j_3_output_carrier',
    ]) {
      const migratedWorld = localToWorldTransform(checkId, applied.placements).position;
      const expectedWorld = localToWorldTransform(checkId, pureRevB).position;
      for (let i = 0; i < 3; i++) {
        expect(Math.abs(migratedWorld[i] - expectedWorld[i])).toBeLessThan(1e-4);
      }
    }

    // J1 includes new downstream rev_B links, J2 origin matches shifted rev_B shoulder frame, J3/J4 configured
    expect(applied.joints.J1.additionalDrivenIds).toContain('current_assembly/j_3_gear');
    expect(applied.joints.J1.additionalDrivenIds).toContain('current_assembly/servo_horn');
    expect(applied.joints.J2.origin?.position[0]).toBeCloseTo(-1.013491, 3);
    expect(applied.joints.J3.status).toBe('provisional');
    expect(applied.joints.J4.status).toBe('provisional');
  });
});
