import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { describe, expect, it } from 'vitest';
import { buildPlacementsFromManifest, validateManifest } from '../../cad/CadImportManager';
import { createInitialState } from '../../state/useAppStore';
import {
  applyConfigurationToManifest,
  checkConfigCompatibility,
  clearPickPlaceSession,
  createConfiguration,
  loadPickPlaceSession,
  parseConfiguration,
  PICK_PLACE_SESSION_KEY,
  savePickPlaceSession,
  serializeConfiguration,
} from './ConfigurationManager';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const MANIFEST_PATH = path.resolve(
  __dirname,
  '../../../public/models/current_assembly/rev_A/manifest.json',
);

function loadRealManifest() {
  return validateManifest(JSON.parse(fs.readFileSync(MANIFEST_PATH, 'utf8')));
}

describe('ConfigurationManager', () => {
  it('round-trips a full configuration through JSON serialization', () => {
    const manifest = loadRealManifest();
    const { placements } = buildPlacementsFromManifest(manifest);
    const init = createInitialState();

    const cfg = createConfiguration({
      id: 'cfg_test',
      name: 'Test Snapshot',
      manifest,
      placements,
      relationships: {
        rel_1: {
          id: 'rel_1',
          type: 'revolute',
          parentComponentId: 'current_assembly/base_assembly',
          childComponentId: 'current_assembly/shoulder_assembly',
          origin: { position: [0, 0, 0.1], rotation: [0, 0, 0, 1] },
        },
      },
      joints: init.joints,
      transmissions: init.transmissions,
    });

    const parsed = parseConfiguration(serializeConfiguration(cfg));
    expect(parsed.schemaVersion).toBe(1);
    expect(parsed.id).toBe('cfg_test');
    expect(parsed.name).toBe('Test Snapshot');
    expect(Object.keys(parsed.placements)).toHaveLength(38);
    expect(parsed.relationships.rel_1.type).toBe('revolute');
    expect(parsed.transmissions.TX_BASE.ratio).toBe(11);
    expect(parsed.transmissions.TX_SHOULDER.ratio).toBe(22);
  });

  it('rejects unsupported schemaVersion and invalid JSON', () => {
    expect(() => parseConfiguration('{bad json')).toThrow(/Invalid configuration JSON/);
    expect(() => parseConfiguration(JSON.stringify({ schemaVersion: 99 }))).toThrow(
      /Unsupported configuration schemaVersion/,
    );
  });

  it('detects revision mismatches, missing manifest nodes, and new manifest nodes', () => {
    const manifest = loadRealManifest();
    const { placements } = buildPlacementsFromManifest(manifest);
    const init = createInitialState();

    // Remove one real node and inject one bogus node
    const modifiedPlacements = { ...placements };
    const removedId = 'current_assembly/base_assembly/shaft';
    delete modifiedPlacements[removedId];
    modifiedPlacements['current_assembly/old_removed_part'] = {
      ...placements[removedId],
      id: 'current_assembly/old_removed_part',
      assetNodeId: 'current_assembly/old_removed_part',
      sourceType: 'manifest',
    };

    const cfg = createConfiguration({
      name: 'Old Rev',
      manifest: { ...manifest, revision: 'rev_0' },
      placements: modifiedPlacements,
      relationships: {},
      joints: init.joints,
      transmissions: init.transmissions,
    });

    const report = checkConfigCompatibility(cfg, manifest);
    expect(report.compatible).toBe(false);
    expect(report.revisionMismatches).toEqual([
      { assetId: 'current_assembly', expected: 'rev_0', actual: 'rev_A' },
    ]);
    expect(report.missingInManifest).toContain('current_assembly/old_removed_part');
    expect(report.newInManifest).toContain(removedId);
  });

  it('partially applies matching entries while keeping new nodes and dropping broken rels', () => {
    const manifest = loadRealManifest();
    const { placements } = buildPlacementsFromManifest(manifest);
    const init = createInitialState();
    const targetId = 'current_assembly/base_assembly/shaft';
    const edited = { ...placements };
    edited[targetId] = {
      ...edited[targetId],
      name: 'Input Shaft Renamed',
      localTransform: { position: [0.05, 0.06, 0.07], rotation: [0, 0, 0, 1] },
    };
    delete edited['current_assembly/base_assembly/coupler'];

    const cfg = createConfiguration({
      name: 'Partial',
      manifest,
      placements: edited,
      relationships: {
        valid_rel: {
          id: 'valid_rel',
          type: 'fixed',
          parentComponentId: 'current_assembly/base_assembly',
          childComponentId: targetId,
          origin: { position: [0, 0, 0], rotation: [0, 0, 0, 1] },
        },
        broken_rel: {
          id: 'broken_rel',
          type: 'fixed',
          parentComponentId: 'non_existent',
          childComponentId: targetId,
          origin: { position: [0, 0, 0], rotation: [0, 0, 0, 1] },
        },
      },
      joints: init.joints,
      transmissions: init.transmissions,
    });

    const applied = applyConfigurationToManifest(cfg, manifest, init.joints, init.transmissions);
    expect(applied.placements[targetId].name).toBe('Input Shaft Renamed');
    expect(applied.placements[targetId].localTransform.position).toEqual([0.05, 0.06, 0.07]);
    // Missing node from config is preserved at imported default
    expect(applied.placements['current_assembly/base_assembly/coupler']).toBeDefined();
    expect(applied.relationships.valid_rel).toBeDefined();
    expect(applied.relationships.broken_rel).toBeUndefined();
  });

  it('round-trips and safely validates Pick & Place session state in localStorage', () => {
    const storeMap = new Map<string, string>();
    const mockStorage = {
      getItem: (k: string) => storeMap.get(k) ?? null,
      setItem: (k: string, v: string) => {
        storeMap.set(k, v);
      },
      removeItem: (k: string) => {
        storeMap.delete(k);
      },
    };
    const origWindow = (globalThis as Record<string, unknown>).window;
    Object.defineProperty(globalThis, 'window', {
      value: { localStorage: mockStorage },
      configurable: true,
      writable: true,
    });

    try {
      expect(loadPickPlaceSession()).toBeNull();
      savePickPlaceSession({
        pickPointWorld: [0.15, -0.22, 0.09],
        placePointWorld: [-0.12, -0.19, 0.11],
        liftHeightM: 0.1,
        dwellSec: 0.5,
        speedScale: 1.5,
        returnToApproach: false,
        loop: true,
        profileType: 'trapezoidal',
        motorMaxRpmLimits: { J1: 120, J2: 180, J3: 160, J4: 45 },
        obstacle: {
          enabled: true,
          centerWorld: [0.02, -0.2, 0.12],
          sizeM: [0.06, 0.08, 0.05],
          safetyRadiusM: 0.04,
          linkCylinderRadiusM: 0.028,
        },
      });
      const loaded = loadPickPlaceSession();
      expect(loaded).toEqual({
        pickPointWorld: [0.15, -0.22, 0.09],
        placePointWorld: [-0.12, -0.19, 0.11],
        liftHeightM: 0.1,
        dwellSec: 0.5,
        speedScale: 1.5,
        returnToApproach: false,
        loop: true,
        profileType: 'trapezoidal',
        motorMaxRpmLimits: { J1: 120, J2: 180, J3: 160, J4: 45 },
        selectedObstacleId: 'obs_1',
        linkCylinderRadiusM: 0.028,
        obstacle: {
          id: 'obs_1',
          name: 'Cube 1',
          enabled: true,
          centerWorld: [0.02, -0.2, 0.12],
          sizeM: [0.06, 0.08, 0.05],
          safetyRadiusM: 0.04,
          linkCylinderRadiusM: 0.028,
        },
        obstacles: [
          {
            id: 'obs_1',
            name: 'Cube 1',
            enabled: true,
            centerWorld: [0.02, -0.2, 0.12],
            sizeM: [0.06, 0.08, 0.05],
            safetyRadiusM: 0.04,
            linkCylinderRadiusM: 0.028,
          },
        ],
      });

      // Legacy sessions without obstacle load cleanly with obstacle undefined
      storeMap.set(
        PICK_PLACE_SESSION_KEY,
        JSON.stringify({
          pickPointWorld: [0.1, -0.1, 0.1],
          placePointWorld: [-0.1, -0.1, 0.1],
          liftHeightM: 0.08,
          dwellSec: 0.35,
          speedScale: 1,
          returnToApproach: true,
          loop: false,
          profileType: 'scurve',
          motorMaxRpmLimits: { J1: 180, J2: 250, J3: 250, J4: 60 },
        }),
      );
      expect(loadPickPlaceSession()!.obstacle).toBeUndefined();

      // Corrupt JSON returns null safely
      storeMap.set(PICK_PLACE_SESSION_KEY, '{corrupt');
      expect(loadPickPlaceSession()).toBeNull();

      // Invalid fields return null safely
      storeMap.set(PICK_PLACE_SESSION_KEY, JSON.stringify({ pickPointWorld: [1, 2] }));
      expect(loadPickPlaceSession()).toBeNull();

      // Out-of-range valid fields clamp safely
      storeMap.set(
        PICK_PLACE_SESSION_KEY,
        JSON.stringify({
          pickPointWorld: [0.1, -0.1, 0.1],
          placePointWorld: [-0.1, -0.1, 0.1],
          liftHeightM: 9.9,
          dwellSec: -1,
          speedScale: 10,
          returnToApproach: true,
          loop: false,
          profileType: 'scurve',
          motorMaxRpmLimits: { J1: 1, J2: 9999, J3: 150, J4: 60 },
        }),
      );
      const clamped = loadPickPlaceSession()!;
      expect(clamped.liftHeightM).toBe(0.25);
      expect(clamped.dwellSec).toBe(0);
      expect(clamped.speedScale).toBe(2.5);
      expect(clamped.motorMaxRpmLimits).toEqual({ J1: 5, J2: 600, J3: 150, J4: 60 });

      clearPickPlaceSession();
      expect(loadPickPlaceSession()).toBeNull();

      // Multi-cube obstacles + selectedObstacleId + linkCylinderRadiusM round-trip
      savePickPlaceSession({
        pickPointWorld: [0.2, -0.18, 0.08],
        placePointWorld: [-0.18, -0.18, 0.08],
        liftHeightM: 0.08,
        dwellSec: 0.35,
        speedScale: 1,
        returnToApproach: true,
        loop: false,
        profileType: 'scurve',
        motorMaxRpmLimits: { J1: 180, J2: 250, J3: 250, J4: 60 },
        selectedObstacleId: 'obs_2',
        linkCylinderRadiusM: 0.028,
        obstacles: [
          {
            id: 'obs_1',
            name: 'Cube 1',
            enabled: true,
            centerWorld: [0.05, -0.18, 0.1],
            sizeM: [0.05, 0.05, 0.08],
            safetyRadiusM: 0.02,
            linkCylinderRadiusM: 0.028,
          },
          {
            id: 'obs_2',
            name: 'Cube 2',
            enabled: false,
            centerWorld: [-0.06, -0.22, 0.12],
            sizeM: [0.06, 0.06, 0.07],
            safetyRadiusM: 0.03,
            linkCylinderRadiusM: 0.028,
          },
        ],
      });
      const multi = loadPickPlaceSession()!;
      expect(multi.obstacles).toHaveLength(2);
      expect(multi.obstacles![0].id).toBe('obs_1');
      expect(multi.obstacles![1]).toMatchObject({ id: 'obs_2', name: 'Cube 2', enabled: false });
      expect(multi.selectedObstacleId).toBe('obs_2');
      expect(multi.linkCylinderRadiusM).toBe(0.028);

      // Legacy single-obstacle session migrates into a 1-element obstacles array
      storeMap.set(
        PICK_PLACE_SESSION_KEY,
        JSON.stringify({
          pickPointWorld: [0.2, -0.18, 0.08],
          placePointWorld: [-0.18, -0.18, 0.08],
          liftHeightM: 0.08,
          dwellSec: 0.35,
          speedScale: 1,
          returnToApproach: true,
          loop: false,
          profileType: 'scurve',
          motorMaxRpmLimits: { J1: 180, J2: 250, J3: 250, J4: 60 },
          obstacle: {
            enabled: true,
            centerWorld: [0.01, -0.18, 0.11],
            sizeM: [0.07, 0.07, 0.07],
            safetyRadiusM: 0.035,
            linkCylinderRadiusM: 0.024,
          },
        }),
      );
      const migrated = loadPickPlaceSession()!;
      expect(migrated.obstacles).toHaveLength(1);
      expect(migrated.obstacles![0].id).toBe('obs_1');
      expect(migrated.obstacles![0].name).toBe('Cube 1');
      expect(migrated.linkCylinderRadiusM).toBe(0.024);
      expect(migrated.selectedObstacleId).toBe('obs_1');

      clearPickPlaceSession();
      expect(loadPickPlaceSession()).toBeNull();
    } finally {
      if (origWindow === undefined) {
        delete (globalThis as Record<string, unknown>).window;
      } else {
        Object.defineProperty(globalThis, 'window', {
          value: origWindow,
          configurable: true,
          writable: true,
        });
      }
    }
  });
});
