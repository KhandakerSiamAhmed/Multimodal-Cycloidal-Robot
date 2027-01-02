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
      });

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
