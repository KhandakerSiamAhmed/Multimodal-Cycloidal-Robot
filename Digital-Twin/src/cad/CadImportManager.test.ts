import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { afterEach, describe, expect, it, vi } from 'vitest';
import {
  buildPlacementsFromManifest,
  loadCadAsset,
  validateManifest,
} from './CadImportManager';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const MANIFEST_PATH = path.resolve(
  __dirname,
  '../../public/models/current_assembly/rev_A/manifest.json',
);

afterEach(() => {
  vi.unstubAllGlobals();
});

describe('CadImportManager', () => {
  it('validates the generated rev_A manifest and builds all 38 placements', () => {
    const raw = JSON.parse(fs.readFileSync(MANIFEST_PATH, 'utf8'));
    const manifest = validateManifest(raw);

    expect(manifest.assetId).toBe('current_assembly');
    expect(manifest.revision).toBe('rev_A');
    expect(manifest.sourceUnits).toBe('mm');
    expect(manifest.nodes).toHaveLength(38);
    expect(manifest.nodes.filter((n) => n.partFile !== null)).toHaveLength(33);

    const { placements, rootIds, childrenByParent } = buildPlacementsFromManifest(manifest);
    expect(Object.keys(placements)).toHaveLength(38);
    expect(rootIds).toEqual(['current_assembly']);
    expect(childrenByParent['current_assembly']).toHaveLength(2);
  });

  it('rejects malformed manifests with a descriptive error', () => {
    expect(() => validateManifest({})).toThrow(/assetId/i);
    expect(() =>
      validateManifest({
        assetId: 'x',
        revision: 'r1',
        sourceUnits: 'mm',
        nodes: [],
      }),
    ).toThrow(/nodes/i);
  });

  it('reports a clear error when manifest.json is missing (404)', async () => {
    vi.stubGlobal(
      'fetch',
      vi.fn().mockResolvedValue({
        ok: false,
        status: 404,
      }),
    );

    await expect(loadCadAsset('/models/does_not_exist/rev_A')).rejects.toThrow(
      /Failed to load CAD manifest \(404\).*\/models\/does_not_exist\/rev_A\/manifest\.json/,
    );
  });
});
