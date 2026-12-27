import * as THREE from 'three';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { extractLocalBoundsForNode } from '../core/collision/CollisionEngine';
import type {
  CadAssetCatalog,
  CadAssetManifest,
  CadNodeManifest,
  ComponentPlacement,
  PartLocalBounds,
  Quat,
  Vec3,
} from '../core/types';

export interface BuiltPlacements {
  placements: Record<string, ComponentPlacement>;
  rootIds: string[];
  childrenByParent: Record<string, string[]>;
}

export interface LoadedCadAsset extends BuiltPlacements {
  manifest: CadAssetManifest;
  sceneRoot: THREE.Object3D;
  nodeMap: Map<string, THREE.Object3D>;
  partLocalBounds: Record<string, PartLocalBounds>;
}

function isFiniteNumberArray(value: unknown, expectedLen: number): value is number[] {
  return (
    Array.isArray(value) &&
    value.length === expectedLen &&
    value.every((n) => typeof n === 'number' && Number.isFinite(n))
  );
}

export function validateManifest(raw: unknown): CadAssetManifest {
  if (!raw || typeof raw !== 'object') {
    throw new Error('CAD manifest must be a JSON object.');
  }
  const obj = raw as Record<string, unknown>;
  if (typeof obj.assetId !== 'string' || !obj.assetId.trim()) {
    throw new Error('CAD manifest missing valid string "assetId".');
  }
  if (typeof obj.revision !== 'string' || !obj.revision.trim()) {
    throw new Error('CAD manifest missing valid string "revision".');
  }
  if (obj.sourceUnits !== 'mm' && obj.sourceUnits !== 'm' && obj.sourceUnits !== 'inch') {
    throw new Error(`CAD manifest has unsupported "sourceUnits": ${String(obj.sourceUnits)}.`);
  }
  if (!Array.isArray(obj.nodes) || obj.nodes.length === 0) {
    throw new Error('CAD manifest must contain a non-empty "nodes" array.');
  }

  const seenIds = new Set<string>();
  const validatedNodes: CadNodeManifest[] = [];

  for (let i = 0; i < obj.nodes.length; i++) {
    const entry = obj.nodes[i];
    if (!entry || typeof entry !== 'object') {
      throw new Error(`CAD manifest node at index ${i} is not an object.`);
    }
    const n = entry as Record<string, unknown>;
    if (typeof n.id !== 'string' || !n.id.trim()) {
      throw new Error(`CAD manifest node at index ${i} missing valid string "id".`);
    }
    if (seenIds.has(n.id)) {
      throw new Error(`CAD manifest contains duplicate node id "${n.id}".`);
    }
    seenIds.add(n.id);

    if (typeof n.name !== 'string' || !n.name.trim()) {
      throw new Error(`CAD manifest node "${n.id}" missing valid string "name".`);
    }
    if (n.partFile !== null && typeof n.partFile !== 'string') {
      throw new Error(`CAD manifest node "${n.id}" has invalid "partFile".`);
    }
    if (n.parentId !== null && typeof n.parentId !== 'string') {
      throw new Error(`CAD manifest node "${n.id}" has invalid "parentId".`);
    }
    if (!isFiniteNumberArray(n.importedMatrix, 16)) {
      throw new Error(`CAD manifest node "${n.id}" must have a 16-element finite "importedMatrix".`);
    }

    validatedNodes.push({
      id: n.id,
      name: n.name,
      partFile: n.partFile as string | null,
      parentId: n.parentId as string | null,
      importedMatrix: n.importedMatrix,
    });
  }

  for (const n of validatedNodes) {
    if (n.parentId !== null && !seenIds.has(n.parentId)) {
      throw new Error(`CAD manifest node "${n.id}" references missing parentId "${n.parentId}".`);
    }
  }

  const sourceHashes =
    obj.sourceHashes && typeof obj.sourceHashes === 'object'
      ? (obj.sourceHashes as Record<string, string>)
      : {};

  return {
    assetId: obj.assetId,
    revision: obj.revision,
    sourceUnits: obj.sourceUnits,
    sourceHashes,
    partInstanceCount:
      typeof obj.partInstanceCount === 'number' ? obj.partInstanceCount : undefined,
    uniquePartCount:
      typeof obj.uniquePartCount === 'number' ? obj.uniquePartCount : undefined,
    worldAlignment: obj.worldAlignment as CadAssetManifest['worldAlignment'],
    nodes: validatedNodes,
  };
}

export function buildPlacementsFromManifest(manifest: CadAssetManifest): BuiltPlacements {
  const placements: Record<string, ComponentPlacement> = {};
  const rootIds: string[] = [];
  const childrenByParent: Record<string, string[]> = {};

  const mat = new THREE.Matrix4();
  const pos = new THREE.Vector3();
  const quat = new THREE.Quaternion();
  const scale = new THREE.Vector3();

  for (const node of manifest.nodes) {
    mat.fromArray(node.importedMatrix);
    mat.decompose(pos, quat, scale);
    quat.normalize();

    const position: Vec3 = [pos.x, pos.y, pos.z];
    const rotation: Quat = [quat.x, quat.y, quat.z, quat.w];

    placements[node.id] = {
      id: node.id,
      name: node.name,
      parentId: node.parentId,
      assetNodeId: node.id,
      sourceType: 'manifest',
      localTransform: { position: [...position], rotation: [...rotation] },
      importedTransform: { position: [...position], rotation: [...rotation] },
      visible: true,
      locked: false,
    };

    if (node.parentId === null) {
      rootIds.push(node.id);
    } else {
      if (!childrenByParent[node.parentId]) {
        childrenByParent[node.parentId] = [];
      }
      childrenByParent[node.parentId].push(node.id);
    }
  }

  return { placements, rootIds, childrenByParent };
}

export async function loadCadAsset(baseUrl: string): Promise<LoadedCadAsset> {
  const normalizedBase = baseUrl.replace(/\/+$/, '');
  const manifestUrl = `${normalizedBase}/manifest.json`;
  const glbUrl = `${normalizedBase}/model.glb`;

  const response = await fetch(manifestUrl);
  if (!response.ok) {
    throw new Error(`Failed to load CAD manifest (${response.status}) at ${manifestUrl}`);
  }

  let rawJson: unknown;
  try {
    rawJson = await response.json();
  } catch (err) {
    throw new Error(
      `Failed to parse CAD manifest JSON at ${manifestUrl}: ${err instanceof Error ? err.message : String(err)}`,
    );
  }

  const manifest = validateManifest(rawJson);

  const loader = new GLTFLoader();
  let gltf;
  try {
    gltf = await loader.loadAsync(glbUrl);
  } catch (err) {
    throw new Error(
      `Failed to load 3D model at ${glbUrl}: ${err instanceof Error ? err.message : String(err)}`,
    );
  }

  const manifestIds = new Set(manifest.nodes.map((n) => n.id));
  const nodeMap = new Map<string, THREE.Object3D>();

  gltf.scene.traverse((obj) => {
    const candidateId =
      typeof obj.userData?.nodeId === 'string' && obj.userData.nodeId
        ? obj.userData.nodeId
        : obj.name;
    if (manifestIds.has(candidateId) && !nodeMap.has(candidateId)) {
      nodeMap.set(candidateId, obj);
    }
  });

  const missingIds = manifest.nodes.filter((n) => !nodeMap.has(n.id)).map((n) => n.id);
  if (missingIds.length > 0) {
    throw new Error(
      `GLB at ${glbUrl} is missing ${missingIds.length} node(s) declared in manifest: ${missingIds.slice(0, 5).join(', ')}`,
    );
  }

  const partLocalBounds: Record<string, PartLocalBounds> = {};
  for (const [nodeId, obj] of nodeMap) {
    const bounds = extractLocalBoundsForNode(obj, false);
    if (bounds) {
      partLocalBounds[nodeId] = bounds;
    }
  }

  const built = buildPlacementsFromManifest(manifest);
  return {
    manifest,
    sceneRoot: gltf.scene,
    nodeMap,
    partLocalBounds,
    ...built,
  };
}

export async function parseExtraGlbFile(
  file: File,
): Promise<{ sceneRoot: THREE.Object3D; displayName: string; localBounds: PartLocalBounds | null }> {
  const buffer = await file.arrayBuffer();
  const loader = new GLTFLoader();
  try {
    const gltf = await loader.parseAsync(buffer, '');
    const displayName = file.name.replace(/\.(glb|gltf)$/i, '').trim() || 'Imported Part';
    const wrapper = new THREE.Group();
    wrapper.name = displayName;
    wrapper.add(gltf.scene);
    const localBounds = extractLocalBoundsForNode(wrapper, true);
    return { sceneRoot: wrapper, displayName, localBounds };
  } catch (err) {
    throw new Error(
      `Failed to import "${file.name}": ${err instanceof Error ? err.message : String(err)}`,
    );
  }
}

const FALLBACK_CATALOG: CadAssetCatalog = {
  defaultAsset: { assetId: 'current_assembly', revision: 'rev_A' },
  assets: [
    {
      assetId: 'current_assembly',
      name: 'DigitalTwinCurrent Assembly',
      revisions: [
        {
          revision: 'rev_A',
          path: '/models/current_assembly/rev_A',
          partInstanceCount: 33,
          convertedAt: '',
        },
      ],
    },
  ],
};

export async function loadCadCatalog(url = '/models/catalog.json'): Promise<CadAssetCatalog> {
  try {
    const res = await fetch(url);
    if (!res.ok) return FALLBACK_CATALOG;
    const raw = (await res.json()) as Partial<CadAssetCatalog>;
    if (!raw || !Array.isArray(raw.assets) || raw.assets.length === 0 || !raw.defaultAsset) {
      return FALLBACK_CATALOG;
    }
    return raw as CadAssetCatalog;
  } catch {
    return FALLBACK_CATALOG;
  }
}
