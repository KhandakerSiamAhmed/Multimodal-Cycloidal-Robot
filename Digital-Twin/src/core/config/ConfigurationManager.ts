import { buildPlacementsFromManifest } from '../../cad/CadImportManager';
import {
  isTransformModified,
  rebuildChildrenMap,
  wouldCreateCycle,
} from '../assembly/transforms';
import {
  createCadDefaultTransmissions,
  createDefaultJointsForAssembly,
} from '../kinematics/KinematicsEngine';
import {
  DEFAULT_LINK_CYLINDER_RADIUS_M,
  MAX_LINK_CYLINDER_RADIUS_M,
  MIN_LINK_CYLINDER_RADIUS_M,
  sanitizeObstacleCube,
} from '../trajectory/ObstacleAvoidance';
import type {
  AppConfiguration,
  AssemblyRelationship,
  CadAssetManifest,
  ComponentPlacement,
  ConfigCompatibilityReport,
  JointDef,
  JointId,
  MotionProfileType,
  ObstacleCubeConfig,
  ObstacleCubeItem,
  TransmissionDef,
  Vec3,
} from '../types';

export const CONFIG_SCHEMA_VERSION = 1;
export const AUTOSAVE_KEY = 'digital_twin.autosave.v2';
export const SAVED_LIST_KEY = 'digital_twin.configs.v1';
export const PICK_PLACE_SESSION_KEY = 'digital_twin.pick_place_session.v1';

export interface PickPlaceSessionState {
  pickPointWorld: Vec3;
  placePointWorld: Vec3;
  liftHeightM: number;
  dwellSec: number;
  speedScale: number;
  returnToApproach: boolean;
  loop: boolean;
  profileType: MotionProfileType;
  motorMaxRpmLimits: Record<JointId, number>;
  obstacle?: ObstacleCubeConfig;
  obstacles?: ObstacleCubeItem[];
  selectedObstacleId?: string | null;
  linkCylinderRadiusM?: number;
}

const JOINT_IDS: JointId[] = ['J1', 'J2', 'J3', 'J4'];

function makeConfigId(): string {
  if (typeof crypto !== 'undefined' && typeof crypto.randomUUID === 'function') {
    return `cfg_${crypto.randomUUID().slice(0, 8)}`;
  }
  return `cfg_${Date.now().toString(36)}_${Math.random().toString(36).slice(2, 6)}`;
}

function deepClone<T>(value: T): T {
  return JSON.parse(JSON.stringify(value)) as T;
}

export function createConfiguration(params: {
  id?: string;
  name: string;
  manifest: CadAssetManifest | null;
  placements: Record<string, ComponentPlacement>;
  relationships: Record<string, AssemblyRelationship>;
  joints: Record<JointId, JointDef>;
  transmissions: Record<string, TransmissionDef>;
}): AppConfiguration {
  const assets = params.manifest
    ? [
        {
          assetId: params.manifest.assetId,
          revision: params.manifest.revision,
          sourceHashes: { ...params.manifest.sourceHashes },
        },
      ]
    : [];
  return {
    schemaVersion: CONFIG_SCHEMA_VERSION,
    id: params.id ?? makeConfigId(),
    name: params.name.trim() || 'Untitled Configuration',
    updatedAt: new Date().toISOString(),
    assets,
    placements: deepClone(params.placements),
    relationships: deepClone(params.relationships),
    joints: deepClone(params.joints),
    transmissions: deepClone(params.transmissions),
  };
}

export function serializeConfiguration(config: AppConfiguration): string {
  return JSON.stringify(config, null, 2);
}

export function parseConfiguration(jsonText: string): AppConfiguration {
  let raw: unknown;
  try {
    raw = JSON.parse(jsonText);
  } catch (err) {
    throw new Error(
      `Invalid configuration JSON: ${err instanceof Error ? err.message : String(err)}`,
    );
  }
  if (!raw || typeof raw !== 'object') {
    throw new Error('Configuration must be a JSON object.');
  }
  const obj = raw as Record<string, unknown>;
  if (obj.schemaVersion !== CONFIG_SCHEMA_VERSION) {
    throw new Error(
      `Unsupported configuration schemaVersion: ${String(obj.schemaVersion)} (expected ${CONFIG_SCHEMA_VERSION}).`,
    );
  }
  if (typeof obj.id !== 'string' || !obj.id.trim()) {
    throw new Error('Configuration missing valid string "id".');
  }
  if (typeof obj.name !== 'string' || !obj.name.trim()) {
    throw new Error('Configuration missing valid string "name".');
  }
  if (!Array.isArray(obj.assets)) {
    throw new Error('Configuration missing "assets" array.');
  }
  for (const key of ['placements', 'relationships', 'joints', 'transmissions'] as const) {
    if (!obj[key] || typeof obj[key] !== 'object' || Array.isArray(obj[key])) {
      throw new Error(`Configuration missing valid object "${key}".`);
    }
  }
  return {
    schemaVersion: CONFIG_SCHEMA_VERSION,
    id: obj.id,
    name: obj.name,
    updatedAt: typeof obj.updatedAt === 'string' ? obj.updatedAt : new Date().toISOString(),
    assets: obj.assets as Array<{ assetId: string; revision: string }>,
    placements: obj.placements as Record<string, ComponentPlacement>,
    relationships: obj.relationships as Record<string, AssemblyRelationship>,
    joints: obj.joints as Record<JointId, JointDef>,
    transmissions: obj.transmissions as Record<string, TransmissionDef>,
  };
}

export function checkConfigCompatibility(
  config: AppConfiguration,
  manifest: CadAssetManifest,
): ConfigCompatibilityReport {
  const revisionMismatches: ConfigCompatibilityReport['revisionMismatches'] = [];
  const modifiedSourceFiles: string[] = [];
  for (const ref of config.assets) {
    if (ref.assetId === manifest.assetId) {
      if (ref.revision !== manifest.revision) {
        revisionMismatches.push({
          assetId: ref.assetId,
          expected: ref.revision,
          actual: manifest.revision,
        });
      }
      if (ref.sourceHashes && manifest.sourceHashes) {
        for (const [fileName, oldHash] of Object.entries(ref.sourceHashes)) {
          const newHash = manifest.sourceHashes[fileName];
          if (newHash && newHash !== oldHash) {
            modifiedSourceFiles.push(fileName);
          }
        }
      }
    } else {
      revisionMismatches.push({
        assetId: ref.assetId,
        expected: ref.revision,
        actual: null,
      });
    }
  }

  const manifestIds = new Set(manifest.nodes.map((n) => n.id));
  const missingInManifest: string[] = [];
  const customComponents: string[] = [];

  for (const [id, p] of Object.entries(config.placements)) {
    if (p.sourceType === 'duplicate' || p.sourceType === 'imported_extra') {
      customComponents.push(id);
      continue;
    }
    const key = p.assetNodeId ?? id;
    if (!manifestIds.has(key)) {
      missingInManifest.push(id);
    }
  }

  const newInManifest: string[] = [];
  for (const n of manifest.nodes) {
    if (!config.placements[n.id]) {
      newInManifest.push(n.id);
    }
  }

  return {
    compatible:
      revisionMismatches.length === 0 &&
      missingInManifest.length === 0 &&
      newInManifest.length === 0 &&
      modifiedSourceFiles.length === 0,
    revisionMismatches,
    missingInManifest,
    newInManifest,
    customComponents,
    modifiedSourceFiles,
  };
}

export interface AppliedConfigResult {
  placements: Record<string, ComponentPlacement>;
  rootIds: string[];
  childrenByParent: Record<string, string[]>;
  relationships: Record<string, AssemblyRelationship>;
  joints: Record<JointId, JointDef>;
  transmissions: Record<string, TransmissionDef>;
  skippedIds: string[];
  duplicatesToMount: Array<{ sourceId: string; newId: string; rootOfDuplicate: boolean }>;
}

export function applyConfigurationToManifest(
  config: AppConfiguration,
  manifest: CadAssetManifest,
  fallbackJoints: Record<JointId, JointDef>,
  fallbackTransmissions: Record<string, TransmissionDef>,
): AppliedConfigResult {
  const base = buildPlacementsFromManifest(manifest);
  const manifestIds = new Set(manifest.nodes.map((n) => n.id));
  const placements: Record<string, ComponentPlacement> = deepClone(base.placements);
  const skippedIds: string[] = [];
  const duplicateSourceIds = new Set<string>();
  const hasRevisionMismatch = config.assets.some(
    (ref) => ref.assetId === manifest.assetId && ref.revision !== manifest.revision,
  );

  // 1. Apply overrides for manifest nodes (first pass: fields & transforms)
  for (const [id, saved] of Object.entries(config.placements)) {
    if (saved.sourceType === 'duplicate') {
      if (saved.assetNodeId && manifestIds.has(saved.assetNodeId)) {
        placements[id] = deepClone(saved);
        duplicateSourceIds.add(id);
      } else {
        skippedIds.push(id);
      }
      continue;
    }
    if (saved.sourceType === 'imported_extra') {
      // External GLB files are not embedded in JSON config; skip silently into report
      skippedIds.push(id);
      continue;
    }
    if (!placements[id]) {
      skippedIds.push(id);
      continue;
    }
    const isRootNode = placements[id].parentId === null;
    const keepSavedTransform =
      isTransformModified(saved) && !(hasRevisionMismatch && isRootNode);
    placements[id] = {
      ...placements[id],
      name: saved.name || placements[id].name,
      localTransform: keepSavedTransform
        ? deepClone(saved.localTransform)
        : placements[id].localTransform,
      visible: saved.visible,
      locked: saved.locked,
    };
  }

  // 2. Apply saved parentId overrides safely (guard existence + cycles)
  for (const [id, saved] of Object.entries(config.placements)) {
    if (!placements[id]) continue;
    const savedParent = saved.parentId;
    if (savedParent === placements[id].parentId) continue;
    if (savedParent === null) {
      if (placements[id].sourceType !== 'manifest') {
        placements[id].parentId = null;
      }
      continue;
    }
    if (placements[savedParent] && !wouldCreateCycle(id, savedParent, placements)) {
      placements[id].parentId = savedParent;
    }
  }

  const { rootIds, childrenByParent } = rebuildChildrenMap(placements);

  // Identify duplicate subtree roots for Three.js cloning
  const duplicatesToMount: AppliedConfigResult['duplicatesToMount'] = [];
  for (const dupId of duplicateSourceIds) {
    const p = placements[dupId];
    const isRootOfDup = !p.parentId || !duplicateSourceIds.has(p.parentId);
    if (p.assetNodeId) {
      duplicatesToMount.push({
        sourceId: p.assetNodeId,
        newId: dupId,
        rootOfDuplicate: isRootOfDup,
      });
    }
  }

  // 3. Keep only valid relationships whose endpoints exist
  const relationships: Record<string, AssemblyRelationship> = {};
  for (const [relId, rel] of Object.entries(config.relationships)) {
    if (placements[rel.parentComponentId] && placements[rel.childComponentId]) {
      relationships[relId] = deepClone(rel);
    }
  }

  // 4. Preserve all 4 joint slots and merge transmissions
  const joints: Record<JointId, JointDef> = deepClone(fallbackJoints);
  const transmissions: Record<string, TransmissionDef> = {
    ...deepClone(fallbackTransmissions),
    ...deepClone(config.transmissions),
  };

  if (hasRevisionMismatch) {
    const cadTx = createCadDefaultTransmissions(placements);
    for (const [txId, txDef] of Object.entries(cadTx)) {
      if (!transmissions[txId]) {
        transmissions[txId] = txDef;
      }
    }
    const cadDefaults = createDefaultJointsForAssembly(placements);
    for (const jid of JOINT_IDS) {
      const savedJoint = config.joints[jid];
      const cadDefault = cadDefaults[jid];
      if (savedJoint && cadDefault) {
        if (savedJoint.status === 'unconfigured') {
          joints[jid] = cadDefault;
        } else {
          joints[jid] = {
            ...deepClone(savedJoint),
            parentComponentId: cadDefault.parentComponentId,
            childComponentId: cadDefault.childComponentId,
            additionalDrivenIds: cadDefault.additionalDrivenIds
              ? [...cadDefault.additionalDrivenIds]
              : undefined,
            origin: cadDefault.origin ? deepClone(cadDefault.origin) : undefined,
            axis: cadDefault.axis ? [...cadDefault.axis] : undefined,
          };
        }
      } else if (savedJoint) {
        joints[jid] = deepClone(savedJoint);
      } else if (cadDefault) {
        joints[jid] = cadDefault;
      }
    }
  } else {
    for (const jid of JOINT_IDS) {
      if (config.joints[jid]) {
        joints[jid] = deepClone(config.joints[jid]);
      }
    }
  }

  return {
    placements,
    rootIds,
    childrenByParent,
    relationships,
    joints,
    transmissions,
    skippedIds,
    duplicatesToMount,
  };
}

// ---------------- Safe localStorage helpers ----------------

function getStorage(): Storage | null {
  try {
    if (typeof window !== 'undefined' && window.localStorage) {
      return window.localStorage;
    }
  } catch {
    return null;
  }
  return null;
}

export function saveAutosave(config: AppConfiguration): void {
  const storage = getStorage();
  if (!storage) return;
  try {
    storage.setItem(AUTOSAVE_KEY, serializeConfiguration(config));
  } catch {
    // Ignore quota/storage errors in restricted browsers
  }
}

export function loadAutosave(): AppConfiguration | null {
  const storage = getStorage();
  if (!storage) return null;
  try {
    const raw = storage.getItem(AUTOSAVE_KEY);
    if (!raw) return null;
    return parseConfiguration(raw);
  } catch {
    return null;
  }
}

export function clearAutosave(): void {
  const storage = getStorage();
  if (!storage) return;
  try {
    storage.removeItem(AUTOSAVE_KEY);
  } catch {
    // Ignore
  }
}

export function listSavedConfigs(): AppConfiguration[] {
  const storage = getStorage();
  if (!storage) return [];
  try {
    const raw = storage.getItem(SAVED_LIST_KEY);
    if (!raw) return [];
    const parsed = JSON.parse(raw);
    if (!Array.isArray(parsed)) return [];
    const valid: AppConfiguration[] = [];
    for (const item of parsed) {
      try {
        valid.push(parseConfiguration(JSON.stringify(item)));
      } catch {
        // Skip corrupt individual entry without crashing
      }
    }
    return valid;
  } catch {
    return [];
  }
}

function writeSavedConfigs(list: AppConfiguration[]): void {
  const storage = getStorage();
  if (!storage) return;
  try {
    storage.setItem(SAVED_LIST_KEY, JSON.stringify(list));
  } catch {
    // Ignore
  }
}

export function upsertSavedConfig(config: AppConfiguration): AppConfiguration[] {
  const list = listSavedConfigs();
  const idx = list.findIndex((c) => c.id === config.id);
  const next = [...list];
  if (idx >= 0) next[idx] = config;
  else next.unshift(config);
  writeSavedConfigs(next);
  return next;
}

export function deleteSavedConfig(id: string): AppConfiguration[] {
  const next = listSavedConfigs().filter((c) => c.id !== id);
  writeSavedConfigs(next);
  return next;
}

function isValidVec3(v: unknown): v is Vec3 {
  return (
    Array.isArray(v) &&
    v.length === 3 &&
    typeof v[0] === 'number' &&
    typeof v[1] === 'number' &&
    typeof v[2] === 'number' &&
    Number.isFinite(v[0]) &&
    Number.isFinite(v[1]) &&
    Number.isFinite(v[2])
  );
}

export function savePickPlaceSession(session: PickPlaceSessionState): void {
  const storage = getStorage();
  if (!storage) return;
  try {
    storage.setItem(PICK_PLACE_SESSION_KEY, JSON.stringify(session));
  } catch {
    // Ignore quota/storage errors in restricted browsers
  }
}

export function loadPickPlaceSession(): PickPlaceSessionState | null {
  const storage = getStorage();
  if (!storage) return null;
  try {
    const raw = storage.getItem(PICK_PLACE_SESSION_KEY);
    if (!raw) return null;
    const obj = JSON.parse(raw) as Record<string, unknown>;
    if (!obj || typeof obj !== 'object' || Array.isArray(obj)) return null;
    if (!isValidVec3(obj.pickPointWorld) || !isValidVec3(obj.placePointWorld)) return null;
    if (
      typeof obj.liftHeightM !== 'number' ||
      !Number.isFinite(obj.liftHeightM) ||
      typeof obj.dwellSec !== 'number' ||
      !Number.isFinite(obj.dwellSec) ||
      typeof obj.speedScale !== 'number' ||
      !Number.isFinite(obj.speedScale) ||
      typeof obj.returnToApproach !== 'boolean' ||
      typeof obj.loop !== 'boolean'
    ) {
      return null;
    }
    if (obj.profileType !== 'scurve' && obj.profileType !== 'trapezoidal') return null;
    const rawLimits = obj.motorMaxRpmLimits;
    if (!rawLimits || typeof rawLimits !== 'object' || Array.isArray(rawLimits)) return null;
    const limitsObj = rawLimits as Record<string, unknown>;
    const motorMaxRpmLimits: Record<JointId, number> = { J1: 180, J2: 250, J3: 250, J4: 60 };
    for (const jid of JOINT_IDS) {
      const val = limitsObj[jid];
      if (typeof val !== 'number' || !Number.isFinite(val)) return null;
      motorMaxRpmLimits[jid] = Math.max(5, Math.min(600, val));
    }
    let obstacle: ObstacleCubeConfig | undefined;
    if (obj.obstacle && typeof obj.obstacle === 'object' && !Array.isArray(obj.obstacle)) {
      const obs = obj.obstacle as Record<string, unknown>;
      if (
        typeof obs.enabled === 'boolean' &&
        isValidVec3(obs.centerWorld) &&
        isValidVec3(obs.sizeM) &&
        typeof obs.safetyRadiusM === 'number' &&
        Number.isFinite(obs.safetyRadiusM)
      ) {
        obstacle = sanitizeObstacleCube({
          enabled: obs.enabled,
          centerWorld: [obs.centerWorld[0], obs.centerWorld[1], obs.centerWorld[2]],
          sizeM: [obs.sizeM[0], obs.sizeM[1], obs.sizeM[2]],
          safetyRadiusM: obs.safetyRadiusM,
          linkCylinderRadiusM:
            typeof obs.linkCylinderRadiusM === 'number' &&
            Number.isFinite(obs.linkCylinderRadiusM)
              ? obs.linkCylinderRadiusM
              : undefined,
        });
      }
    }
    let linkCylinderRadiusM: number | undefined;
    if (typeof obj.linkCylinderRadiusM === 'number' && Number.isFinite(obj.linkCylinderRadiusM)) {
      linkCylinderRadiusM = Math.max(
        MIN_LINK_CYLINDER_RADIUS_M,
        Math.min(MAX_LINK_CYLINDER_RADIUS_M, obj.linkCylinderRadiusM),
      );
    }

    let obstacles: ObstacleCubeItem[] | undefined;
    if (Array.isArray(obj.obstacles)) {
      const parsed: ObstacleCubeItem[] = [];
      for (let i = 0; i < obj.obstacles.length; i++) {
        const raw = obj.obstacles[i];
        if (!raw || typeof raw !== 'object' || Array.isArray(raw)) continue;
        const obs = raw as Record<string, unknown>;
        if (
          typeof obs.enabled !== 'boolean' ||
          !isValidVec3(obs.centerWorld) ||
          !isValidVec3(obs.sizeM) ||
          typeof obs.safetyRadiusM !== 'number' ||
          !Number.isFinite(obs.safetyRadiusM)
        ) {
          continue;
        }
        const id =
          typeof obs.id === 'string' && obs.id.trim() ? obs.id.trim() : `obs_${i + 1}`;
        const name =
          typeof obs.name === 'string' && obs.name.trim() ? obs.name.trim() : `Cube ${i + 1}`;
        const san = sanitizeObstacleCube({
          id,
          name,
          enabled: obs.enabled,
          centerWorld: [obs.centerWorld[0], obs.centerWorld[1], obs.centerWorld[2]],
          sizeM: [obs.sizeM[0], obs.sizeM[1], obs.sizeM[2]],
          safetyRadiusM: obs.safetyRadiusM,
          linkCylinderRadiusM:
            typeof obs.linkCylinderRadiusM === 'number' &&
            Number.isFinite(obs.linkCylinderRadiusM)
              ? obs.linkCylinderRadiusM
              : (linkCylinderRadiusM ?? DEFAULT_LINK_CYLINDER_RADIUS_M),
        });
        parsed.push({ ...san, id, name });
      }
      obstacles = parsed;
    } else if (obstacle) {
      // Legacy single-obstacle migration
      obstacles = [{ ...obstacle, id: 'obs_1', name: 'Cube 1' }];
    }

    const selectedObstacleId =
      typeof obj.selectedObstacleId === 'string' && obj.selectedObstacleId.trim()
        ? obj.selectedObstacleId.trim()
        : obstacles && obstacles.length > 0
          ? obstacles[0].id
          : null;

    return {
      pickPointWorld: [obj.pickPointWorld[0], obj.pickPointWorld[1], obj.pickPointWorld[2]],
      placePointWorld: [obj.placePointWorld[0], obj.placePointWorld[1], obj.placePointWorld[2]],
      liftHeightM: Math.max(0.01, Math.min(0.25, obj.liftHeightM)),
      dwellSec: Math.max(0, Math.min(3.0, obj.dwellSec)),
      speedScale: Math.max(0.25, Math.min(2.5, obj.speedScale)),
      returnToApproach: obj.returnToApproach,
      loop: obj.loop,
      profileType: obj.profileType,
      motorMaxRpmLimits,
      obstacle,
      obstacles,
      selectedObstacleId,
      linkCylinderRadiusM:
        linkCylinderRadiusM ?? obstacle?.linkCylinderRadiusM ?? DEFAULT_LINK_CYLINDER_RADIUS_M,
    };
  } catch {
    return null;
  }
}

export function clearPickPlaceSession(): void {
  const storage = getStorage();
  if (!storage) return;
  try {
    storage.removeItem(PICK_PLACE_SESSION_KEY);
  } catch {
    // Ignore
  }
}
