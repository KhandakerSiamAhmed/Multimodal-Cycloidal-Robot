import { create } from 'zustand';
import {
  collectSubtreeIds,
  computeReparentLocalTransform,
  rebuildChildrenMap,
  worldToLocalTransform,
  wouldCreateCycle,
} from '../core/assembly/transforms';
import {
  applyConfigurationToManifest,
  checkConfigCompatibility,
  createConfiguration,
  deleteSavedConfig as deleteSavedConfigStorage,
  listSavedConfigs,
  saveAutosave,
  upsertSavedConfig,
} from '../core/config/ConfigurationManager';
import {
  buildCollisionBaseline,
  detectCollisions,
  EMPTY_COLLISION_REPORT,
  totalPenetration,
} from '../core/collision/CollisionEngine';
import { solveAnalytical2DofIk } from '../core/kinematics/AnalyticalIk2Dof';
import {
  getDefaultEndEffector,
  getDrivingJointIds,
  solveInverseKinematics,
} from '../core/kinematics/InverseKinematicsSolver';
import {
  computeEndEffectorWorldPose,
  computeForwardKinematics,
  computeJointOutput,
  createRevADefaultJoints,
  isJointConfigured,
  JOINT_ORDER,
} from '../core/kinematics/KinematicsEngine';
import { stepJointMotor } from '../core/simulation/MotorSimulator';
import { defaultTransmissionModel } from '../core/transmission/TransmissionModel';
import type {
  Esp32TelemetryPacket,
  HardwareConnectionState,
  HardwareEncoderSide,
  HardwareMotorMode,
  HardwareTransport,
} from '../hardware/HardwareInterface';
import type {
  AppConfiguration,
  AssemblyRelationship,
  CadAssetCatalog,
  CadAssetManifest,
  CadLoadStatus,
  CameraMode,
  CollisionBehavior,
  CollisionReport,
  ComponentPlacement,
  ConfigCompatibilityReport,
  EndEffectorConfig,
  IkBranchPreference,
  IkSolveResult,
  IkSolverMode,
  JointDef,
  JointId,
  LocalTransform,
  MotionPanelTab,
  PartLocalBounds,
  TransformMode,
  TransformSpace,
  TransmissionDef,
  Vec3,
  ViewPreset,
} from '../core/types';

export interface ViewRequest {
  preset: ViewPreset;
  nonce: number;
}

export interface PendingConfigApply {
  config: AppConfiguration;
  report: ConfigCompatibilityReport;
}

export interface DuplicateMountSpec {
  sourceId: string;
  idMap: Record<string, string>;
}

export interface AppDataState {
  cameraMode: CameraMode;
  showGrid: boolean;
  showAxes: boolean;
  showJointAxes: boolean;
  transformMode: TransformMode;
  transformSpace: TransformSpace;
  viewRequest: ViewRequest | null;
  selectedComponentId: string | null;
  cadStatus: CadLoadStatus;
  cadError: string | null;
  catalog: CadAssetCatalog | null;
  activeAssetUrl: string;
  manifest: CadAssetManifest | null;
  rootComponentIds: string[];
  childrenByParent: Record<string, string[]>;
  reloadNonce: number;
  components: Record<string, ComponentPlacement>;
  relationships: Record<string, AssemblyRelationship>;
  transmissions: Record<string, TransmissionDef>;
  joints: Record<JointId, JointDef>;
  runningJoints: Record<JointId, boolean>;
  jointWarnings: Record<JointId, string | null>;
  editingJointId: JointId | null;
  motionTab: MotionPanelTab;
  ikEnabled: boolean;
  ikLiveSolve: boolean;
  ikSolverMode: IkSolverMode;
  ikBranchPreference: IkBranchPreference;
  ikEndEffector: EndEffectorConfig | null;
  ikTargetWorld: Vec3 | null;
  ikLastResult: IkSolveResult | null;
  partLocalBounds: Record<string, PartLocalBounds>;
  collisionEnabled: boolean;
  collisionBehavior: CollisionBehavior;
  collisionCheckGround: boolean;
  collisionAllowedPairs: string[];
  collisionRestBelowGroundIds: string[];
  collisionReport: CollisionReport;
  hardwarePanelOpen: boolean;
  hardwareState: HardwareConnectionState;
  hardwareTransport: HardwareTransport;
  hardwareHost: string;
  hardwareTargetJoint: JointId;
  hardwareEncoderSide: HardwareEncoderSide;
  hardwareMotorMode: HardwareMotorMode;
  hardwareSoftZeroDeg: number | null;
  hardwareTelemetry: Esp32TelemetryPacket | null;
  hardwareHz: number;
  hardwareError: string | null;
  activeConfigId: string | null;
  activeConfigName: string;
  isDirty: boolean;
  savedConfigs: AppConfiguration[];
  pendingConfigApply: PendingConfigApply | null;
  configDialogOpen: boolean;
  statusMessage: string | null;
}

export interface AppStore extends AppDataState {
  setCameraMode: (mode: CameraMode) => void;
  toggleGrid: () => void;
  toggleAxes: () => void;
  toggleJointAxes: () => void;
  setTransformMode: (mode: TransformMode) => void;
  setTransformSpace: (space: TransformSpace) => void;
  requestView: (preset: ViewPreset) => void;
  selectComponent: (id: string | null) => void;
  setCadLoading: () => void;
  setCadLoaded: (
    manifest: CadAssetManifest,
    placements: Record<string, ComponentPlacement>,
    rootIds: string[],
    childrenByParent: Record<string, string[]>,
    partLocalBounds?: Record<string, PartLocalBounds>,
  ) => void;
  setCadError: (error: string) => void;
  setCatalog: (catalog: CadAssetCatalog) => void;
  selectCadRevision: (assetUrl: string) => void;
  triggerCadReload: () => void;
  setConfigDialogOpen: (open: boolean) => void;
  setStatusMessage: (msg: string | null) => void;

  // Layer 2: Component management & placement
  setComponentVisibility: (id: string, visible: boolean) => void;
  setComponentLocked: (id: string, locked: boolean) => void;
  renameComponent: (id: string, name: string) => void;
  setComponentLocalTransform: (id: string, transform: LocalTransform, markDirty?: boolean) => void;
  setComponentWorldTransform: (id: string, worldTransform: LocalTransform) => void;
  resetComponentTransform: (id: string) => void;
  resetAllTransforms: () => void;
  reparentComponent: (id: string, newParentId: string | null) => { ok: boolean; error?: string };
  addDuplicatedSubtree: (sourceId: string) => Record<string, string> | null;
  addExtraComponent: (
    nodeId: string,
    name: string,
    parentId: string | null,
    sourceFileName: string,
    localBounds?: PartLocalBounds | null,
  ) => void;
  deleteComponent: (id: string) => { ok: boolean; error?: string };

  // Layer 3: Mechanical relationships (independent of Layer 2 placement edits)
  upsertRelationship: (rel: AssemblyRelationship) => void;
  deleteRelationship: (id: string) => void;

  // Layer 4: Joints, transmissions & motor simulation
  setEditingJointId: (id: JointId | null) => void;
  applyDefaultRevAJointsIfUnconfigured: () => void;
  resetRevADefaultJoints: (targetId?: JointId) => void;
  updateJointConfig: (id: JointId, patch: Partial<JointDef>) => void;
  upsertTransmission: (tx: TransmissionDef) => void;
  setJointMotorAngleRad: (
    id: JointId,
    angleRad: number,
    options?: { allowCollision?: boolean },
  ) => void;
  setJointOutputAngleRad: (
    id: JointId,
    outputAngleRad: number,
    options?: { allowCollision?: boolean },
  ) => void;
  setJointMotorVelocityRad: (id: JointId, velocityRadPerSec: number) => void;
  setJointRunning: (id: JointId, running: boolean) => void;
  flipJointVelocityDirection: (id: JointId) => void;
  stopAllJoints: () => void;
  homeAllJoints: () => void;
  stepSimulation: (dtSec: number) => void;

  // Inverse Kinematics
  setMotionTab: (tab: MotionPanelTab) => void;
  initDefaultIkEndEffector: () => void;
  setIkEnabled: (enabled: boolean) => void;
  setIkLiveSolve: (live: boolean) => void;
  setIkSolverMode: (mode: IkSolverMode) => void;
  setIkBranchPreference: (pref: IkBranchPreference) => void;
  setIkEndEffector: (config: EndEffectorConfig) => void;
  snapIkTargetToCurrentTcp: () => void;
  setIkTargetWorld: (pos: Vec3, options?: { solve?: boolean; multiStart?: boolean }) => void;
  solveIkToTarget: (
    targetOverride?: Vec3,
    options?: { multiStart?: boolean },
  ) => IkSolveResult | null;

  // Collision Detection
  setCollisionEnabled: (enabled: boolean) => void;
  setCollisionBehavior: (behavior: CollisionBehavior) => void;
  setCollisionCheckGround: (check: boolean) => void;
  recomputeCollisionBaseline: () => void;
  evaluateCurrentCollisions: () => CollisionReport;

  // ESP32-C6 live hardware telemetry & control
  setHardwarePanelOpen: (open: boolean) => void;
  setHardwareState: (state: HardwareConnectionState, error?: string | null) => void;
  setHardwareTransport: (transport: HardwareTransport) => void;
  setHardwareHost: (host: string) => void;
  setHardwareTargetJoint: (jointId: JointId) => void;
  setHardwareEncoderSide: (side: HardwareEncoderSide) => void;
  setHardwareMotorMode: (mode: HardwareMotorMode) => void;
  setHardwareSoftZero: (angleDeg: number) => void;
  clearHardwareSoftZero: () => void;
  setHardwareHz: (hz: number) => void;
  applyHardwareTelemetry: (packet: Esp32TelemetryPacket) => void;

  // Configuration persistence
  saveCurrentConfig: (name?: string) => AppConfiguration;
  duplicateSavedConfig: (sourceId: string, newName: string) => void;
  renameSavedConfig: (id: string, newName: string) => void;
  deleteSavedConfig: (id: string) => void;
  requestApplyConfig: (
    config: AppConfiguration,
  ) => { applied: boolean; duplicatesToMount?: Array<{ sourceId: string; newId: string; rootOfDuplicate: boolean }> };
  confirmApplyPendingConfig: () => Array<{
    sourceId: string;
    newId: string;
    rootOfDuplicate: boolean;
  }>;
  cancelPendingConfig: () => void;
}

export function createInitialState(): AppDataState {
  const transmissions: Record<string, TransmissionDef> = {
    TX_BASE: {
      id: 'TX_BASE',
      name: 'Base Cycloidal (11:1)',
      ratio: 11,
      verified: true,
    },
    TX_SHOULDER: {
      id: 'TX_SHOULDER',
      name: 'Shoulder GT2 + Cycloidal (22:1)',
      ratio: 22,
      verified: true,
    },
  };

  const joints: Record<JointId, JointDef> = {
    J1: {
      id: 'J1',
      name: 'Base',
      status: 'unconfigured',
      zeroOffset: 0,
      direction: 1,
      transmissionId: 'TX_BASE',
      motorAngleRad: 0,
      motorVelocityRadPerSec: 0,
    },
    J2: {
      id: 'J2',
      name: 'Shoulder',
      status: 'unconfigured',
      zeroOffset: 0,
      direction: 1,
      transmissionId: 'TX_SHOULDER',
      motorAngleRad: 0,
      motorVelocityRadPerSec: 0,
    },
    J3: {
      id: 'J3',
      name: 'Joint 3',
      status: 'unconfigured',
      zeroOffset: 0,
      direction: 1,
      motorAngleRad: 0,
      motorVelocityRadPerSec: 0,
    },
    J4: {
      id: 'J4',
      name: 'Joint 4',
      status: 'unconfigured',
      zeroOffset: 0,
      direction: 1,
      motorAngleRad: 0,
      motorVelocityRadPerSec: 0,
    },
  };

  return {
    cameraMode: 'perspective',
    showGrid: true,
    showAxes: true,
    showJointAxes: true,
    transformMode: 'select',
    transformSpace: 'local',
    viewRequest: null,
    selectedComponentId: null,
    cadStatus: 'idle',
    cadError: null,
    catalog: null,
    activeAssetUrl: '/models/current_assembly/rev_A',
    manifest: null,
    rootComponentIds: [],
    childrenByParent: {},
    reloadNonce: 0,
    components: {},
    relationships: {},
    transmissions,
    joints,
    runningJoints: { J1: false, J2: false, J3: false, J4: false },
    jointWarnings: { J1: null, J2: null, J3: null, J4: null },
    editingJointId: null,
    motionTab: 'fk',
    ikEnabled: false,
    ikLiveSolve: true,
    ikSolverMode: 'analytical_2dof',
    ikBranchPreference: 'auto',
    ikEndEffector: null,
    ikTargetWorld: null,
    ikLastResult: null,
    partLocalBounds: {},
    collisionEnabled: true,
    collisionBehavior: 'stop',
    collisionCheckGround: true,
    collisionAllowedPairs: [],
    collisionRestBelowGroundIds: [],
    collisionReport: EMPTY_COLLISION_REPORT,
    hardwarePanelOpen: false,
    hardwareState: 'disconnected',
    hardwareTransport: 'serial',
    hardwareHost: 'joint1.local',
    hardwareTargetJoint: 'J1',
    hardwareEncoderSide: 'motor',
    hardwareMotorMode: 'continuous',
    hardwareSoftZeroDeg: null,
    hardwareTelemetry: null,
    hardwareHz: 0,
    hardwareError: null,
    activeConfigId: null,
    activeConfigName: 'Working Assembly',
    isDirty: false,
    savedConfigs: listSavedConfigs(),
    pendingConfigApply: null,
    configDialogOpen: false,
    statusMessage: null,
  };
}

let viewNonce = 0;

function cloneTransform(t: LocalTransform): LocalTransform {
  return {
    position: [t.position[0], t.position[1], t.position[2]],
    rotation: [t.rotation[0], t.rotation[1], t.rotation[2], t.rotation[3]],
  };
}

function checkCandidateJoints(
  s: AppDataState,
  candidateJoints: Record<JointId, JointDef>,
  allowCollision = false,
): { blocked: boolean; report: CollisionReport } {
  if (!s.collisionEnabled || Object.keys(s.partLocalBounds).length === 0) {
    return { blocked: false, report: EMPTY_COLLISION_REPORT };
  }
  const allowedSet = new Set(s.collisionAllowedPairs);
  const restBelowSet = new Set(s.collisionRestBelowGroundIds);
  const candReport = detectCollisions({
    placements: s.components,
    localBounds: s.partLocalBounds,
    joints: candidateJoints,
    transmissions: s.transmissions,
    allowedPairs: allowedSet,
    restBelowGroundIds: restBelowSet,
    checkGroundPlane: s.collisionCheckGround,
  });

  if (!candReport.hasCollision || allowCollision || s.collisionBehavior === 'warn') {
    return { blocked: false, report: candReport };
  }

  // In 'stop' mode, allow steps that strictly reduce existing penetration so the user can escape
  const curReport = detectCollisions({
    placements: s.components,
    localBounds: s.partLocalBounds,
    joints: s.joints,
    transmissions: s.transmissions,
    allowedPairs: allowedSet,
    restBelowGroundIds: restBelowSet,
    checkGroundPlane: s.collisionCheckGround,
  });
  if (
    curReport.hasCollision &&
    totalPenetration(candReport) < totalPenetration(curReport) - 1e-5
  ) {
    return { blocked: false, report: candReport };
  }

  return { blocked: true, report: candReport };
}

export const useAppStore = create<AppStore>((set, get) => ({
  ...createInitialState(),
  setCameraMode: (cameraMode) => set({ cameraMode }),
  toggleGrid: () => set((s) => ({ showGrid: !s.showGrid })),
  toggleAxes: () => set((s) => ({ showAxes: !s.showAxes })),
  toggleJointAxes: () => set((s) => ({ showJointAxes: !s.showJointAxes })),
  setTransformMode: (transformMode) => set({ transformMode }),
  setTransformSpace: (transformSpace) => set({ transformSpace }),
  requestView: (preset) => set({ viewRequest: { preset, nonce: ++viewNonce } }),
  selectComponent: (selectedComponentId) => set({ selectedComponentId }),
  setCadLoading: () => set({ cadStatus: 'loading', cadError: null }),
  setCadLoaded: (manifest, components, rootComponentIds, childrenByParent, partLocalBounds) =>
    set({
      cadStatus: 'loaded',
      cadError: null,
      manifest,
      components,
      rootComponentIds,
      childrenByParent,
      partLocalBounds: partLocalBounds ?? {},
      collisionAllowedPairs: [],
      collisionRestBelowGroundIds: [],
      collisionReport: EMPTY_COLLISION_REPORT,
      isDirty: false,
    }),
  setCadError: (cadError) => set({ cadStatus: 'error', cadError }),
  setCatalog: (catalog) => set({ catalog }),
  selectCadRevision: (activeAssetUrl) =>
    set((s) => ({
      activeAssetUrl,
      reloadNonce: s.reloadNonce + 1,
    })),
  triggerCadReload: () => set((s) => ({ reloadNonce: s.reloadNonce + 1 })),
  setConfigDialogOpen: (configDialogOpen) => set({ configDialogOpen }),
  setStatusMessage: (statusMessage) => set({ statusMessage }),

  setComponentVisibility: (id, visible) =>
    set((s) => {
      const comp = s.components[id];
      if (!comp || comp.visible === visible) return s;
      return {
        components: { ...s.components, [id]: { ...comp, visible } },
        isDirty: true,
      };
    }),

  setComponentLocked: (id, locked) =>
    set((s) => {
      const comp = s.components[id];
      if (!comp || comp.locked === locked) return s;
      return {
        components: { ...s.components, [id]: { ...comp, locked } },
        isDirty: true,
      };
    }),

  renameComponent: (id, name) =>
    set((s) => {
      const trimmed = name.trim();
      const comp = s.components[id];
      if (!comp || !trimmed || comp.name === trimmed) return s;
      return {
        components: { ...s.components, [id]: { ...comp, name: trimmed } },
        isDirty: true,
      };
    }),

  setComponentLocalTransform: (id, transform, markDirty = true) =>
    set((s) => {
      const comp = s.components[id];
      if (!comp || comp.locked) return s;
      return {
        components: {
          ...s.components,
          [id]: { ...comp, localTransform: cloneTransform(transform) },
        },
        isDirty: markDirty ? true : s.isDirty,
      };
    }),

  setComponentWorldTransform: (id, worldTransform) =>
    set((s) => {
      const comp = s.components[id];
      if (!comp || comp.locked) return s;
      const localTransform = worldToLocalTransform(comp.parentId, worldTransform, s.components);
      return {
        components: {
          ...s.components,
          [id]: { ...comp, localTransform },
        },
        isDirty: true,
      };
    }),

  resetComponentTransform: (id) =>
    set((s) => {
      const comp = s.components[id];
      if (!comp || comp.locked) return s;
      return {
        components: {
          ...s.components,
          [id]: { ...comp, localTransform: cloneTransform(comp.importedTransform) },
        },
        isDirty: true,
      };
    }),

  resetAllTransforms: () =>
    set((s) => {
      const next: Record<string, ComponentPlacement> = {};
      for (const [id, comp] of Object.entries(s.components)) {
        next[id] = comp.locked
          ? comp
          : { ...comp, localTransform: cloneTransform(comp.importedTransform) };
      }
      return { components: next, isDirty: true, statusMessage: 'Restored unlocked transforms to imported CAD positions.' };
    }),

  reparentComponent: (id, newParentId) => {
    const s = get();
    const comp = s.components[id];
    if (!comp) return { ok: false, error: 'Component not found.' };
    if (comp.locked) return { ok: false, error: 'Component is locked.' };
    if (comp.parentId === null && s.rootComponentIds.includes(id)) {
      return { ok: false, error: 'Root assembly cannot be reparented.' };
    }
    if (newParentId !== null && !s.components[newParentId]) {
      return { ok: false, error: 'Target parent does not exist.' };
    }
    if (wouldCreateCycle(id, newParentId, s.components)) {
      return { ok: false, error: 'Cannot parent a component under itself or its descendant.' };
    }
    if (comp.parentId === newParentId) return { ok: true };

    const newLocal = computeReparentLocalTransform(id, newParentId, s.components);
    const nextComponents: Record<string, ComponentPlacement> = {
      ...s.components,
      [id]: {
        ...comp,
        parentId: newParentId,
        localTransform: newLocal,
      },
    };
    const { rootIds, childrenByParent } = rebuildChildrenMap(nextComponents);
    set({
      components: nextComponents,
      rootComponentIds: rootIds,
      childrenByParent,
      isDirty: true,
    });
    return { ok: true };
  },

  addDuplicatedSubtree: (sourceId) => {
    const s = get();
    const sourceComp = s.components[sourceId];
    if (!sourceComp) return null;
    const subtreeIds = collectSubtreeIds(sourceId, s.childrenByParent);

    let copyNum = 1;
    while (s.components[`${sourceId}__copy_${copyNum}`]) copyNum++;
    const suffix = `__copy_${copyNum}`;

    const idMap: Record<string, string> = {};
    for (const origId of subtreeIds) {
      let candidate = `${origId}${suffix}`;
      let extra = 2;
      while (s.components[candidate]) candidate = `${origId}${suffix}_${extra++}`;
      idMap[origId] = candidate;
    }

    const nextComponents: Record<string, ComponentPlacement> = { ...s.components };
    const nextBounds: Record<string, PartLocalBounds> = { ...s.partLocalBounds };
    for (const origId of subtreeIds) {
      const orig = s.components[origId];
      const newId = idMap[origId];
      if (nextBounds[origId]) {
        nextBounds[newId] = {
          center: [...nextBounds[origId].center],
          halfExtents: [...nextBounds[origId].halfExtents],
        };
      }
      const isRootOfCopy = origId === sourceId;
      const newParentId = isRootOfCopy ? orig.parentId : (orig.parentId ? idMap[orig.parentId] : null);
      const localTransform = cloneTransform(orig.localTransform);
      if (isRootOfCopy) {
        // Offset root copy slightly (+10 mm X) so the duplicate is visibly distinct
        localTransform.position[0] += 0.01;
      }
      nextComponents[newId] = {
        id: newId,
        name: isRootOfCopy ? `${orig.name} (Copy ${copyNum})` : orig.name,
        parentId: newParentId,
        assetNodeId: orig.assetNodeId,
        sourceType: 'duplicate',
        sourceFileName: orig.sourceFileName,
        localTransform,
        importedTransform: cloneTransform(localTransform),
        visible: orig.visible,
        locked: false,
      };
    }

    const { rootIds, childrenByParent } = rebuildChildrenMap(nextComponents);
    set({
      components: nextComponents,
      partLocalBounds: nextBounds,
      rootComponentIds: rootIds,
      childrenByParent,
      selectedComponentId: idMap[sourceId],
      isDirty: true,
      statusMessage: `Duplicated "${sourceComp.name}".`,
    });
    return idMap;
  },

  addExtraComponent: (nodeId, name, parentId, sourceFileName, localBounds) =>
    set((s) => {
      const identity: LocalTransform = { position: [0, 0, 0], rotation: [0, 0, 0, 1] };
      const nextComponents: Record<string, ComponentPlacement> = {
        ...s.components,
        [nodeId]: {
          id: nodeId,
          name,
          parentId,
          assetNodeId: null,
          sourceType: 'imported_extra',
          sourceFileName,
          localTransform: cloneTransform(identity),
          importedTransform: cloneTransform(identity),
          visible: true,
          locked: false,
        },
      };
      const nextBounds = localBounds
        ? { ...s.partLocalBounds, [nodeId]: localBounds }
        : s.partLocalBounds;
      const { rootIds, childrenByParent } = rebuildChildrenMap(nextComponents);
      return {
        components: nextComponents,
        partLocalBounds: nextBounds,
        rootComponentIds: rootIds,
        childrenByParent,
        selectedComponentId: nodeId,
        isDirty: true,
        statusMessage: `Imported extra component "${name}".`,
      };
    }),

  deleteComponent: (id) => {
    const s = get();
    const comp = s.components[id];
    if (!comp) return { ok: false, error: 'Component not found.' };
    if (comp.locked) return { ok: false, error: 'Component is locked. Unlock before deleting.' };
    if (comp.parentId === null && s.rootComponentIds.includes(id)) {
      return { ok: false, error: 'Root assembly cannot be deleted.' };
    }
    const subtreeIds = collectSubtreeIds(id, s.childrenByParent);
    const deleteSet = new Set(subtreeIds);

    const nextComponents: Record<string, ComponentPlacement> = {};
    for (const [cid, c] of Object.entries(s.components)) {
      if (!deleteSet.has(cid)) nextComponents[cid] = c;
    }

    const nextRelationships: Record<string, AssemblyRelationship> = {};
    for (const [rid, rel] of Object.entries(s.relationships)) {
      if (!deleteSet.has(rel.parentComponentId) && !deleteSet.has(rel.childComponentId)) {
        nextRelationships[rid] = rel;
      }
    }

    const { rootIds, childrenByParent } = rebuildChildrenMap(nextComponents);
    const nextSelected =
      s.selectedComponentId && deleteSet.has(s.selectedComponentId) ? null : s.selectedComponentId;

    set({
      components: nextComponents,
      relationships: nextRelationships,
      rootComponentIds: rootIds,
      childrenByParent,
      selectedComponentId: nextSelected,
      isDirty: true,
      statusMessage: `Deleted "${comp.name}" (${subtreeIds.length} node(s)).`,
    });
    return { ok: true };
  },

  upsertRelationship: (rel) =>
    set((s) => ({
      relationships: { ...s.relationships, [rel.id]: rel },
      isDirty: true,
    })),

  deleteRelationship: (id) =>
    set((s) => {
      const next = { ...s.relationships };
      delete next[id];
      return { relationships: next, isDirty: true };
    }),

  setEditingJointId: (editingJointId) => set({ editingJointId }),

  applyDefaultRevAJointsIfUnconfigured: () =>
    set((s) => {
      const defaults = createRevADefaultJoints(s.components);
      if (Object.keys(defaults).length === 0) return s;
      let changed = false;
      const nextJoints = { ...s.joints };
      for (const jid of JOINT_ORDER) {
        if (s.joints[jid].status === 'unconfigured' && defaults[jid]) {
          nextJoints[jid] = defaults[jid]!;
          changed = true;
        }
      }
      if (!changed) return s;
      return { joints: nextJoints };
    }),

  resetRevADefaultJoints: (targetId) => {
    set((s) => {
      const defaults = createRevADefaultJoints(s.components);
      const targets = targetId ? [targetId] : JOINT_ORDER;
      let changed = false;
      const nextJoints = { ...s.joints };
      const nextRunning = { ...s.runningJoints };
      const nextWarnings = { ...s.jointWarnings };
      for (const jid of targets) {
        if (defaults[jid]) {
          nextJoints[jid] = defaults[jid]!;
          nextRunning[jid] = false;
          nextWarnings[jid] = null;
          changed = true;
        }
      }
      if (!changed) return s;
      return {
        joints: nextJoints,
        runningJoints: nextRunning,
        jointWarnings: nextWarnings,
        isDirty: true,
        statusMessage: targetId
          ? `Reset ${targetId} to verified CAD centreline.`
          : 'Reset J1 & J2 to verified CAD centrelines.',
      };
    });
    get().recomputeCollisionBaseline();
  },

  updateJointConfig: (id, patch) => {
    set((s) => {
      const nextJoint: JointDef = { ...s.joints[id], ...patch, id };
      const stillConfigured = isJointConfigured(nextJoint, s.transmissions);
      return {
        joints: { ...s.joints, [id]: nextJoint },
        runningJoints: stillConfigured
          ? s.runningJoints
          : { ...s.runningJoints, [id]: false },
        jointWarnings: { ...s.jointWarnings, [id]: null },
        isDirty: true,
      };
    });
    get().recomputeCollisionBaseline();
  },

  upsertTransmission: (tx) =>
    set((s) => ({
      transmissions: { ...s.transmissions, [tx.id]: tx },
      isDirty: true,
    })),

  setJointMotorAngleRad: (id, angleRad, options) =>
    set((s) => {
      if (!Number.isFinite(angleRad)) return s;
      const joint = s.joints[id];
      const tx = joint.transmissionId ? s.transmissions[joint.transmissionId] : undefined;
      if (!isJointConfigured(joint, s.transmissions) || !tx) return s;

      const candidate = { ...joint, motorAngleRad: angleRad };
      const computed = computeJointOutput(candidate, s.transmissions);
      let finalMotorAngle = angleRad;
      let warning: string | null = null;
      if (computed.clampedToLimit !== null) {
        finalMotorAngle = defaultTransmissionModel.invertOutputAngle(computed.outputAngleRad, {
          ratio: tx.ratio,
          direction: joint.direction,
          zeroOffsetRad: joint.zeroOffset,
        });
        warning = `Clamped to ${computed.clampedToLimit} limit (${((computed.outputAngleRad * 180) / Math.PI).toFixed(1)}°)`;
      }
      const nextJoints = { ...s.joints, [id]: { ...joint, motorAngleRad: finalMotorAngle } };
      const colCheck = checkCandidateJoints(s, nextJoints, options?.allowCollision ?? false);
      if (colCheck.blocked) {
        return {
          collisionReport: colCheck.report,
          jointWarnings: { ...s.jointWarnings, [id]: 'Blocked: collision detected' },
        };
      }
      return {
        joints: nextJoints,
        collisionReport: colCheck.report,
        jointWarnings: { ...s.jointWarnings, [id]: warning },
      };
    }),

  setJointOutputAngleRad: (id, outputAngleRad, options) =>
    set((s) => {
      if (!Number.isFinite(outputAngleRad)) return s;
      const joint = s.joints[id];
      const tx = joint.transmissionId ? s.transmissions[joint.transmissionId] : undefined;
      if (!isJointConfigured(joint, s.transmissions) || !tx) return s;

      let targetOut = outputAngleRad;
      let warning: string | null = null;
      if (joint.limits != null) {
        if (targetOut < joint.limits.min) {
          targetOut = joint.limits.min;
          warning = `Clamped to min limit (${((targetOut * 180) / Math.PI).toFixed(1)}°)`;
        } else if (targetOut > joint.limits.max) {
          targetOut = joint.limits.max;
          warning = `Clamped to max limit (${((targetOut * 180) / Math.PI).toFixed(1)}°)`;
        }
      }

      const motorAngleRad = defaultTransmissionModel.invertOutputAngle(targetOut, {
        ratio: tx.ratio,
        direction: joint.direction,
        zeroOffsetRad: joint.zeroOffset,
      });

      const nextJoints = { ...s.joints, [id]: { ...joint, motorAngleRad } };
      const colCheck = checkCandidateJoints(s, nextJoints, options?.allowCollision ?? false);
      if (colCheck.blocked) {
        return {
          collisionReport: colCheck.report,
          jointWarnings: { ...s.jointWarnings, [id]: 'Blocked: collision detected' },
        };
      }
      return {
        joints: nextJoints,
        collisionReport: colCheck.report,
        jointWarnings: { ...s.jointWarnings, [id]: warning },
      };
    }),

  setJointMotorVelocityRad: (id, velocityRadPerSec) =>
    set((s) => {
      if (!Number.isFinite(velocityRadPerSec)) return s;
      return {
        joints: { ...s.joints, [id]: { ...s.joints[id], motorVelocityRadPerSec: velocityRadPerSec } },
      };
    }),

  setJointRunning: (id, running) =>
    set((s) => {
      const joint = s.joints[id];
      if (running && !isJointConfigured(joint, s.transmissions)) return s;
      const nextVel =
        running && Math.abs(joint.motorVelocityRadPerSec) < 1e-6
          ? Math.PI / 2
          : joint.motorVelocityRadPerSec;
      return {
        joints:
          nextVel === joint.motorVelocityRadPerSec
            ? s.joints
            : { ...s.joints, [id]: { ...joint, motorVelocityRadPerSec: nextVel } },
        runningJoints: { ...s.runningJoints, [id]: running },
        jointWarnings: running ? { ...s.jointWarnings, [id]: null } : s.jointWarnings,
      };
    }),

  flipJointVelocityDirection: (id) =>
    set((s) => {
      const v = s.joints[id].motorVelocityRadPerSec;
      const nextV = Math.abs(v) < 1e-6 ? -Math.PI / 2 : -v;
      return {
        joints: { ...s.joints, [id]: { ...s.joints[id], motorVelocityRadPerSec: nextV } },
      };
    }),

  stopAllJoints: () =>
    set({ runningJoints: { J1: false, J2: false, J3: false, J4: false } }),

  homeAllJoints: () => {
    set((s) => {
      const nextJoints = { ...s.joints };
      for (const jid of JOINT_ORDER) {
        nextJoints[jid] = { ...nextJoints[jid], motorAngleRad: 0 };
      }
      return {
        joints: nextJoints,
        runningJoints: { J1: false, J2: false, J3: false, J4: false },
        jointWarnings: { J1: null, J2: null, J3: null, J4: null },
      };
    });
    get().evaluateCurrentCollisions();
  },

  stepSimulation: (dtSec) =>
    set((s) => {
      let changed = false;
      const nextJoints = { ...s.joints };
      const nextRunning = { ...s.runningJoints };
      const nextWarnings = { ...s.jointWarnings };
      const steppedIds: JointId[] = [];

      for (const jid of JOINT_ORDER) {
        if (!s.runningJoints[jid]) continue;
        const step = stepJointMotor(s.joints[jid], s.transmissions, true, dtSec);
        changed = true;
        steppedIds.push(jid);
        nextJoints[jid] = { ...s.joints[jid], motorAngleRad: step.motorAngleRad };
        nextRunning[jid] = step.isRunning;
        if (step.limitWarning) nextWarnings[jid] = step.limitWarning;
      }

      if (!changed) return s;

      const colCheck = checkCandidateJoints(s, nextJoints, false);
      if (colCheck.blocked) {
        const stoppedWarnings = { ...s.jointWarnings };
        for (const jid of steppedIds) {
          stoppedWarnings[jid] = 'Stopped: collision detected';
        }
        return {
          runningJoints: { J1: false, J2: false, J3: false, J4: false },
          jointWarnings: stoppedWarnings,
          collisionReport: colCheck.report,
        };
      }

      return {
        joints: nextJoints,
        runningJoints: nextRunning,
        jointWarnings: nextWarnings,
        collisionReport: colCheck.report,
      };
    }),

  setMotionTab: (motionTab) => set({ motionTab }),

  initDefaultIkEndEffector: () => {
    const s = get();
    let ee = s.ikEndEffector;
    if (!ee || !s.components[ee.componentId]) {
      ee = getDefaultEndEffector(s.components, s.joints, s.transmissions);
    }
    if (!ee) {
      set({ ikEndEffector: null });
      return;
    }
    let nextTarget = s.ikTargetWorld;
    if (!nextTarget) {
      const fk = computeForwardKinematics(s.components, s.joints, s.transmissions);
      const pose = computeEndEffectorWorldPose(s.components, fk.effectiveLocalTransforms, ee);
      nextTarget = pose ? [...pose.position] : null;
    }
    set({ ikEndEffector: ee, ikTargetWorld: nextTarget });
  },

  setIkEnabled: (enabled) => {
    if (!enabled) {
      set({ ikEnabled: false });
      return;
    }
    const s = get();
    let ee = s.ikEndEffector;
    if (!ee || !s.components[ee.componentId]) {
      ee = getDefaultEndEffector(s.components, s.joints, s.transmissions);
    }
    let targetWorld: Vec3 | null = null;
    if (ee && s.components[ee.componentId]) {
      const fk = computeForwardKinematics(s.components, s.joints, s.transmissions);
      const pose = computeEndEffectorWorldPose(s.components, fk.effectiveLocalTransforms, ee);
      if (pose) targetWorld = [...pose.position];
    }
    set({
      ikEnabled: true,
      motionTab: 'ik',
      ikEndEffector: ee,
      ikTargetWorld: targetWorld,
      ikLastResult: null,
      runningJoints: { J1: false, J2: false, J3: false, J4: false },
    });
  },

  setIkLiveSolve: (ikLiveSolve) => set({ ikLiveSolve }),

  setIkSolverMode: (ikSolverMode) => set({ ikSolverMode, ikLastResult: null }),

  setIkBranchPreference: (ikBranchPreference) => {
    set({ ikBranchPreference });
    const s = get();
    if (s.ikTargetWorld && s.ikEndEffector) {
      get().solveIkToTarget(s.ikTargetWorld, { multiStart: false });
    }
  },

  setIkEndEffector: (config) => {
    const s = get();
    let targetWorld = s.ikTargetWorld;
    if (s.components[config.componentId]) {
      const fk = computeForwardKinematics(s.components, s.joints, s.transmissions);
      const pose = computeEndEffectorWorldPose(s.components, fk.effectiveLocalTransforms, config);
      if (pose) targetWorld = [...pose.position];
    }
    set({
      ikEndEffector: {
        componentId: config.componentId,
        localOffset: [...config.localOffset],
      },
      ikTargetWorld: targetWorld,
      ikLastResult: null,
    });
  },

  snapIkTargetToCurrentTcp: () => {
    const s = get();
    if (!s.ikEndEffector || !s.components[s.ikEndEffector.componentId]) return;
    const fk = computeForwardKinematics(s.components, s.joints, s.transmissions);
    const pose = computeEndEffectorWorldPose(
      s.components,
      fk.effectiveLocalTransforms,
      s.ikEndEffector,
    );
    if (!pose) return;
    set({ ikTargetWorld: [...pose.position], ikLastResult: null });
  },

  setIkTargetWorld: (pos, options) => {
    const safePos: Vec3 = [pos[0], pos[1], pos[2]];
    if (!safePos.every((v) => Number.isFinite(v))) return;
    set({ ikTargetWorld: safePos });
    const shouldSolve = options?.solve ?? get().ikLiveSolve;
    if (shouldSolve) {
      get().solveIkToTarget(safePos, { multiStart: options?.multiStart ?? false });
    }
  },

  solveIkToTarget: (targetOverride, options) => {
    const s = get();
    const target = targetOverride ?? s.ikTargetWorld;
    const ee =
      s.ikEndEffector && s.components[s.ikEndEffector.componentId]
        ? s.ikEndEffector
        : getDefaultEndEffector(s.components, s.joints, s.transmissions);
    if (!target || !ee) return null;

    const drivingIds = getDrivingJointIds(
      ee.componentId,
      s.components,
      s.joints,
      s.transmissions,
    );
    const useAnalytical2Dof =
      s.ikSolverMode === 'analytical_2dof' &&
      drivingIds.length === 2 &&
      drivingIds[0] === 'J1' &&
      drivingIds[1] === 'J2';

    const result = useAnalytical2Dof
      ? solveAnalytical2DofIk({
          placements: s.components,
          joints: s.joints,
          transmissions: s.transmissions,
          endEffector: ee,
          targetPositionWorld: target,
          options: { branchPreference: s.ikBranchPreference },
        })
      : solveInverseKinematics({
          placements: s.components,
          joints: s.joints,
          transmissions: s.transmissions,
          endEffector: ee,
          targetPositionWorld: target,
          options: { multiStart: options?.multiStart ?? false },
        });

    const nextJoints = { ...s.joints };
    const nextWarnings = { ...s.jointWarnings };
    for (const jid of result.activeJointIds) {
      const solvedMotor = result.solvedMotorAnglesRad[jid];
      if (solvedMotor !== undefined && Number.isFinite(solvedMotor)) {
        nextJoints[jid] = { ...nextJoints[jid], motorAngleRad: solvedMotor };
      }
      if (result.clampedJointIds.includes(jid)) {
        const outDeg = ((result.solvedOutputAnglesRad[jid] ?? 0) * 180) / Math.PI;
        nextWarnings[jid] = `IK clamped to limit (${outDeg.toFixed(1)}°)`;
      } else {
        nextWarnings[jid] = null;
      }
    }

    const colCheck = checkCandidateJoints(s, nextJoints, false);
    if (colCheck.blocked) {
      const top = colCheck.report.contacts[0];
      const msg = top
        ? `Blocked by collision: ${top.componentAName} ↔ ${top.componentBName} (${(top.penetrationM * 1000).toFixed(1)} mm).`
        : 'Blocked by collision.';
      const blockedResult: IkSolveResult = {
        ...result,
        reachable: false,
        message: msg,
      };
      set({
        ikEndEffector: ee,
        runningJoints: { J1: false, J2: false, J3: false, J4: false },
        collisionReport: colCheck.report,
        ikLastResult: blockedResult,
      });
      return blockedResult;
    }

    set({
      ikEndEffector: ee,
      joints: nextJoints,
      jointWarnings: nextWarnings,
      runningJoints: { J1: false, J2: false, J3: false, J4: false },
      collisionReport: colCheck.report,
      ikLastResult: result,
    });
    return result;
  },

  setCollisionEnabled: (collisionEnabled) => {
    set({ collisionEnabled });
    if (!collisionEnabled) {
      set({ collisionReport: EMPTY_COLLISION_REPORT });
    } else {
      get().evaluateCurrentCollisions();
    }
  },

  setCollisionBehavior: (collisionBehavior) => {
    set({ collisionBehavior });
    get().evaluateCurrentCollisions();
  },

  setCollisionCheckGround: (collisionCheckGround) => {
    set({ collisionCheckGround });
    get().evaluateCurrentCollisions();
  },

  recomputeCollisionBaseline: () => {
    const s = get();
    if (Object.keys(s.partLocalBounds).length === 0 || Object.keys(s.components).length === 0) {
      set({
        collisionAllowedPairs: [],
        collisionRestBelowGroundIds: [],
        collisionReport: EMPTY_COLLISION_REPORT,
      });
      return;
    }
    const baseline = buildCollisionBaseline(
      s.components,
      s.partLocalBounds,
      s.joints,
      s.transmissions,
    );
    set({
      collisionAllowedPairs: Array.from(baseline.allowedPairs),
      collisionRestBelowGroundIds: Array.from(baseline.restBelowGroundIds),
    });
    get().evaluateCurrentCollisions();
  },

  evaluateCurrentCollisions: () => {
    const s = get();
    if (!s.collisionEnabled || Object.keys(s.partLocalBounds).length === 0) {
      set({ collisionReport: EMPTY_COLLISION_REPORT });
      return EMPTY_COLLISION_REPORT;
    }
    const report = detectCollisions({
      placements: s.components,
      localBounds: s.partLocalBounds,
      joints: s.joints,
      transmissions: s.transmissions,
      allowedPairs: new Set(s.collisionAllowedPairs),
      restBelowGroundIds: new Set(s.collisionRestBelowGroundIds),
      checkGroundPlane: s.collisionCheckGround,
    });
    set({ collisionReport: report });
    return report;
  },

  setHardwarePanelOpen: (hardwarePanelOpen) => set({ hardwarePanelOpen }),
  setHardwareState: (hardwareState, error = null) =>
    set({ hardwareState, hardwareError: error ?? null }),
  setHardwareTransport: (hardwareTransport) => set({ hardwareTransport }),
  setHardwareHost: (hardwareHost) => set({ hardwareHost }),
  setHardwareTargetJoint: (hardwareTargetJoint) => set({ hardwareTargetJoint }),
  setHardwareEncoderSide: (hardwareEncoderSide) => set({ hardwareEncoderSide }),
  setHardwareMotorMode: (hardwareMotorMode) => set({ hardwareMotorMode }),
  setHardwareSoftZero: (angleDeg) => set({ hardwareSoftZeroDeg: angleDeg }),
  clearHardwareSoftZero: () => set({ hardwareSoftZeroDeg: null }),
  setHardwareHz: (hardwareHz) => set({ hardwareHz }),

  applyHardwareTelemetry: (packet) => {
    const s = get();
    const targetId = s.hardwareTargetJoint;
    const rawDeg =
      packet.cumulative ??
      (targetId === 'J1'
        ? packet.joint1
        : targetId === 'J2'
          ? packet.joint2
          : targetId === 'J3'
            ? packet.joint3
            : packet.joint4) ??
      packet.joint1;

    set({ hardwareTelemetry: packet });
    if (rawDeg === undefined || !Number.isFinite(rawDeg)) return;

    const effectiveDeg =
      s.hardwareSoftZeroDeg !== null ? rawDeg - s.hardwareSoftZeroDeg : rawDeg;
    const angleRad = (effectiveDeg * Math.PI) / 180;

    // Live hardware overrides offline motor simulation loop for the mapped joint
    if (s.runningJoints[targetId]) {
      set((curr) => ({
        runningJoints: { ...curr.runningJoints, [targetId]: false },
      }));
    }

    if (s.hardwareEncoderSide === 'motor') {
      get().setJointMotorAngleRad(targetId, angleRad, { allowCollision: true });
    } else {
      get().setJointOutputAngleRad(targetId, angleRad, { allowCollision: true });
    }
  },

  saveCurrentConfig: (name) => {
    const s = get();
    const config = createConfiguration({
      id: name && name !== s.activeConfigName ? undefined : (s.activeConfigId ?? undefined),
      name: name ?? s.activeConfigName,
      manifest: s.manifest,
      placements: s.components,
      relationships: s.relationships,
      joints: s.joints,
      transmissions: s.transmissions,
    });
    const savedConfigs = upsertSavedConfig(config);
    saveAutosave(config);
    set({
      activeConfigId: config.id,
      activeConfigName: config.name,
      savedConfigs,
      isDirty: false,
      statusMessage: `Saved configuration "${config.name}".`,
    });
    return config;
  },

  duplicateSavedConfig: (sourceId, newName) => {
    const s = get();
    const src = s.savedConfigs.find((c) => c.id === sourceId);
    if (!src) return;
    const copy: AppConfiguration = {
      ...JSON.parse(JSON.stringify(src)),
      id: `cfg_${Date.now().toString(36)}_${Math.random().toString(36).slice(2, 6)}`,
      name: newName.trim() || `${src.name} (Copy)`,
      updatedAt: new Date().toISOString(),
    };
    const savedConfigs = upsertSavedConfig(copy);
    set({ savedConfigs, statusMessage: `Duplicated configuration as "${copy.name}".` });
  },

  renameSavedConfig: (id, newName) => {
    const s = get();
    const trimmed = newName.trim();
    if (!trimmed) return;
    const target = s.savedConfigs.find((c) => c.id === id);
    if (!target) return;
    const updated: AppConfiguration = {
      ...target,
      name: trimmed,
      updatedAt: new Date().toISOString(),
    };
    const savedConfigs = upsertSavedConfig(updated);
    set({
      savedConfigs,
      activeConfigName: s.activeConfigId === id ? trimmed : s.activeConfigName,
    });
  },

  deleteSavedConfig: (id) => {
    const savedConfigs = deleteSavedConfigStorage(id);
    set((s) => ({
      savedConfigs,
      activeConfigId: s.activeConfigId === id ? null : s.activeConfigId,
    }));
  },

  requestApplyConfig: (config) => {
    const s = get();
    if (!s.manifest) {
      return { applied: false };
    }
    const report = checkConfigCompatibility(config, s.manifest);
    if (!report.compatible) {
      set({ pendingConfigApply: { config, report } });
      return { applied: false };
    }
    const applied = applyConfigurationToManifest(
      config,
      s.manifest,
      s.joints,
      s.transmissions,
    );
    set({
      components: applied.placements,
      rootComponentIds: applied.rootIds,
      childrenByParent: applied.childrenByParent,
      relationships: applied.relationships,
      joints: applied.joints,
      transmissions: applied.transmissions,
      activeConfigId: config.id,
      activeConfigName: config.name,
      isDirty: false,
      pendingConfigApply: null,
      selectedComponentId:
        s.selectedComponentId && applied.placements[s.selectedComponentId]
          ? s.selectedComponentId
          : null,
      statusMessage:
        applied.skippedIds.length > 0
          ? `Loaded "${config.name}" (${applied.skippedIds.length} external item(s) skipped).`
          : `Loaded configuration "${config.name}".`,
    });
    get().recomputeCollisionBaseline();
    return { applied: true, duplicatesToMount: applied.duplicatesToMount };
  },

  confirmApplyPendingConfig: () => {
    const s = get();
    if (!s.pendingConfigApply || !s.manifest) return [];
    const { config } = s.pendingConfigApply;
    const applied = applyConfigurationToManifest(
      config,
      s.manifest,
      s.joints,
      s.transmissions,
    );
    set({
      components: applied.placements,
      rootComponentIds: applied.rootIds,
      childrenByParent: applied.childrenByParent,
      relationships: applied.relationships,
      joints: applied.joints,
      transmissions: applied.transmissions,
      activeConfigId: config.id,
      activeConfigName: config.name,
      isDirty: false,
      pendingConfigApply: null,
      selectedComponentId:
        s.selectedComponentId && applied.placements[s.selectedComponentId]
          ? s.selectedComponentId
          : null,
      statusMessage: `Applied "${config.name}" partially (${applied.skippedIds.length} skipped).`,
    });
    get().recomputeCollisionBaseline();
    return applied.duplicatesToMount;
  },

  cancelPendingConfig: () => set({ pendingConfigApply: null }),
}));
