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
  computeJ4GroundPitchRad,
  solveJ4ForGroundPitch,
} from '../core/kinematics/J4OrientationLock';
import {
  getDefaultEndEffector,
} from '../core/kinematics/InverseKinematicsSolver';
import { planSmoothIkMotion } from '../core/kinematics/SingularityGuard';
import {
  computeEndEffectorWorldPose,
  computeForwardKinematics,
  computeJointOutput,
  createCadDefaultTransmissions,
  createDefaultJointsForAssembly,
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
  ComponentPlacement,
  ConfigCompatibilityReport,
  EndEffectorConfig,
  IkBranchPreference,
  IkPitchMode,
  IkSolveResult,
  IkSolverMode,
  JointDef,
  JointId,
  LocalTransform,
  MotionPanelTab,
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

export interface IkTrajectoryState {
  activeJointIds: JointId[];
  waypoints: Array<Partial<Record<JointId, number>>>; // motor angles (rad), index 0 = start
  segmentIndex: number;
  segmentProgress: number;
  maxOutputSpeedRadPerSec: number;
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
  ikPitchMode: IkPitchMode;
  ikTargetPitchDeg: number;
  j4OrientationLockEnabled: boolean;
  j4LockedAngleDeg: number;
  ikBranchPreference: IkBranchPreference;
  ikLastBranchKey: string | null;
  ikEndEffector: EndEffectorConfig | null;
  ikTargetWorld: Vec3 | null;
  ikLastResult: IkSolveResult | null;
  ikWarning: string | null;
  ikTrajectory: IkTrajectoryState | null;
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
  setJointMotorAngleRad: (id: JointId, angleRad: number) => void;
  setJointOutputAngleRad: (id: JointId, outputAngleRad: number) => void;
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
  setIkPitchMode: (mode: IkPitchMode) => void;
  setIkTargetPitchDeg: (deg: number, options?: { animate?: boolean }) => void;
  setJ4OrientationLock: (
    enabled: boolean,
    angleDeg?: number,
    options?: { animate?: boolean },
  ) => void;
  lockJ4ToCurrentAngle: () => void;
  setIkBranchPreference: (pref: IkBranchPreference) => void;
  setIkEndEffector: (config: EndEffectorConfig) => void;
  snapIkTargetToCurrentTcp: () => void;
  setIkTargetWorld: (
    pos: Vec3,
    options?: {
      solve?: boolean;
      multiStart?: boolean;
      snapToAchieved?: boolean;
      isLiveDrag?: boolean;
      animate?: boolean;
    },
  ) => void;
  solveIkToTarget: (
    targetOverride?: Vec3,
    options?: {
      multiStart?: boolean;
      snapToAchieved?: boolean;
      isLiveDrag?: boolean;
      animate?: boolean;
    },
  ) => IkSolveResult | null;
  stepIkTrajectory: (dtSec: number) => void;
  cancelIkTrajectory: () => void;
  clearIkWarning: () => void;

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
    activeAssetUrl: '/models/current_assembly/rev_C',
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
    ikSolverMode: 'analytical',
    ikPitchMode: 'auto',
    ikTargetPitchDeg: 0,
    j4OrientationLockEnabled: false,
    j4LockedAngleDeg: 0,
    ikBranchPreference: 'auto',
    ikLastBranchKey: null,
    ikEndEffector: null,
    ikTargetWorld: null,
    ikLastResult: null,
    ikWarning: null,
    ikTrajectory: null,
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

function computeTcpWorld(
  components: Record<string, ComponentPlacement>,
  joints: Record<JointId, JointDef>,
  transmissions: Record<string, TransmissionDef>,
  endEffector: EndEffectorConfig | null,
): Vec3 | null {
  if (!endEffector || !components[endEffector.componentId]) return null;
  const fk = computeForwardKinematics(components, joints, transmissions);
  const pose = computeEndEffectorWorldPose(components, fk.effectiveLocalTransforms, endEffector);
  return pose ? [...pose.position] : null;
}

function syncIkTargetToTcp(
  s: Pick<AppDataState, 'ikEndEffector' | 'ikTargetWorld'>,
  components: Record<string, ComponentPlacement>,
  joints: Record<JointId, JointDef>,
  transmissions: Record<string, TransmissionDef>,
): Vec3 | null {
  return computeTcpWorld(components, joints, transmissions, s.ikEndEffector) ?? s.ikTargetWorld;
}

function applyJ4LockIfEnabled(
  components: Record<string, ComponentPlacement>,
  joints: Record<JointId, JointDef>,
  transmissions: Record<string, TransmissionDef>,
  warnings: Record<JointId, string | null>,
  enabled: boolean,
  lockedAngleDeg: number,
): { joints: Record<JointId, JointDef>; warnings: Record<JointId, string | null> } {
  if (!enabled) return { joints, warnings };
  const sol = solveJ4ForGroundPitch(
    components,
    joints,
    transmissions,
    (lockedAngleDeg * Math.PI) / 180,
  );
  if (!sol) return { joints, warnings };
  const nextJoints = {
    ...joints,
    J4: { ...joints.J4, motorAngleRad: sol.motorAngleRad },
  };
  const nextWarnings = {
    ...warnings,
    J4:
      sol.clampedToLimit !== null
        ? `J4 lock clamped to ${sol.clampedToLimit} limit (${((sol.outputAngleRad * 180) / Math.PI).toFixed(1)}°)`
        : null,
  };
  return { joints: nextJoints, warnings: nextWarnings };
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
  setCadLoaded: (manifest, components, rootComponentIds, childrenByParent) =>
    set({
      cadStatus: 'loaded',
      cadError: null,
      manifest,
      components,
      rootComponentIds,
      childrenByParent,
      ikEndEffector: null,
      ikTargetWorld: null,
      ikLastResult: null,
      ikWarning: null,
      ikTrajectory: null,
      ikLastBranchKey: null,
      j4OrientationLockEnabled: false,
      ikPitchMode: 'auto',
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
      const nextComponents = {
        ...s.components,
        [id]: { ...comp, localTransform: cloneTransform(transform) },
      };
      return {
        components: nextComponents,
        ikTargetWorld: syncIkTargetToTcp(s, nextComponents, s.joints, s.transmissions),
        ikLastResult: null,
        isDirty: markDirty ? true : s.isDirty,
      };
    }),

  setComponentWorldTransform: (id, worldTransform) =>
    set((s) => {
      const comp = s.components[id];
      if (!comp || comp.locked) return s;
      const localTransform = worldToLocalTransform(comp.parentId, worldTransform, s.components);
      const nextComponents = {
        ...s.components,
        [id]: { ...comp, localTransform },
      };
      return {
        components: nextComponents,
        ikTargetWorld: syncIkTargetToTcp(s, nextComponents, s.joints, s.transmissions),
        ikLastResult: null,
        isDirty: true,
      };
    }),

  resetComponentTransform: (id) =>
    set((s) => {
      const comp = s.components[id];
      if (!comp || comp.locked) return s;
      const nextComponents = {
        ...s.components,
        [id]: { ...comp, localTransform: cloneTransform(comp.importedTransform) },
      };
      return {
        components: nextComponents,
        ikTargetWorld: syncIkTargetToTcp(s, nextComponents, s.joints, s.transmissions),
        ikLastResult: null,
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
      return {
        components: next,
        ikTargetWorld: syncIkTargetToTcp(s, next, s.joints, s.transmissions),
        ikLastResult: null,
        isDirty: true,
        statusMessage: 'Restored unlocked transforms to imported CAD positions.',
      };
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
      ikTargetWorld: syncIkTargetToTcp(s, nextComponents, s.joints, s.transmissions),
      ikLastResult: null,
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
    for (const origId of subtreeIds) {
      const orig = s.components[origId];
      const newId = idMap[origId];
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
      rootComponentIds: rootIds,
      childrenByParent,
      selectedComponentId: idMap[sourceId],
      isDirty: true,
      statusMessage: `Duplicated "${sourceComp.name}".`,
    });
    return idMap;
  },

  addExtraComponent: (nodeId, name, parentId, sourceFileName) =>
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
      const { rootIds, childrenByParent } = rebuildChildrenMap(nextComponents);
      return {
        components: nextComponents,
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
    const eeDeleted = Boolean(s.ikEndEffector && deleteSet.has(s.ikEndEffector.componentId));
    const nextEe = eeDeleted
      ? getDefaultEndEffector(nextComponents, s.joints, s.transmissions)
      : s.ikEndEffector;
    const nextTarget = eeDeleted
      ? computeTcpWorld(nextComponents, s.joints, s.transmissions, nextEe)
      : syncIkTargetToTcp(s, nextComponents, s.joints, s.transmissions);

    set({
      components: nextComponents,
      relationships: nextRelationships,
      rootComponentIds: rootIds,
      childrenByParent,
      selectedComponentId: nextSelected,
      ikEndEffector: nextEe,
      ikTargetWorld: nextTarget,
      ikLastResult: null,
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
      const defaultTx = createCadDefaultTransmissions(s.components);
      const defaults = createDefaultJointsForAssembly(s.components);
      if (Object.keys(defaults).length === 0) return s;
      let changed = false;
      const nextTransmissions = { ...s.transmissions };
      for (const [txId, txDef] of Object.entries(defaultTx)) {
        if (!nextTransmissions[txId]) {
          nextTransmissions[txId] = txDef;
          changed = true;
        }
      }
      const nextJoints = { ...s.joints };
      for (const jid of JOINT_ORDER) {
        if (s.joints[jid].status === 'unconfigured' && defaults[jid]) {
          nextJoints[jid] = defaults[jid]!;
          changed = true;
        }
      }
      if (!changed) return s;
      return {
        joints: nextJoints,
        transmissions: nextTransmissions,
        ikTargetWorld: syncIkTargetToTcp(s, s.components, nextJoints, nextTransmissions),
      };
    }),

  resetRevADefaultJoints: (targetId) => {
    set((s) => {
      const defaultTx = createCadDefaultTransmissions(s.components);
      const defaults = createDefaultJointsForAssembly(s.components);
      const targets = targetId ? [targetId] : JOINT_ORDER;
      let changed = false;
      const nextTransmissions = { ...s.transmissions };
      for (const [txId, txDef] of Object.entries(defaultTx)) {
        if (!nextTransmissions[txId]) {
          nextTransmissions[txId] = txDef;
          changed = true;
        }
      }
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
        transmissions: nextTransmissions,
        runningJoints: nextRunning,
        jointWarnings: nextWarnings,
        ikTargetWorld: syncIkTargetToTcp(s, s.components, nextJoints, nextTransmissions),
        ikLastResult: null,
        ikWarning: null,
        ikTrajectory: null,
        ikLastBranchKey: null,
        isDirty: true,
        statusMessage: targetId
          ? `Reset ${targetId} to CAD centreline.`
          : 'Reset configured joints to CAD centrelines.',
      };
    });
  },

  updateJointConfig: (id, patch) => {
    set((s) => {
      const nextJoint: JointDef = { ...s.joints[id], ...patch, id };
      const nextJoints = { ...s.joints, [id]: nextJoint };
      const stillConfigured = isJointConfigured(nextJoint, s.transmissions);
      return {
        joints: nextJoints,
        runningJoints: stillConfigured
          ? s.runningJoints
          : { ...s.runningJoints, [id]: false },
        jointWarnings: { ...s.jointWarnings, [id]: null },
        ikTargetWorld: syncIkTargetToTcp(s, s.components, nextJoints, s.transmissions),
        ikLastResult: null,
        isDirty: true,
      };
    });
  },

  upsertTransmission: (tx) =>
    set((s) => {
      const nextTransmissions = { ...s.transmissions, [tx.id]: tx };
      return {
        transmissions: nextTransmissions,
        ikTargetWorld: syncIkTargetToTcp(s, s.components, s.joints, nextTransmissions),
        ikLastResult: null,
        isDirty: true,
      };
    }),

  setJointMotorAngleRad: (id, angleRad) =>
    set((s) => {
      if (!Number.isFinite(angleRad)) return s;
      if (s.j4OrientationLockEnabled && id === 'J4') return s;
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
      const baseJoints = { ...s.joints, [id]: { ...joint, motorAngleRad: finalMotorAngle } };
      const baseWarnings = { ...s.jointWarnings, [id]: warning };
      const locked = applyJ4LockIfEnabled(
        s.components,
        baseJoints,
        s.transmissions,
        baseWarnings,
        s.j4OrientationLockEnabled,
        s.j4LockedAngleDeg,
      );
      return {
        joints: locked.joints,
        jointWarnings: locked.warnings,
        ikTargetWorld: syncIkTargetToTcp(s, s.components, locked.joints, s.transmissions),
        ikLastResult: null,
        ikTrajectory: null,
      };
    }),

  setJointOutputAngleRad: (id, outputAngleRad) =>
    set((s) => {
      if (!Number.isFinite(outputAngleRad)) return s;
      if (s.j4OrientationLockEnabled && id === 'J4') return s;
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

      const baseJoints = { ...s.joints, [id]: { ...joint, motorAngleRad } };
      const baseWarnings = { ...s.jointWarnings, [id]: warning };
      const locked = applyJ4LockIfEnabled(
        s.components,
        baseJoints,
        s.transmissions,
        baseWarnings,
        s.j4OrientationLockEnabled,
        s.j4LockedAngleDeg,
      );
      return {
        joints: locked.joints,
        jointWarnings: locked.warnings,
        ikTargetWorld: syncIkTargetToTcp(s, s.components, locked.joints, s.transmissions),
        ikLastResult: null,
        ikTrajectory: null,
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
      if (running && s.j4OrientationLockEnabled && id === 'J4') return s;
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
        ikTrajectory: running ? null : s.ikTrajectory,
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
    set({
      runningJoints: { J1: false, J2: false, J3: false, J4: false },
      ikTrajectory: null,
    }),

  homeAllJoints: () =>
    set((s) => {
      const baseJoints = { ...s.joints };
      for (const jid of JOINT_ORDER) {
        baseJoints[jid] = { ...baseJoints[jid], motorAngleRad: 0 };
      }
      const baseWarnings: Record<JointId, string | null> = {
        J1: null,
        J2: null,
        J3: null,
        J4: null,
      };
      const locked = applyJ4LockIfEnabled(
        s.components,
        baseJoints,
        s.transmissions,
        baseWarnings,
        s.j4OrientationLockEnabled,
        s.j4LockedAngleDeg,
      );
      return {
        joints: locked.joints,
        runningJoints: { J1: false, J2: false, J3: false, J4: false },
        jointWarnings: locked.warnings,
        ikTargetWorld: syncIkTargetToTcp(s, s.components, locked.joints, s.transmissions),
        ikLastResult: null,
        ikWarning: null,
        ikTrajectory: null,
        ikLastBranchKey: null,
      };
    }),

  stepSimulation: (dtSec) =>
    set((s) => {
      let changed = false;
      const baseJoints = { ...s.joints };
      const nextRunning = { ...s.runningJoints };
      const baseWarnings = { ...s.jointWarnings };

      for (const jid of JOINT_ORDER) {
        if (!s.runningJoints[jid]) continue;
        if (s.j4OrientationLockEnabled && jid === 'J4') {
          nextRunning.J4 = false;
          continue;
        }
        const step = stepJointMotor(s.joints[jid], s.transmissions, true, dtSec);
        changed = true;
        baseJoints[jid] = { ...s.joints[jid], motorAngleRad: step.motorAngleRad };
        nextRunning[jid] = step.isRunning;
        if (step.limitWarning) baseWarnings[jid] = step.limitWarning;
      }

      if (!changed) return s;

      const locked = applyJ4LockIfEnabled(
        s.components,
        baseJoints,
        s.transmissions,
        baseWarnings,
        s.j4OrientationLockEnabled,
        s.j4LockedAngleDeg,
      );
      return {
        joints: locked.joints,
        runningJoints: nextRunning,
        jointWarnings: locked.warnings,
        ikTargetWorld: syncIkTargetToTcp(s, s.components, locked.joints, s.transmissions),
        ikLastResult: null,
      };
    }),

  setMotionTab: (motionTab) =>
    set((s) => {
      if (motionTab !== 'ik') return { motionTab };
      let ee = s.ikEndEffector;
      if (!ee || !s.components[ee.componentId]) {
        ee = getDefaultEndEffector(s.components, s.joints, s.transmissions);
      }
      const targetWorld = computeTcpWorld(s.components, s.joints, s.transmissions, ee);
      return {
        motionTab,
        ikEndEffector: ee,
        ikTargetWorld: targetWorld ?? s.ikTargetWorld,
      };
    }),

  initDefaultIkEndEffector: () => {
    const s = get();
    let ee = s.ikEndEffector;
    if (!ee || !s.components[ee.componentId]) {
      ee = getDefaultEndEffector(s.components, s.joints, s.transmissions);
    }
    if (!ee) {
      set({ ikEndEffector: null, ikTargetWorld: null });
      return;
    }
    const nextTarget = computeTcpWorld(s.components, s.joints, s.transmissions, ee);
    set({ ikEndEffector: ee, ikTargetWorld: nextTarget });
  },

  setIkEnabled: (enabled) => {
    if (!enabled) {
      set({ ikEnabled: false, ikTrajectory: null });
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
      ikWarning: null,
      ikTrajectory: null,
      runningJoints: { J1: false, J2: false, J3: false, J4: false },
    });
  },

  setIkLiveSolve: (ikLiveSolve) =>
    set((s) => ({
      ikLiveSolve,
      ikTargetWorld: ikLiveSolve
        ? syncIkTargetToTcp(s, s.components, s.joints, s.transmissions)
        : s.ikTargetWorld,
    })),

  setIkSolverMode: (ikSolverMode) =>
    set({ ikSolverMode, ikLastResult: null, ikWarning: null, ikTrajectory: null }),

  setJ4OrientationLock: (enabled, angleDeg, options) => {
    const s = get();
    const nextAngleDeg =
      angleDeg !== undefined && Number.isFinite(angleDeg)
        ? Math.max(-180, Math.min(180, angleDeg))
        : s.j4LockedAngleDeg;

    if (!enabled) {
      set({
        j4OrientationLockEnabled: false,
        j4LockedAngleDeg: nextAngleDeg,
        ikPitchMode: 'auto',
        ikTargetPitchDeg: nextAngleDeg,
      });
      return;
    }

    set({
      j4OrientationLockEnabled: true,
      j4LockedAngleDeg: nextAngleDeg,
      ikPitchMode: 'fixed',
      ikTargetPitchDeg: nextAngleDeg,
      runningJoints: { ...s.runningJoints, J4: false },
    });

    const cur = get();
    if (cur.motionTab === 'ik' && cur.ikTargetWorld && cur.ikEndEffector) {
      cur.solveIkToTarget(cur.ikTargetWorld, {
        multiStart: false,
        animate: options?.animate ?? false,
      });
      return;
    }

    const locked = applyJ4LockIfEnabled(
      cur.components,
      cur.joints,
      cur.transmissions,
      cur.jointWarnings,
      true,
      nextAngleDeg,
    );
    set({
      joints: locked.joints,
      jointWarnings: locked.warnings,
      ikTargetWorld: syncIkTargetToTcp(cur, cur.components, locked.joints, cur.transmissions),
      ikLastResult: null,
      ikTrajectory: null,
    });
  },

  lockJ4ToCurrentAngle: () => {
    const s = get();
    const rad = computeJ4GroundPitchRad(s.components, s.joints, s.transmissions);
    if (rad === null) return;
    const deg = Math.round(((rad * 180) / Math.PI) * 10) / 10;
    get().setJ4OrientationLock(true, deg);
  },

  setIkPitchMode: (ikPitchMode) => {
    get().setJ4OrientationLock(ikPitchMode === 'fixed');
  },

  setIkTargetPitchDeg: (deg, options) => {
    if (!Number.isFinite(deg)) return;
    get().setJ4OrientationLock(true, deg, { animate: options?.animate ?? false });
  },

  setIkBranchPreference: (ikBranchPreference) => {
    set((s) => ({
      ikBranchPreference,
      ikLastBranchKey: ikBranchPreference === 'auto' ? null : s.ikLastBranchKey,
    }));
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
      ikWarning: null,
      ikTrajectory: null,
      ikLastBranchKey: null,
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
    set({
      ikTargetWorld: [...pose.position],
      ikLastResult: null,
      ikWarning: null,
      ikTrajectory: null,
    });
  },

  setIkTargetWorld: (pos, options) => {
    const safePos: Vec3 = [pos[0], pos[1], pos[2]];
    if (!safePos.every((v) => Number.isFinite(v))) return;
    set({ ikTargetWorld: safePos });
    const shouldSolve = options?.solve ?? get().ikLiveSolve;
    if (shouldSolve) {
      get().solveIkToTarget(safePos, {
        multiStart: options?.multiStart ?? false,
        snapToAchieved: options?.snapToAchieved ?? true,
        isLiveDrag: options?.isLiveDrag ?? false,
        animate: options?.animate ?? false,
      });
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

    const snapToAchieved = options?.snapToAchieved ?? true;
    const isLiveDrag = options?.isLiveDrag ?? false;
    const animate = options?.animate ?? false;

    const plan = planSmoothIkMotion({
      placements: s.components,
      joints: s.joints,
      transmissions: s.transmissions,
      endEffector: ee,
      targetPositionWorld: target,
      solverMode: s.ikSolverMode,
      pitchMode: s.ikPitchMode,
      targetPitchRad: (s.ikTargetPitchDeg * Math.PI) / 180,
      branchPreference: s.ikBranchPreference,
      preferredBranchKey: s.ikLastBranchKey,
      isLiveDrag,
      j4LockEnabled: s.j4OrientationLockEnabled,
      j4LockedAngleDeg: s.j4LockedAngleDeg,
    });

    if (plan.blocked) {
      const nextTargetWorld: Vec3 | null =
        snapToAchieved && plan.result.status !== 'invalid_end_effector'
          ? [...plan.result.achievedPositionWorld]
          : s.ikTargetWorld;
      set({
        ikEndEffector: ee,
        ikTargetWorld: nextTargetWorld,
        ikLastResult: plan.result,
        ikWarning: plan.warning,
        ikTrajectory: null,
        ikLastBranchKey: s.ikLastBranchKey,
        runningJoints: { J1: false, J2: false, J3: false, J4: false },
      });
      return plan.result;
    }

    const startMotors: Partial<Record<JointId, number>> = {};
    let maxOutDelta = 0;
    for (const jid of plan.result.activeJointIds) {
      const j = s.joints[jid];
      startMotors[jid] = j.motorAngleRad;
      const finalM = plan.finalMotorAnglesRad?.[jid];
      const tx = j.transmissionId ? s.transmissions[j.transmissionId] : undefined;
      if (finalM !== undefined && tx) {
        const dOut = Math.abs(finalM - j.motorAngleRad) / tx.ratio;
        if (dOut > maxOutDelta) maxOutDelta = dOut;
      }
    }

    const nextTargetWorld: Vec3 | null = snapToAchieved
      ? [...plan.result.achievedPositionWorld]
      : s.ikTargetWorld;

    const shouldAnimate =
      animate &&
      plan.motorWaypoints.length > 1 &&
      maxOutDelta > (3 * Math.PI) / 180;

    if (shouldAnimate) {
      set({
        ikEndEffector: ee,
        ikTargetWorld: nextTargetWorld,
        ikLastResult: plan.result,
        ikWarning: null,
        ikTrajectory: {
          activeJointIds: [...plan.result.activeJointIds],
          waypoints: [startMotors, ...plan.motorWaypoints],
          segmentIndex: 0,
          segmentProgress: 0,
          maxOutputSpeedRadPerSec: Math.PI / 2,
        },
        ikLastBranchKey: plan.chosenBranchKey ?? s.ikLastBranchKey,
        runningJoints: { J1: false, J2: false, J3: false, J4: false },
      });
      return plan.result;
    }

    const nextJoints = { ...s.joints };
    const nextWarnings = { ...s.jointWarnings };
    for (const jid of plan.result.activeJointIds) {
      const solvedMotor = plan.finalMotorAnglesRad?.[jid];
      if (solvedMotor !== undefined && Number.isFinite(solvedMotor)) {
        nextJoints[jid] = { ...nextJoints[jid], motorAngleRad: solvedMotor };
      }
      nextWarnings[jid] = null;
    }

    set({
      ikEndEffector: ee,
      ikTargetWorld: nextTargetWorld,
      joints: nextJoints,
      jointWarnings: nextWarnings,
      runningJoints: { J1: false, J2: false, J3: false, J4: false },
      ikLastResult: plan.result,
      ikWarning: null,
      ikTrajectory: null,
      ikLastBranchKey: plan.chosenBranchKey ?? s.ikLastBranchKey,
    });
    return plan.result;
  },

  stepIkTrajectory: (dtSec) =>
    set((s) => {
      const traj = s.ikTrajectory;
      if (!traj || traj.waypoints.length < 2) {
        return traj ? { ikTrajectory: null } : s;
      }

      let rem = Math.min(Math.max(dtSec, 0), 0.05);
      let segIdx = traj.segmentIndex;
      let segProg = traj.segmentProgress;
      const lastSeg = traj.waypoints.length - 2;

      while (rem > 0 && segIdx <= lastSeg) {
        const wA = traj.waypoints[segIdx];
        const wB = traj.waypoints[segIdx + 1];
        let maxOutDiff = 0;
        for (const jid of traj.activeJointIds) {
          const j = s.joints[jid];
          const tx = j.transmissionId ? s.transmissions[j.transmissionId] : undefined;
          const ratio = tx ? tx.ratio : 1;
          const d = Math.abs((wB[jid] ?? 0) - (wA[jid] ?? 0)) / ratio;
          if (d > maxOutDiff) maxOutDiff = d;
        }
        const segDur = Math.max(maxOutDiff / traj.maxOutputSpeedRadPerSec, 0.001);
        const segRemTime = (1 - segProg) * segDur;
        if (rem >= segRemTime) {
          rem -= segRemTime;
          segIdx++;
          segProg = 0;
        } else {
          segProg += rem / segDur;
          rem = 0;
        }
      }

      const nextJoints = { ...s.joints };
      if (segIdx > lastSeg) {
        const finalWp = traj.waypoints[traj.waypoints.length - 1];
        for (const jid of traj.activeJointIds) {
          const m = finalWp[jid];
          if (m !== undefined && Number.isFinite(m)) {
            nextJoints[jid] = { ...nextJoints[jid], motorAngleRad: m };
          }
        }
        return {
          joints: nextJoints,
          ikTrajectory: null,
        };
      }

      const wA = traj.waypoints[segIdx];
      const wB = traj.waypoints[segIdx + 1];
      for (const jid of traj.activeJointIds) {
        const mA = wA[jid] ?? nextJoints[jid].motorAngleRad;
        const mB = wB[jid] ?? mA;
        nextJoints[jid] = {
          ...nextJoints[jid],
          motorAngleRad: mA + (mB - mA) * segProg,
        };
      }

      return {
        joints: nextJoints,
        ikTrajectory: {
          ...traj,
          segmentIndex: segIdx,
          segmentProgress: segProg,
        },
      };
    }),

  cancelIkTrajectory: () => set({ ikTrajectory: null }),
  clearIkWarning: () => set({ ikWarning: null }),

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
      get().setJointMotorAngleRad(targetId, angleRad);
    } else {
      get().setJointOutputAngleRad(targetId, angleRad);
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
    const nextEe =
      s.ikEndEffector && applied.placements[s.ikEndEffector.componentId]
        ? s.ikEndEffector
        : getDefaultEndEffector(applied.placements, applied.joints, applied.transmissions);
    set({
      components: applied.placements,
      rootComponentIds: applied.rootIds,
      childrenByParent: applied.childrenByParent,
      relationships: applied.relationships,
      joints: applied.joints,
      transmissions: applied.transmissions,
      ikEndEffector: nextEe,
      ikTargetWorld: computeTcpWorld(
        applied.placements,
        applied.joints,
        applied.transmissions,
        nextEe,
      ),
      ikLastResult: null,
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
    return { applied: true, duplicatesToMount: applied.duplicatesToMount };
  },

  confirmApplyPendingConfig: () => {
    const s = get();
    if (!s.pendingConfigApply || !s.manifest) return [];
    const { config, report } = s.pendingConfigApply;
    const hadRevMismatch = report.revisionMismatches.length > 0;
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
      ikLastResult: null,
      activeConfigId: config.id,
      activeConfigName: config.name,
      isDirty: false,
      pendingConfigApply: null,
      selectedComponentId:
        s.selectedComponentId && applied.placements[s.selectedComponentId]
          ? s.selectedComponentId
          : null,
      statusMessage:
        `Applied "${config.name}" partially (${applied.skippedIds.length} skipped).` +
        (hadRevMismatch ? ' Click "Reset CAD Axes" if joint pivots shifted across revisions.' : ''),
    });
    get().applyDefaultRevAJointsIfUnconfigured();
    get().initDefaultIkEndEffector();
    return applied.duplicatesToMount;
  },

  cancelPendingConfig: () => set({ pendingConfigApply: null }),
}));
