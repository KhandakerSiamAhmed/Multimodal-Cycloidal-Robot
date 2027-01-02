import { create } from 'zustand';
import {
  collectSubtreeIds,
  computeReparentLocalTransform,
  rebuildChildrenMap,
  worldToLocalTransform,
  wouldCreateCycle,
} from '../core/assembly/transforms';
import {
  ANGLE_LIMIT_SLOTS_REL_PATH,
  createAngleLimitSlot,
  listAngleLimitSlotsLocal,
  loadAngleLimitSlotsFromDisk,
  sanitizeLimitsRecord,
  saveAngleLimitSlotsLocal,
  syncAngleLimitSlotsToDisk,
} from '../core/config/AngleLimitSlotsManager';
import {
  applyConfigurationToManifest,
  checkConfigCompatibility,
  createConfiguration,
  deleteSavedConfig as deleteSavedConfigStorage,
  listSavedConfigs,
  loadPickPlaceSession,
  saveAutosave,
  upsertSavedConfig,
} from '../core/config/ConfigurationManager';
import {
  computeJ4GroundPitchRad,
  detectJ4AzimuthSide,
  solveJ4ForGroundPitch,
} from '../core/kinematics/J4OrientationLock';
import {
  getDefaultEndEffector,
} from '../core/kinematics/InverseKinematicsSolver';
import { planSmoothIkMotion } from '../core/kinematics/SingularityGuard';
import {
  clampJointMoveAboveFloor,
  computeSafeWorkspaceSphere,
  DEFAULT_FLOOR_SURFACE_Z_M,
  evaluatePointInSafeWorkspace,
  getFloorSurfaceZM,
} from '../core/kinematics/SafeWorkspace';
import {
  areMotorWaypointsClearOfObstacle,
  createDefaultPathJointAngleLimits,
  createEmptyMotorRpm,
  createEmptyMotorRpmStats,
  DEFAULT_DWELL_SEC,
  DEFAULT_LIFT_HEIGHT_M,
  DEFAULT_MOTION_LIMITS,
  DEFAULT_MOTOR_MAX_RPM_LIMITS,
  DEFAULT_PICK_WORLD_M,
  DEFAULT_PLACE_WORLD_M,
  doMotorAnglesMatch,
  evaluatePickPlacePlan,
  isRemainingPlanClearOfObstacle,
  PATH_JOINT_ANGLE_SLIDER_MAX_DEG,
  PATH_JOINT_ANGLE_SLIDER_MIN_DEG,
  planPickAndPlace,
  planSingleObstacleAwareMove,
} from '../core/trajectory/PickPlacePlanner';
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
import {
  defaultTransmissionModel,
  radPerSecToRpm,
  rpmToRadPerSec,
} from '../core/transmission/TransmissionModel';
import type {
  Esp32TelemetryPacket,
  HardwareConnectionState,
  HardwareEncoderSide,
  HardwareMotorMode,
  HardwareTransport,
} from '../hardware/HardwareInterface';
import {
  createDefaultObstacleItem,
  createSmartObstacleCube,
  DEFAULT_LINK_CYLINDER_RADIUS_M,
  DEFAULT_OBSTACLE_CUBE,
  extractArmCylinders,
  generateObstaclePresetCubes,
  MAX_LINK_CYLINDER_RADIUS_M,
  MIN_LINK_CYLINDER_RADIUS_M,
  sanitizeObstacleCube,
} from '../core/trajectory/ObstacleAvoidance';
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
  JointAngleLimitPreview,
  JointAngleLimitSlot,
  JointDef,
  JointId,
  JointLimits,
  LocalTransform,
  MotionPanelTab,
  MotionProfileType,
  MotorRpmStats,
  ObstacleCubeConfig,
  ObstacleCubeItem,
  ObstacleGeneratorPreset,
  PathJointAngleLimit,
  PickPlaceGizmoTarget,
  PickPlacePlan,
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
  safePostureEnabled: boolean;
  ikBranchPreference: IkBranchPreference;
  ikLastBranchKey: string | null;
  ikEndEffector: EndEffectorConfig | null;
  ikTargetWorld: Vec3 | null;
  ikLastResult: IkSolveResult | null;
  ikWarning: string | null;
  ikTrajectory: IkTrajectoryState | null;
  pickPointWorld: Vec3;
  placePointWorld: Vec3;
  pickPlaceLiftHeightM: number;
  pickPlaceDwellSec: number;
  pickPlaceSpeedScale: number;
  pickPlaceReturnToApproach: boolean;
  pickPlaceLoop: boolean;
  pickPlaceGizmoTarget: PickPlaceGizmoTarget;
  pickPlacePlan: PickPlacePlan | null;
  pickPlaceDirty: boolean;
  pickPlacePlaying: boolean;
  pickPlaceTimeSec: number;
  pickPlaceProfileType: MotionProfileType;
  liveMotorRpm: Record<JointId, number>;
  motorRpmStats: Record<JointId, MotorRpmStats>;
  motorMaxRpmLimits: Record<JointId, number>;
  pickPlaceJointAngleLimits: Record<JointId, PathJointAngleLimit>;
  pickPlaceLimitPreview: JointAngleLimitPreview | null;
  pickPlaceAngleLimitSlots: JointAngleLimitSlot[];
  activeAngleLimitSlotId: string | null;
  pickPlaceObstacle: ObstacleCubeConfig;
  pickPlaceObstacles: ObstacleCubeItem[];
  selectedObstacleId: string | null;
  linkCylinderRadiusM: number;
  showLinkCylinders: boolean;
  floorSurfaceZM: number;
  pickPlaceSafeZoneWarning: string | null;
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
  setSafePostureEnabled: (enabled: boolean) => void;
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

  // Pick & Place smooth path generation & playback
  setPickPointWorld: (
    pos: Vec3,
    options?: { clampToSafe?: boolean },
  ) => { accepted: boolean; point: Vec3; warning: string | null };
  setPlacePointWorld: (
    pos: Vec3,
    options?: { clampToSafe?: boolean },
  ) => { accepted: boolean; point: Vec3; warning: string | null };
  clearPickPlaceSafeZoneWarning: () => void;
  swapPickPlacePoints: () => void;
  setPickFromCurrentTcp: () => void;
  setPlaceFromCurrentTcp: () => void;
  setPickPlaceOptions: (
    opts: Partial<{
      liftHeightM: number;
      dwellSec: number;
      speedScale: number;
      returnToApproach: boolean;
      loop: boolean;
      profileType: MotionProfileType;
    }>,
  ) => void;
  setPickPlaceGizmoTarget: (target: PickPlaceGizmoTarget) => void;
  generatePickPlacePath: () => PickPlacePlan | null;
  playPickPlacePath: () => void;
  pausePickPlacePath: () => void;
  stopPickPlacePath: (resetToStart?: boolean) => void;
  scrubPickPlacePath: (timeSec: number) => void;
  stepPickPlacePlayback: (dtSec: number) => void;
  resetMotorRpmStats: () => void;
  setMotorMaxRpmLimit: (id: JointId, maxRpm: number) => void;
  setPickPlaceJointAngleLimit: (
    id: JointId,
    patch: Partial<PathJointAngleLimit>,
    options?: { regenerate?: boolean },
  ) => void;
  resetPickPlaceJointAngleLimits: () => void;
  setPickPlaceLimitPreview: (preview: JointAngleLimitPreview | null) => void;
  hydrateAngleLimitSlotsFromDisk: () => Promise<void>;
  addAngleLimitSlot: (name?: string) => JointAngleLimitSlot;
  saveCurrentAngleLimitsToSlot: (slotId?: string) => JointAngleLimitSlot;
  loadAngleLimitSlot: (slotId: string) => void;
  renameAngleLimitSlot: (slotId: string, name: string) => void;
  deleteAngleLimitSlot: (slotId: string) => void;
  setPickPlaceObstacle: (
    patch: Partial<ObstacleCubeConfig>,
    options?: { regenerate?: boolean },
  ) => void;
  resetPickPlaceObstacle: () => void;
  selectObstacle: (id: string | null) => void;
  addObstacleCube: (patch?: Partial<ObstacleCubeConfig>) => ObstacleCubeItem;
  generateObstaclePreset: (preset: ObstacleGeneratorPreset) => void;
  updateObstacleCube: (
    id: string,
    patch: Partial<ObstacleCubeConfig>,
    options?: { regenerate?: boolean },
  ) => void;
  removeObstacleCube: (id: string) => void;
  clearAllObstacles: () => void;
  setLinkCylinderRadiusM: (radiusM: number, options?: { regenerate?: boolean }) => void;
  toggleShowLinkCylinders: () => void;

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

  const savedPp = loadPickPlaceSession();
  const initialLinkRadius =
    savedPp?.linkCylinderRadiusM ??
    savedPp?.obstacle?.linkCylinderRadiusM ??
    DEFAULT_LINK_CYLINDER_RADIUS_M;
  const initialObstacles: ObstacleCubeItem[] = savedPp?.obstacles
    ? savedPp.obstacles.map((o) => ({
        ...sanitizeObstacleCube({ ...o, linkCylinderRadiusM: initialLinkRadius }),
        id: o.id,
        name: o.name,
      }))
    : savedPp?.obstacle
      ? [
          {
            ...sanitizeObstacleCube({
              ...savedPp.obstacle,
              linkCylinderRadiusM: initialLinkRadius,
            }),
            id: 'obs_1',
            name: 'Cube 1',
          },
        ]
      : [createDefaultObstacleItem(initialLinkRadius)];
  const initialSelectedObstacleId =
    savedPp?.selectedObstacleId &&
    initialObstacles.some((o) => o.id === savedPp.selectedObstacleId)
      ? savedPp.selectedObstacleId
      : initialObstacles[0]?.id ?? null;
  const initialSelectedObstacle: ObstacleCubeConfig =
    initialObstacles.find((o) => o.id === initialSelectedObstacleId) ??
    initialObstacles[0] ?? {
      enabled: false,
      centerWorld: [...DEFAULT_OBSTACLE_CUBE.centerWorld],
      sizeM: [...DEFAULT_OBSTACLE_CUBE.sizeM],
      safetyRadiusM: DEFAULT_OBSTACLE_CUBE.safetyRadiusM,
      linkCylinderRadiusM: initialLinkRadius,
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
    safePostureEnabled: true,
    ikBranchPreference: 'auto',
    ikLastBranchKey: null,
    ikEndEffector: null,
    ikTargetWorld: null,
    ikLastResult: null,
    ikWarning: null,
    ikTrajectory: null,
    pickPointWorld: savedPp ? [...savedPp.pickPointWorld] : [...DEFAULT_PICK_WORLD_M],
    placePointWorld: savedPp ? [...savedPp.placePointWorld] : [...DEFAULT_PLACE_WORLD_M],
    pickPlaceLiftHeightM: savedPp ? savedPp.liftHeightM : DEFAULT_LIFT_HEIGHT_M,
    pickPlaceDwellSec: savedPp ? savedPp.dwellSec : DEFAULT_DWELL_SEC,
    pickPlaceSpeedScale: savedPp ? savedPp.speedScale : 1.0,
    pickPlaceReturnToApproach: savedPp ? savedPp.returnToApproach : true,
    pickPlaceLoop: savedPp ? savedPp.loop : false,
    pickPlaceGizmoTarget: 'none',
    pickPlacePlan: null,
    pickPlaceDirty: true,
    pickPlacePlaying: false,
    pickPlaceTimeSec: 0,
    pickPlaceProfileType: savedPp ? savedPp.profileType : 'scurve',
    liveMotorRpm: createEmptyMotorRpm(),
    motorRpmStats: createEmptyMotorRpmStats(),
    motorMaxRpmLimits: savedPp
      ? { ...savedPp.motorMaxRpmLimits }
      : { ...DEFAULT_MOTOR_MAX_RPM_LIMITS },
    pickPlaceJointAngleLimits: createDefaultPathJointAngleLimits(),
    pickPlaceLimitPreview: null,
    pickPlaceAngleLimitSlots: listAngleLimitSlotsLocal(),
    activeAngleLimitSlotId: null,
    pickPlaceObstacle: initialSelectedObstacle,
    pickPlaceObstacles: initialObstacles,
    selectedObstacleId: initialSelectedObstacleId,
    linkCylinderRadiusM: initialLinkRadius,
    showLinkCylinders: true,
    floorSurfaceZM: DEFAULT_FLOOR_SURFACE_Z_M,
    pickPlaceSafeZoneWarning: null,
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
let obstaclePresetSeed = 1;

function syncObstaclesWithRadius(
  obstacles: ObstacleCubeItem[],
  linkCylinderRadiusM: number,
): ObstacleCubeItem[] {
  return obstacles.map((o) =>
    o.linkCylinderRadiusM === linkCylinderRadiusM
      ? o
      : { ...o, linkCylinderRadiusM },
  );
}

function getSyncedSelectedObstacle(
  obstacles: ObstacleCubeItem[],
  selectedId: string | null,
  linkCylinderRadiusM: number,
): { selectedId: string | null; selected: ObstacleCubeConfig } {
  const found =
    (selectedId ? obstacles.find((o) => o.id === selectedId) : undefined) ??
    obstacles[0] ??
    null;
  if (!found) {
    return {
      selectedId: null,
      selected: {
        enabled: false,
        centerWorld: [...DEFAULT_OBSTACLE_CUBE.centerWorld],
        sizeM: [...DEFAULT_OBSTACLE_CUBE.sizeM],
        safetyRadiusM: DEFAULT_OBSTACLE_CUBE.safetyRadiusM,
        linkCylinderRadiusM,
      },
    };
  }
  return {
    selectedId: found.id,
    selected: { ...found, linkCylinderRadiusM },
  };
}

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

function updateMotorRpmTracking(
  prevStats: Record<JointId, MotorRpmStats>,
  currentRpm: Record<JointId, number>,
): Record<JointId, MotorRpmStats> {
  const next: Record<JointId, MotorRpmStats> = {
    J1: prevStats.J1,
    J2: prevStats.J2,
    J3: prevStats.J3,
    J4: prevStats.J4,
  };
  let changed = false;
  for (const jid of JOINT_ORDER) {
    const rpm = Number.isFinite(currentRpm[jid]) ? currentRpm[jid] : 0;
    const prev = prevStats[jid];
    const minRpm = Math.min(prev.minRpm, rpm);
    const maxRpm = Math.max(prev.maxRpm, rpm);
    const peakAbsRpm = Math.max(prev.peakAbsRpm, Math.abs(rpm));
    if (minRpm !== prev.minRpm || maxRpm !== prev.maxRpm || peakAbsRpm !== prev.peakAbsRpm) {
      next[jid] = { minRpm, maxRpm, peakAbsRpm };
      changed = true;
    }
  }
  return changed ? next : prevStats;
}

function buildActiveJointAngleLimitsMap(
  limits: Record<JointId, PathJointAngleLimit>,
): Partial<Record<JointId, JointLimits | null>> {
  const jointAngleLimits: Partial<Record<JointId, JointLimits | null>> = {};
  for (const jid of JOINT_ORDER) {
    const lim = limits[jid];
    if (lim && lim.enabled) {
      jointAngleLimits[jid] = {
        min: (lim.minDeg * Math.PI) / 180,
        max: (lim.maxDeg * Math.PI) / 180,
      };
    }
  }
  return jointAngleLimits;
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
  const side = detectJ4AzimuthSide(components, joints, transmissions);
  const sol = solveJ4ForGroundPitch(
    components,
    joints,
    transmissions,
    (lockedAngleDeg * Math.PI) / 180,
    undefined,
    side,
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
      floorSurfaceZM: getFloorSurfaceZM(manifest),
      pickPlaceSafeZoneWarning: null,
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
        pickPlaceDirty: true,
        pickPlacePlaying: false,
        pickPlaceTimeSec: 0,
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
      const eeFloor =
        s.ikEndEffector && s.components[s.ikEndEffector.componentId]
          ? s.ikEndEffector
          : getDefaultEndEffector(s.components, locked.joints, s.transmissions);
      const floorRes = clampJointMoveAboveFloor({
        placements: s.components,
        prevJoints: s.joints,
        candidateJoints: locked.joints,
        transmissions: s.transmissions,
        endEffector: eeFloor,
        floorSurfaceZM: s.floorSurfaceZM,
        linkRadiusM: s.linkCylinderRadiusM,
        j4LockEnabled: s.j4OrientationLockEnabled,
        j4LockedAngleDeg: s.j4LockedAngleDeg,
      });
      const finalWarnings = floorRes.clamped
        ? { ...locked.warnings, [id]: floorRes.warning }
        : locked.warnings;
      return {
        joints: floorRes.joints,
        jointWarnings: finalWarnings,
        ikTargetWorld: syncIkTargetToTcp(s, s.components, floorRes.joints, s.transmissions),
        ikLastResult: null,
        ikTrajectory: null,
        pickPlacePlaying: false,
        pickPlaceDirty: true,
        pickPlaceTimeSec: 0,
        pickPlaceLimitPreview: null,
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
      const eeFloor =
        s.ikEndEffector && s.components[s.ikEndEffector.componentId]
          ? s.ikEndEffector
          : getDefaultEndEffector(s.components, locked.joints, s.transmissions);
      const floorRes = clampJointMoveAboveFloor({
        placements: s.components,
        prevJoints: s.joints,
        candidateJoints: locked.joints,
        transmissions: s.transmissions,
        endEffector: eeFloor,
        floorSurfaceZM: s.floorSurfaceZM,
        linkRadiusM: s.linkCylinderRadiusM,
        j4LockEnabled: s.j4OrientationLockEnabled,
        j4LockedAngleDeg: s.j4LockedAngleDeg,
      });
      const finalWarnings = floorRes.clamped
        ? { ...locked.warnings, [id]: floorRes.warning }
        : locked.warnings;
      return {
        joints: floorRes.joints,
        jointWarnings: finalWarnings,
        ikTargetWorld: syncIkTargetToTcp(s, s.components, floorRes.joints, s.transmissions),
        ikLastResult: null,
        ikTrajectory: null,
        pickPlacePlaying: false,
        pickPlaceDirty: true,
        pickPlaceTimeSec: 0,
        pickPlaceLimitPreview: null,
      };
    }),

  setJointMotorVelocityRad: (id, velocityRadPerSec) =>
    set((s) => {
      if (!Number.isFinite(velocityRadPerSec)) return s;
      const limitRad = rpmToRadPerSec(Math.max(5, s.motorMaxRpmLimits[id] ?? 600));
      const clamped = Math.max(-limitRad, Math.min(limitRad, velocityRadPerSec));
      return {
        joints: { ...s.joints, [id]: { ...s.joints[id], motorVelocityRadPerSec: clamped } },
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
        pickPlacePlaying: running ? false : s.pickPlacePlaying,
        liveMotorRpm: running
          ? s.liveMotorRpm
          : { ...s.liveMotorRpm, [id]: 0 },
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
      pickPlacePlaying: false,
      liveMotorRpm: createEmptyMotorRpm(),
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
        pickPlacePlaying: false,
        pickPlaceDirty: true,
        pickPlaceTimeSec: 0,
        pickPlaceLimitPreview: null,
        liveMotorRpm: createEmptyMotorRpm(),
        motorRpmStats: createEmptyMotorRpmStats(),
      };
    }),

  stepSimulation: (dtSec) =>
    set((s) => {
      let changed = false;
      const baseJoints = { ...s.joints };
      const nextRunning = { ...s.runningJoints };
      const baseWarnings = { ...s.jointWarnings };
      const nextRpm = createEmptyMotorRpm();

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
        if (step.isRunning) {
          nextRpm[jid] = radPerSecToRpm(baseJoints[jid].motorVelocityRadPerSec);
        }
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
      const eeFloor =
        s.ikEndEffector && s.components[s.ikEndEffector.componentId]
          ? s.ikEndEffector
          : getDefaultEndEffector(s.components, locked.joints, s.transmissions);
      const floorRes = clampJointMoveAboveFloor({
        placements: s.components,
        prevJoints: s.joints,
        candidateJoints: locked.joints,
        transmissions: s.transmissions,
        endEffector: eeFloor,
        floorSurfaceZM: s.floorSurfaceZM,
        linkRadiusM: s.linkCylinderRadiusM,
        j4LockEnabled: s.j4OrientationLockEnabled,
        j4LockedAngleDeg: s.j4LockedAngleDeg,
      });
      let finalWarnings = locked.warnings;
      if (floorRes.clamped) {
        finalWarnings = { ...locked.warnings };
        for (const jid of JOINT_ORDER) {
          if (s.runningJoints[jid]) {
            nextRunning[jid] = false;
            nextRpm[jid] = 0;
            finalWarnings[jid] = floorRes.warning;
          }
        }
      }
      return {
        joints: floorRes.joints,
        runningJoints: nextRunning,
        jointWarnings: finalWarnings,
        ikTargetWorld: syncIkTargetToTcp(s, s.components, floorRes.joints, s.transmissions),
        ikLastResult: null,
        pickPlaceDirty: true,
        pickPlaceTimeSec: 0,
        liveMotorRpm: nextRpm,
        motorRpmStats: updateMotorRpmTracking(s.motorRpmStats, nextRpm),
      };
    }),

  setMotionTab: (motionTab) =>
    set((s) => {
      const nextGizmo = motionTab === 'path' ? s.pickPlaceGizmoTarget : 'none';
      const nextPreview = motionTab === 'path' ? s.pickPlaceLimitPreview : null;
      if (motionTab !== 'ik') {
        return {
          motionTab,
          pickPlaceGizmoTarget: nextGizmo,
          pickPlaceLimitPreview: nextPreview,
        };
      }
      let ee = s.ikEndEffector;
      if (!ee || !s.components[ee.componentId]) {
        ee = getDefaultEndEffector(s.components, s.joints, s.transmissions);
      }
      const targetWorld = computeTcpWorld(s.components, s.joints, s.transmissions, ee);
      return {
        motionTab,
        pickPlaceGizmoTarget: 'none',
        pickPlaceLimitPreview: null,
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
    const patch: Partial<AppDataState> = { ikEndEffector: ee, ikTargetWorld: nextTarget };

    // Clamp legacy saved Pick/Place points into the mathematical 3D safe workspace sphere
    const safeSphere = computeSafeWorkspaceSphere({
      placements: s.components,
      joints: s.joints,
      transmissions: s.transmissions,
      endEffector: ee,
      floorSurfaceZM: s.floorSurfaceZM,
      linkRadiusM: s.linkCylinderRadiusM,
    });
    if (safeSphere) {
      const kinParams = {
        placements: s.components,
        joints: s.joints,
        transmissions: s.transmissions,
        endEffector: ee,
        pitchMode: s.j4OrientationLockEnabled ? ('fixed' as const) : s.ikPitchMode,
        targetPitchRad: ((s.j4OrientationLockEnabled ? s.j4LockedAngleDeg : s.ikTargetPitchDeg) * Math.PI) / 180,
        enforceSafePosture: s.safePostureEnabled,
        j4LockEnabled: s.j4OrientationLockEnabled,
        j4LockedAngleDeg: s.j4LockedAngleDeg,
        linkRadiusM: s.linkCylinderRadiusM,
      };
      const pickEval = evaluatePointInSafeWorkspace(s.pickPointWorld, safeSphere, kinParams);
      if (!pickEval.safe) {
        patch.pickPointWorld = pickEval.nearestSafePoint;
        patch.pickPlaceDirty = true;
      }
      const placeEval = evaluatePointInSafeWorkspace(s.placePointWorld, safeSphere, kinParams);
      if (!placeEval.safe) {
        patch.placePointWorld = placeEval.nearestSafePoint;
        patch.pickPlaceDirty = true;
      }
    }
    set(patch);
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
      pickPlaceGizmoTarget: 'none',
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
    set({
      ikSolverMode,
      ikLastResult: null,
      ikWarning: null,
      ikTrajectory: null,
      pickPlaceDirty: true,
      pickPlacePlaying: false,
    }),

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
        pickPlacePlaying: false,
        pickPlaceDirty: true,
      });
      if (get().motionTab === 'path' && get().pickPlacePlan !== null) {
        get().generatePickPlacePath();
      }
      return;
    }

    set({
      j4OrientationLockEnabled: true,
      j4LockedAngleDeg: nextAngleDeg,
      ikPitchMode: 'fixed',
      ikTargetPitchDeg: nextAngleDeg,
      runningJoints: { ...s.runningJoints, J4: false },
      pickPlacePlaying: false,
      pickPlaceDirty: true,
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
    if (get().motionTab === 'path' && get().pickPlacePlan !== null) {
      get().generatePickPlacePath();
    }
  },

  lockJ4ToCurrentAngle: () => {
    const s = get();
    const side = detectJ4AzimuthSide(s.components, s.joints, s.transmissions);
    const rad = computeJ4GroundPitchRad(s.components, s.joints, s.transmissions, undefined, side);
    if (rad === null) return;
    const deg = Math.round(((rad * 180) / Math.PI) * 10) / 10;
    get().setJ4OrientationLock(true, deg);
  },

  setSafePostureEnabled: (safePostureEnabled) => {
    set({
      safePostureEnabled,
      ikLastBranchKey: null,
      pickPlacePlaying: false,
      pickPlaceDirty: true,
    });
    if (get().motionTab === 'path' && get().pickPlacePlan !== null) {
      get().generatePickPlacePath();
    }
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
      pickPlaceDirty: true,
      pickPlacePlaying: false,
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
      pickPlaceDirty: true,
      pickPlacePlaying: false,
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
      enforceSafePosture: s.safePostureEnabled,
      floorSurfaceZM: s.floorSurfaceZM,
      linkRadiusM: s.linkCylinderRadiusM,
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

    let effectiveWaypoints = plan.motorWaypoints;
    let effectiveFinalMotors = plan.finalMotorAnglesRad;
    let effectiveBranchKey = plan.chosenBranchKey ?? s.ikLastBranchKey;
    let effectiveResult = plan.result;

    // Obstacle-aware IK routing using full-arm safety cylinders across all enabled obstacles
    const activeObsList = syncObstaclesWithRadius(s.pickPlaceObstacles, s.linkCylinderRadiusM).filter(
      (o) => o.enabled,
    );
    if (activeObsList.length > 0 && effectiveWaypoints.length > 0) {
      const clrCheck = areMotorWaypointsClearOfObstacle({
        placements: s.components,
        joints: s.joints,
        transmissions: s.transmissions,
        endEffector: ee,
        activeJointIds: plan.result.activeJointIds,
        startMotors,
        motorWaypoints: effectiveWaypoints,
        obstacles: activeObsList,
      });
      if (!clrCheck.clear) {
        if (isLiveDrag) {
          const warn = `Held position — arm safety cylinder (${clrCheck.worstPart}) enters ${clrCheck.worstObstacleName ?? 'obstacle'} safety zone (${(clrCheck.minClearanceM * 1000).toFixed(1)} mm).`;
          const blockedRes = {
            ...plan.result,
            blocked: true,
            status: 'jump_blocked' as const,
            warning: warn,
            message: warn,
          };
          set({
            ikEndEffector: ee,
            ikTargetWorld: snapToAchieved
              ? [...plan.result.achievedPositionWorld]
              : s.ikTargetWorld,
            ikLastResult: blockedRes,
            ikWarning: warn,
            ikTrajectory: null,
            ikLastBranchKey: s.ikLastBranchKey,
            runningJoints: { J1: false, J2: false, J3: false, J4: false },
          });
          return blockedRes;
        }

        const obsMove = planSingleObstacleAwareMove({
          placements: s.components,
          joints: s.joints,
          transmissions: s.transmissions,
          endEffector: ee,
          targetWorld: target,
          obstacles: activeObsList,
          liftHeightM: s.pickPlaceLiftHeightM,
          solverMode: s.ikSolverMode,
          pitchMode: s.ikPitchMode,
          targetPitchRad: (s.ikTargetPitchDeg * Math.PI) / 180,
          branchPreference: s.ikBranchPreference,
          preferredBranchKey: s.ikLastBranchKey,
          j4LockEnabled: s.j4OrientationLockEnabled,
          j4LockedAngleDeg: s.j4LockedAngleDeg,
          enforceSafePosture: s.safePostureEnabled,
          floorSurfaceZM: s.floorSurfaceZM,
          linkCylinderRadiusM: s.linkCylinderRadiusM,
        });
        if (!obsMove.ok) {
          const blockedRes = {
            ...plan.result,
            blocked: true,
            status: 'jump_blocked' as const,
            warning: obsMove.warning,
            message: obsMove.warning,
          };
          set({
            ikEndEffector: ee,
            ikTargetWorld: snapToAchieved
              ? [...plan.result.achievedPositionWorld]
              : s.ikTargetWorld,
            ikLastResult: blockedRes,
            ikWarning: obsMove.warning,
            ikTrajectory: null,
            ikLastBranchKey: s.ikLastBranchKey,
            runningJoints: { J1: false, J2: false, J3: false, J4: false },
          });
          return blockedRes;
        }
        effectiveWaypoints = obsMove.motorWaypoints;
        effectiveFinalMotors = obsMove.finalMotorAnglesRad;
        effectiveBranchKey = obsMove.chosenBranchKey ?? effectiveBranchKey;
        effectiveResult = {
          ...plan.result,
          pathType: obsMove.strategy === 'rrt_connect' || obsMove.strategy === 'joint_via'
            ? 'joint_space'
            : 'cartesian',
        };
      }
    }

    const nextTargetWorld: Vec3 | null = snapToAchieved
      ? [...effectiveResult.achievedPositionWorld]
      : s.ikTargetWorld;

    const shouldAnimate =
      animate &&
      effectiveWaypoints.length > 1 &&
      maxOutDelta > (3 * Math.PI) / 180;

    if (shouldAnimate) {
      set({
        ikEndEffector: ee,
        ikTargetWorld: nextTargetWorld,
        ikLastResult: effectiveResult,
        ikWarning: null,
        ikTrajectory: {
          activeJointIds: [...effectiveResult.activeJointIds],
          waypoints: [startMotors, ...effectiveWaypoints],
          segmentIndex: 0,
          segmentProgress: 0,
          maxOutputSpeedRadPerSec: Math.PI / 2,
        },
        ikLastBranchKey: effectiveBranchKey,
        runningJoints: { J1: false, J2: false, J3: false, J4: false },
        pickPlacePlaying: false,
        pickPlaceDirty: true,
        pickPlaceTimeSec: 0,
        pickPlaceLimitPreview: null,
      });
      return effectiveResult;
    }

    const nextJoints = { ...s.joints };
    const nextWarnings = { ...s.jointWarnings };
    for (const jid of effectiveResult.activeJointIds) {
      const solvedMotor = effectiveFinalMotors?.[jid];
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
      ikLastResult: effectiveResult,
      ikWarning: null,
      ikTrajectory: null,
      ikLastBranchKey: effectiveBranchKey,
      pickPlacePlaying: false,
      pickPlaceDirty: true,
      pickPlaceTimeSec: 0,
      pickPlaceLimitPreview: null,
    });
    return effectiveResult;
  },

  stepIkTrajectory: (dtSec) => {
    let finishedTrajectory = false;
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
      const effDt = Math.min(Math.max(dtSec, 0), 0.05);
      if (segIdx > lastSeg) {
        const finalWp = traj.waypoints[traj.waypoints.length - 1];
        for (const jid of traj.activeJointIds) {
          const m = finalWp[jid];
          if (m !== undefined && Number.isFinite(m)) {
            nextJoints[jid] = { ...nextJoints[jid], motorAngleRad: m };
          }
        }
        finishedTrajectory = true;
        return {
          joints: nextJoints,
          ikTrajectory: null,
          pickPlaceDirty: true,
          pickPlaceTimeSec: 0,
          liveMotorRpm: createEmptyMotorRpm(),
        };
      }

      const wA = traj.waypoints[segIdx];
      const wB = traj.waypoints[segIdx + 1];
      const nextRpm = createEmptyMotorRpm();
      for (const jid of traj.activeJointIds) {
        const prevM = s.joints[jid].motorAngleRad;
        const mA = wA[jid] ?? nextJoints[jid].motorAngleRad;
        const mB = wB[jid] ?? mA;
        const nextM = mA + (mB - mA) * segProg;
        nextJoints[jid] = {
          ...nextJoints[jid],
          motorAngleRad: nextM,
        };
        if (effDt > 1e-6) {
          nextRpm[jid] = radPerSecToRpm((nextM - prevM) / effDt);
        }
      }

      return {
        joints: nextJoints,
        ikTrajectory: {
          ...traj,
          segmentIndex: segIdx,
          segmentProgress: segProg,
        },
        pickPlaceDirty: true,
        pickPlaceTimeSec: 0,
        liveMotorRpm: nextRpm,
        motorRpmStats: updateMotorRpmTracking(s.motorRpmStats, nextRpm),
      };
    });
    if (finishedTrajectory) {
      const after = get();
      if (after.motionTab === 'path' && after.pickPlacePlan !== null) {
        after.generatePickPlacePath();
      }
    }
  },

  cancelIkTrajectory: () => set({ ikTrajectory: null }),
  clearIkWarning: () => set({ ikWarning: null }),

  setPickPointWorld: (pos, options) => {
    const s = get();
    const safe: Vec3 = [pos[0], pos[1], pos[2]];
    if (!safe.every((v) => Number.isFinite(v))) {
      return { accepted: false, point: s.pickPointWorld, warning: 'Invalid Pick coordinates.' };
    }
    const ee =
      s.ikEndEffector && s.components[s.ikEndEffector.componentId]
        ? s.ikEndEffector
        : getDefaultEndEffector(s.components, s.joints, s.transmissions);
    const safeSphere =
      s.cadStatus === 'loaded' && ee
        ? computeSafeWorkspaceSphere({
            placements: s.components,
            joints: s.joints,
            transmissions: s.transmissions,
            endEffector: ee,
            floorSurfaceZM: s.floorSurfaceZM,
            linkRadiusM: s.linkCylinderRadiusM,
          })
        : null;

    if (safeSphere && ee) {
      const evalRes = evaluatePointInSafeWorkspace(safe, safeSphere, {
        placements: s.components,
        joints: s.joints,
        transmissions: s.transmissions,
        endEffector: ee,
        pitchMode: s.j4OrientationLockEnabled ? 'fixed' : s.ikPitchMode,
        targetPitchRad:
          ((s.j4OrientationLockEnabled ? s.j4LockedAngleDeg : s.ikTargetPitchDeg) * Math.PI) / 180,
        enforceSafePosture: s.safePostureEnabled,
        j4LockEnabled: s.j4OrientationLockEnabled,
        j4LockedAngleDeg: s.j4LockedAngleDeg,
        linkRadiusM: s.linkCylinderRadiusM,
      });
      if (!evalRes.safe) {
        if (options?.clampToSafe) {
          const warn = `Pick (P1) constrained to safe 3D sphere — ${evalRes.reason}`;
          set({
            pickPointWorld: evalRes.nearestSafePoint,
            pickPlaceSafeZoneWarning: warn,
            pickPlaceDirty: true,
            pickPlacePlaying: false,
          });
          return { accepted: true, point: evalRes.nearestSafePoint, warning: warn };
        }
        const warn = `Pick (P1) rejected — ${evalRes.reason}`;
        set({ pickPlaceSafeZoneWarning: warn });
        return { accepted: false, point: s.pickPointWorld, warning: warn };
      }
    }

    set({
      pickPointWorld: safe,
      pickPlaceSafeZoneWarning: null,
      pickPlaceDirty: true,
      pickPlacePlaying: false,
    });
    return { accepted: true, point: safe, warning: null };
  },

  setPlacePointWorld: (pos, options) => {
    const s = get();
    const safe: Vec3 = [pos[0], pos[1], pos[2]];
    if (!safe.every((v) => Number.isFinite(v))) {
      return { accepted: false, point: s.placePointWorld, warning: 'Invalid Place coordinates.' };
    }
    const ee =
      s.ikEndEffector && s.components[s.ikEndEffector.componentId]
        ? s.ikEndEffector
        : getDefaultEndEffector(s.components, s.joints, s.transmissions);
    const safeSphere =
      s.cadStatus === 'loaded' && ee
        ? computeSafeWorkspaceSphere({
            placements: s.components,
            joints: s.joints,
            transmissions: s.transmissions,
            endEffector: ee,
            floorSurfaceZM: s.floorSurfaceZM,
            linkRadiusM: s.linkCylinderRadiusM,
          })
        : null;

    if (safeSphere && ee) {
      const evalRes = evaluatePointInSafeWorkspace(safe, safeSphere, {
        placements: s.components,
        joints: s.joints,
        transmissions: s.transmissions,
        endEffector: ee,
        pitchMode: s.j4OrientationLockEnabled ? 'fixed' : s.ikPitchMode,
        targetPitchRad:
          ((s.j4OrientationLockEnabled ? s.j4LockedAngleDeg : s.ikTargetPitchDeg) * Math.PI) / 180,
        enforceSafePosture: s.safePostureEnabled,
        j4LockEnabled: s.j4OrientationLockEnabled,
        j4LockedAngleDeg: s.j4LockedAngleDeg,
        linkRadiusM: s.linkCylinderRadiusM,
      });
      if (!evalRes.safe) {
        if (options?.clampToSafe) {
          const warn = `Place (P2) constrained to safe 3D sphere — ${evalRes.reason}`;
          set({
            placePointWorld: evalRes.nearestSafePoint,
            pickPlaceSafeZoneWarning: warn,
            pickPlaceDirty: true,
            pickPlacePlaying: false,
          });
          return { accepted: true, point: evalRes.nearestSafePoint, warning: warn };
        }
        const warn = `Place (P2) rejected — ${evalRes.reason}`;
        set({ pickPlaceSafeZoneWarning: warn });
        return { accepted: false, point: s.placePointWorld, warning: warn };
      }
    }

    set({
      placePointWorld: safe,
      pickPlaceSafeZoneWarning: null,
      pickPlaceDirty: true,
      pickPlacePlaying: false,
    });
    return { accepted: true, point: safe, warning: null };
  },

  clearPickPlaceSafeZoneWarning: () => set({ pickPlaceSafeZoneWarning: null }),

  swapPickPlacePoints: () =>
    set((s) => ({
      pickPointWorld: [...s.placePointWorld],
      placePointWorld: [...s.pickPointWorld],
      pickPlaceSafeZoneWarning: null,
      pickPlaceDirty: true,
      pickPlacePlaying: false,
    })),

  setPickFromCurrentTcp: () => {
    const s = get();
    const ee =
      s.ikEndEffector && s.components[s.ikEndEffector.componentId]
        ? s.ikEndEffector
        : getDefaultEndEffector(s.components, s.joints, s.transmissions);
    const tcp = computeTcpWorld(s.components, s.joints, s.transmissions, ee);
    if (!tcp) return;
    set({ ikEndEffector: ee });
    get().setPickPointWorld(tcp);
  },

  setPlaceFromCurrentTcp: () => {
    const s = get();
    const ee =
      s.ikEndEffector && s.components[s.ikEndEffector.componentId]
        ? s.ikEndEffector
        : getDefaultEndEffector(s.components, s.joints, s.transmissions);
    const tcp = computeTcpWorld(s.components, s.joints, s.transmissions, ee);
    if (!tcp) return;
    set({ ikEndEffector: ee });
    get().setPlacePointWorld(tcp);
  },

  setPickPlaceOptions: (opts) => {
    const prev = get();
    const nextLift =
      opts.liftHeightM !== undefined && Number.isFinite(opts.liftHeightM)
        ? Math.max(0.01, Math.min(0.25, opts.liftHeightM))
        : prev.pickPlaceLiftHeightM;
    const nextDwell =
      opts.dwellSec !== undefined && Number.isFinite(opts.dwellSec)
        ? Math.max(0, Math.min(3.0, opts.dwellSec))
        : prev.pickPlaceDwellSec;
    const nextSpeed =
      opts.speedScale !== undefined && Number.isFinite(opts.speedScale)
        ? Math.max(0.25, Math.min(2.5, opts.speedScale))
        : prev.pickPlaceSpeedScale;
    const nextRetreat =
      opts.returnToApproach !== undefined
        ? opts.returnToApproach
        : prev.pickPlaceReturnToApproach;
    const nextLoop = opts.loop !== undefined ? opts.loop : prev.pickPlaceLoop;
    const nextProfile = opts.profileType ?? prev.pickPlaceProfileType;

    const profileChanged = nextProfile !== prev.pickPlaceProfileType;
    const geometryChanged =
      nextLift !== prev.pickPlaceLiftHeightM ||
      nextDwell !== prev.pickPlaceDwellSec ||
      nextRetreat !== prev.pickPlaceReturnToApproach ||
      profileChanged;

    set({
      pickPlaceLiftHeightM: nextLift,
      pickPlaceDwellSec: nextDwell,
      pickPlaceSpeedScale: nextSpeed,
      pickPlaceReturnToApproach: nextRetreat,
      pickPlaceLoop: nextLoop,
      pickPlaceProfileType: nextProfile,
      pickPlaceDirty: geometryChanged ? true : prev.pickPlaceDirty,
      pickPlacePlaying: geometryChanged ? false : prev.pickPlacePlaying,
      liveMotorRpm: geometryChanged ? createEmptyMotorRpm() : prev.liveMotorRpm,
    });

    if (profileChanged && get().motionTab === 'path' && get().pickPlacePlan !== null) {
      get().generatePickPlacePath();
    }
  },

  setPickPlaceGizmoTarget: (target) =>
    set((s) => {
      if (target === 'tcp') {
        const ee =
          s.ikEndEffector && s.components[s.ikEndEffector.componentId]
            ? s.ikEndEffector
            : getDefaultEndEffector(s.components, s.joints, s.transmissions);
        const liveTcp = computeTcpWorld(s.components, s.joints, s.transmissions, ee);
        return {
          pickPlaceGizmoTarget: 'tcp',
          ikEnabled: false,
          ikEndEffector: ee,
          ikTargetWorld: liveTcp ?? s.ikTargetWorld,
          ikLastResult: null,
          ikWarning: null,
          ikTrajectory: null,
          pickPlacePlaying: false,
          pickPlaceLimitPreview: null,
          runningJoints: { J1: false, J2: false, J3: false, J4: false },
        };
      }
      if (target === 'obstacle_move' || target === 'obstacle_scale') {
        const list = [...s.pickPlaceObstacles];
        let selId = s.selectedObstacleId ?? list[0]?.id ?? null;
        if (selId) {
          const idx = list.findIndex((o) => o.id === selId);
          if (idx >= 0 && !list[idx].enabled) {
            list[idx] = { ...list[idx], enabled: true };
          }
        }
        const synced = getSyncedSelectedObstacle(list, selId, s.linkCylinderRadiusM);
        return {
          pickPlaceGizmoTarget: target,
          pickPlaceObstacles: list,
          selectedObstacleId: synced.selectedId,
          pickPlaceObstacle: synced.selected,
          ikEnabled: false,
          pickPlacePlaying: false,
          pickPlaceLimitPreview: null,
        };
      }
      return {
        pickPlaceGizmoTarget: target,
        ikEnabled: target !== 'none' ? false : s.ikEnabled,
      };
    }),

  generatePickPlacePath: () => {
    const s = get();
    const ee =
      s.ikEndEffector && s.components[s.ikEndEffector.componentId]
        ? s.ikEndEffector
        : getDefaultEndEffector(s.components, s.joints, s.transmissions);
    if (!ee) return null;

    const jointAngleLimits = buildActiveJointAngleLimitsMap(s.pickPlaceJointAngleLimits);

    const plan = planPickAndPlace({
      placements: s.components,
      joints: s.joints,
      transmissions: s.transmissions,
      endEffector: ee,
      pickWorld: s.pickPointWorld,
      placeWorld: s.placePointWorld,
      liftHeightM: s.pickPlaceLiftHeightM,
      dwellSec: s.pickPlaceDwellSec,
      returnToApproach: s.pickPlaceReturnToApproach,
      motionLimits: DEFAULT_MOTION_LIMITS,
      solverMode: s.ikSolverMode,
      pitchMode: s.ikPitchMode,
      targetPitchRad: (s.ikTargetPitchDeg * Math.PI) / 180,
      branchPreference: s.ikBranchPreference,
      preferredBranchKey: s.ikLastBranchKey,
      j4LockEnabled: s.j4OrientationLockEnabled,
      j4LockedAngleDeg: s.j4LockedAngleDeg,
      enforceSafePosture: s.safePostureEnabled,
      profileType: s.pickPlaceProfileType,
      motorMaxRpmLimits: s.motorMaxRpmLimits,
      jointAngleLimits,
      obstacles: syncObstaclesWithRadius(s.pickPlaceObstacles, s.linkCylinderRadiusM),
      floorSurfaceZM: s.floorSurfaceZM,
      linkCylinderRadiusM: s.linkCylinderRadiusM,
    });

    set({
      ikEndEffector: ee,
      pickPlacePlan: plan,
      pickPlaceDirty: false,
      pickPlacePlaying: false,
      pickPlaceTimeSec: 0,
      ikTrajectory: null,
      runningJoints: { J1: false, J2: false, J3: false, J4: false },
    });
    return plan;
  },

  playPickPlacePath: () => {
    let s = get();
    let needsRegen = !s.pickPlacePlan || !s.pickPlacePlan.valid || s.pickPlaceDirty;
    if (!needsRegen && s.pickPlacePlan && s.pickPlacePlan.valid) {
      if (s.pickPlaceTimeSec >= s.pickPlacePlan.totalDurationSec - 1e-4) {
        needsRegen = !doMotorAnglesMatch(
          s.joints,
          s.pickPlacePlan.startMotorAnglesRad,
          s.transmissions,
          s.pickPlacePlan.activeJointIds,
        );
      } else {
        const expected = evaluatePickPlacePlan(
          s.pickPlacePlan,
          s.pickPlaceTimeSec,
        ).motorAnglesRad;
        needsRegen = !doMotorAnglesMatch(
          s.joints,
          expected,
          s.transmissions,
          s.pickPlacePlan.activeJointIds,
        );
      }
    }

    if (needsRegen) {
      const generated = get().generatePickPlacePath();
      if (!generated || !generated.valid) return;
      s = get();
    }
    const plan = s.pickPlacePlan;
    if (!plan || !plan.valid || plan.totalDurationSec <= 1e-6) return;

    const restartFromZero = s.pickPlaceTimeSec >= plan.totalDurationSec - 1e-4;
    set({
      pickPlaceTimeSec: restartFromZero ? 0 : s.pickPlaceTimeSec,
      pickPlacePlaying: true,
      pickPlaceGizmoTarget: s.pickPlaceGizmoTarget === 'tcp' ? 'none' : s.pickPlaceGizmoTarget,
      pickPlaceLimitPreview: null,
      runningJoints: { J1: false, J2: false, J3: false, J4: false },
      ikTrajectory: null,
    });
  },

  pausePickPlacePath: () =>
    set({ pickPlacePlaying: false, liveMotorRpm: createEmptyMotorRpm() }),

  stopPickPlacePath: (resetToStart = false) =>
    set((s) => {
      if (!resetToStart || !s.pickPlacePlan || !s.pickPlacePlan.valid || s.pickPlaceDirty) {
        return {
          pickPlacePlaying: false,
          pickPlaceTimeSec: 0,
          pickPlaceDirty: true,
          pickPlaceLimitPreview: null,
          liveMotorRpm: createEmptyMotorRpm(),
        };
      }
      const nextJoints = { ...s.joints };
      const nextWarnings = { ...s.jointWarnings };
      for (const jid of s.pickPlacePlan.activeJointIds) {
        const m = s.pickPlacePlan.startMotorAnglesRad[jid];
        if (m !== undefined && Number.isFinite(m)) {
          nextJoints[jid] = { ...nextJoints[jid], motorAngleRad: m };
          nextWarnings[jid] = null;
        }
      }
      const locked = applyJ4LockIfEnabled(
        s.components,
        nextJoints,
        s.transmissions,
        nextWarnings,
        s.j4OrientationLockEnabled,
        s.j4LockedAngleDeg,
      );
      return {
        joints: locked.joints,
        jointWarnings: locked.warnings,
        ikTargetWorld: syncIkTargetToTcp(s, s.components, locked.joints, s.transmissions),
        pickPlacePlaying: false,
        pickPlaceTimeSec: 0,
        pickPlaceLimitPreview: null,
        liveMotorRpm: createEmptyMotorRpm(),
      };
    }),

  scrubPickPlacePath: (timeSec) =>
    set((s) => {
      const plan = s.pickPlacePlan;
      if (!plan || !plan.valid) {
        return {
          pickPlacePlaying: false,
          pickPlaceLimitPreview: null,
          liveMotorRpm: createEmptyMotorRpm(),
        };
      }
      const evalPose = evaluatePickPlacePlan(plan, timeSec);
      const nextJoints = { ...s.joints };
      const nextWarnings = { ...s.jointWarnings };
      for (const jid of plan.activeJointIds) {
        const m = evalPose.motorAnglesRad[jid];
        if (m !== undefined && Number.isFinite(m)) {
          nextJoints[jid] = { ...nextJoints[jid], motorAngleRad: m };
          nextWarnings[jid] = null;
        }
      }
      return {
        joints: nextJoints,
        jointWarnings: nextWarnings,
        ikTargetWorld: syncIkTargetToTcp(s, s.components, nextJoints, s.transmissions),
        pickPlacePlaying: false,
        pickPlaceTimeSec: evalPose.clampedTimeSec,
        pickPlaceLimitPreview: null,
        liveMotorRpm: createEmptyMotorRpm(),
      };
    }),

  stepPickPlacePlayback: (dtSec) =>
    set((s) => {
      if (!s.pickPlacePlaying || !s.pickPlacePlan || !s.pickPlacePlan.valid) {
        return s.pickPlacePlaying
          ? { pickPlacePlaying: false, liveMotorRpm: createEmptyMotorRpm() }
          : s;
      }
      const plan = s.pickPlacePlan;
      const totalDur = plan.totalDurationSec;
      if (totalDur <= 1e-6) {
        return { pickPlacePlaying: false, liveMotorRpm: createEmptyMotorRpm() };
      }

      const safeDt = Math.min(Math.max(dtSec, 0), 0.05) * s.pickPlaceSpeedScale;
      let activePlan = plan;
      let nextTime = s.pickPlaceTimeSec + safeDt;
      let stillPlaying = true;
      if (nextTime >= totalDur) {
        if (s.pickPlaceLoop) {
          const endPose = evaluatePickPlacePlan(plan, totalDur);
          const endJoints = { ...s.joints };
          for (const jid of plan.activeJointIds) {
            const m = endPose.motorAnglesRad[jid];
            if (m !== undefined && Number.isFinite(m)) {
              endJoints[jid] = { ...endJoints[jid], motorAngleRad: m };
            }
          }
          if (
            doMotorAnglesMatch(
              endJoints,
              plan.startMotorAnglesRad,
              s.transmissions,
              plan.activeJointIds,
            )
          ) {
            nextTime = nextTime % totalDur;
          } else {
            const overflow = nextTime - totalDur;
            const ee =
              s.ikEndEffector && s.components[s.ikEndEffector.componentId]
                ? s.ikEndEffector
                : getDefaultEndEffector(s.components, endJoints, s.transmissions);
            const loopPlan = ee
              ? planPickAndPlace({
                  placements: s.components,
                  joints: endJoints,
                  transmissions: s.transmissions,
                  endEffector: ee,
                  pickWorld: s.pickPointWorld,
                  placeWorld: s.placePointWorld,
                  liftHeightM: s.pickPlaceLiftHeightM,
                  dwellSec: s.pickPlaceDwellSec,
                  returnToApproach: s.pickPlaceReturnToApproach,
                  motionLimits: DEFAULT_MOTION_LIMITS,
                  solverMode: s.ikSolverMode,
                  pitchMode: s.ikPitchMode,
                  targetPitchRad: (s.ikTargetPitchDeg * Math.PI) / 180,
                  branchPreference: s.ikBranchPreference,
                  preferredBranchKey: s.ikLastBranchKey,
                  j4LockEnabled: s.j4OrientationLockEnabled,
                  j4LockedAngleDeg: s.j4LockedAngleDeg,
                  enforceSafePosture: s.safePostureEnabled,
                  profileType: s.pickPlaceProfileType,
                  motorMaxRpmLimits: s.motorMaxRpmLimits,
                  jointAngleLimits: buildActiveJointAngleLimitsMap(s.pickPlaceJointAngleLimits),
                  obstacles: syncObstaclesWithRadius(s.pickPlaceObstacles, s.linkCylinderRadiusM),
                  floorSurfaceZM: s.floorSurfaceZM,
                  linkCylinderRadiusM: s.linkCylinderRadiusM,
                })
              : null;
            if (loopPlan && loopPlan.valid && loopPlan.totalDurationSec > 1e-6) {
              activePlan = loopPlan;
              nextTime = overflow % loopPlan.totalDurationSec;
            } else {
              nextTime = totalDur;
              stillPlaying = false;
            }
          }
        } else {
          nextTime = totalDur;
          stillPlaying = false;
        }
      }

      const evalPose = evaluatePickPlacePlan(activePlan, nextTime);
      const nextJoints = { ...s.joints };
      const nextWarnings = { ...s.jointWarnings };
      for (const jid of activePlan.activeJointIds) {
        const m = evalPose.motorAnglesRad[jid];
        if (m !== undefined && Number.isFinite(m)) {
          nextJoints[jid] = { ...nextJoints[jid], motorAngleRad: m };
          nextWarnings[jid] = null;
        }
      }

      const scaledRpm: Record<JointId, number> = stillPlaying
        ? {
            J1: evalPose.motorRpm.J1 * s.pickPlaceSpeedScale,
            J2: evalPose.motorRpm.J2 * s.pickPlaceSpeedScale,
            J3: evalPose.motorRpm.J3 * s.pickPlaceSpeedScale,
            J4: evalPose.motorRpm.J4 * s.pickPlaceSpeedScale,
          }
        : createEmptyMotorRpm();

      return {
        joints: nextJoints,
        jointWarnings: nextWarnings,
        ikTargetWorld: syncIkTargetToTcp(s, s.components, nextJoints, s.transmissions),
        pickPlacePlan: activePlan,
        pickPlaceDirty: false,
        pickPlaceTimeSec: evalPose.clampedTimeSec,
        pickPlacePlaying: stillPlaying,
        liveMotorRpm: scaledRpm,
        motorRpmStats: updateMotorRpmTracking(s.motorRpmStats, scaledRpm),
      };
    }),

  resetMotorRpmStats: () => set({ motorRpmStats: createEmptyMotorRpmStats() }),

  setMotorMaxRpmLimit: (id, maxRpm) => {
    if (!Number.isFinite(maxRpm)) return;
    const clampedRpm = Math.max(5, Math.min(600, maxRpm));
    const limitRad = rpmToRadPerSec(clampedRpm);
    set((s) => {
      const currVel = s.joints[id].motorVelocityRadPerSec;
      const nextVel = Math.max(-limitRad, Math.min(limitRad, currVel));
      return {
        motorMaxRpmLimits: { ...s.motorMaxRpmLimits, [id]: clampedRpm },
        joints:
          nextVel === currVel
            ? s.joints
            : { ...s.joints, [id]: { ...s.joints[id], motorVelocityRadPerSec: nextVel } },
        pickPlaceDirty: true,
        pickPlacePlaying: false,
        liveMotorRpm: createEmptyMotorRpm(),
      };
    });
    if (get().motionTab === 'path' && get().pickPlacePlan !== null) {
      get().generatePickPlacePath();
    }
  },

  setPickPlaceJointAngleLimit: (id, patch, options) => {
    const clampDeg = (v: number) =>
      Math.max(PATH_JOINT_ANGLE_SLIDER_MIN_DEG, Math.min(PATH_JOINT_ANGLE_SLIDER_MAX_DEG, v));
    set((s) => {
      const prev = s.pickPlaceJointAngleLimits[id];
      const hasMin = patch.minDeg !== undefined && Number.isFinite(patch.minDeg);
      const hasMax = patch.maxDeg !== undefined && Number.isFinite(patch.maxDeg);
      let nextMin = hasMin ? clampDeg(patch.minDeg!) : prev.minDeg;
      let nextMax = hasMax ? clampDeg(patch.maxDeg!) : prev.maxDeg;

      if (hasMin && !hasMax) {
        nextMin = Math.min(nextMin, nextMax - 1);
      } else if (!hasMin && hasMax) {
        nextMax = Math.max(nextMax, nextMin + 1);
      } else if (hasMin && hasMax && nextMin >= nextMax) {
        if (nextMin <= PATH_JOINT_ANGLE_SLIDER_MAX_DEG - 1) {
          nextMax = nextMin + 1;
        } else {
          nextMin = nextMax - 1;
        }
      }

      const nextEnabled =
        patch.enabled !== undefined
          ? patch.enabled
          : hasMin || hasMax
            ? true
            : prev.enabled;

      return {
        pickPlaceJointAngleLimits: {
          ...s.pickPlaceJointAngleLimits,
          [id]: {
            enabled: nextEnabled,
            minDeg: nextMin,
            maxDeg: nextMax,
          },
        },
        pickPlaceDirty: true,
        pickPlacePlaying: false,
        liveMotorRpm: createEmptyMotorRpm(),
      };
    });
    if ((options?.regenerate ?? true) && get().motionTab === 'path' && get().pickPlacePlan !== null) {
      get().generatePickPlacePath();
    }
  },

  resetPickPlaceJointAngleLimits: () => {
    set({
      pickPlaceJointAngleLimits: createDefaultPathJointAngleLimits(),
      pickPlaceLimitPreview: null,
      pickPlaceDirty: true,
      pickPlacePlaying: false,
      liveMotorRpm: createEmptyMotorRpm(),
    });
    if (get().motionTab === 'path' && get().pickPlacePlan !== null) {
      get().generatePickPlacePath();
    }
  },

  setPickPlaceLimitPreview: (preview) => {
    if (!preview || !Number.isFinite(preview.angleDeg)) {
      set({ pickPlaceLimitPreview: null });
      return;
    }
    const s = get();
    let finalPreview = preview;
    const joint = s.joints[preview.jointId];
    const tx = joint?.transmissionId ? s.transmissions[joint.transmissionId] : undefined;
    const ee =
      s.ikEndEffector && s.components[s.ikEndEffector.componentId]
        ? s.ikEndEffector
        : getDefaultEndEffector(s.components, s.joints, s.transmissions);
    if (joint && tx && ee && isJointConfigured(joint, s.transmissions)) {
      const candMotor = defaultTransmissionModel.invertOutputAngle(
        (preview.angleDeg * Math.PI) / 180,
        {
          ratio: tx.ratio,
          direction: joint.direction,
          zeroOffsetRad: joint.zeroOffset,
        },
      );
      const candJoints: Record<JointId, JointDef> = {
        ...s.joints,
        [preview.jointId]: { ...joint, limits: null, motorAngleRad: candMotor },
      };
      const floorRes = clampJointMoveAboveFloor({
        placements: s.components,
        prevJoints: s.joints,
        candidateJoints: candJoints,
        transmissions: s.transmissions,
        endEffector: ee,
        floorSurfaceZM: s.floorSurfaceZM,
        linkRadiusM: s.linkCylinderRadiusM,
      });
      if (floorRes.clamped) {
        const clampedOut = computeJointOutput(
          { ...floorRes.joints[preview.jointId], limits: null },
          s.transmissions,
        ).outputAngleRad;
        finalPreview = {
          ...preview,
          angleDeg: (clampedOut * 180) / Math.PI,
        };
      }
    }
    set({
      pickPlaceLimitPreview: finalPreview,
      pickPlacePlaying: false,
      runningJoints: { J1: false, J2: false, J3: false, J4: false },
      liveMotorRpm: createEmptyMotorRpm(),
    });
  },

  hydrateAngleLimitSlotsFromDisk: async () => {
    const res = await loadAngleLimitSlotsFromDisk();
    if (!res.ok) return;
    if (res.exists) {
      saveAngleLimitSlotsLocal(res.slots);
      set((s) => ({
        pickPlaceAngleLimitSlots: res.slots,
        activeAngleLimitSlotId:
          s.activeAngleLimitSlotId && res.slots.some((sl) => sl.id === s.activeAngleLimitSlotId)
            ? s.activeAngleLimitSlotId
            : null,
      }));
    } else {
      const current = get().pickPlaceAngleLimitSlots;
      if (current.length > 0) {
        void syncAngleLimitSlotsToDisk(current);
      }
    }
  },

  addAngleLimitSlot: (name) => {
    const s = get();
    const slot = createAngleLimitSlot(
      s.pickPlaceJointAngleLimits,
      s.pickPlaceAngleLimitSlots,
      name,
    );
    const nextSlots = [...s.pickPlaceAngleLimitSlots, slot];
    saveAngleLimitSlotsLocal(nextSlots);
    void syncAngleLimitSlotsToDisk(nextSlots);
    set({
      pickPlaceAngleLimitSlots: nextSlots,
      activeAngleLimitSlotId: slot.id,
      statusMessage: `Saved angle limits to "${slot.name}" (${ANGLE_LIMIT_SLOTS_REL_PATH}).`,
    });
    return slot;
  },

  saveCurrentAngleLimitsToSlot: (slotId) => {
    const s = get();
    const targetId = slotId ?? s.activeAngleLimitSlotId;
    const idx = targetId
      ? s.pickPlaceAngleLimitSlots.findIndex((sl) => sl.id === targetId)
      : -1;
    if (idx < 0) {
      return get().addAngleLimitSlot();
    }
    const updated: JointAngleLimitSlot = {
      ...s.pickPlaceAngleLimitSlots[idx],
      updatedAt: new Date().toISOString(),
      limits: sanitizeLimitsRecord(s.pickPlaceJointAngleLimits),
    };
    const nextSlots = [...s.pickPlaceAngleLimitSlots];
    nextSlots[idx] = updated;
    saveAngleLimitSlotsLocal(nextSlots);
    void syncAngleLimitSlotsToDisk(nextSlots);
    set({
      pickPlaceAngleLimitSlots: nextSlots,
      activeAngleLimitSlotId: updated.id,
      statusMessage: `Updated "${updated.name}" (${ANGLE_LIMIT_SLOTS_REL_PATH}).`,
    });
    return updated;
  },

  loadAngleLimitSlot: (slotId) => {
    const s = get();
    const slot = s.pickPlaceAngleLimitSlots.find((sl) => sl.id === slotId);
    if (!slot) return;
    set({
      pickPlaceJointAngleLimits: sanitizeLimitsRecord(slot.limits),
      activeAngleLimitSlotId: slot.id,
      pickPlaceLimitPreview: null,
      pickPlaceDirty: true,
      pickPlacePlaying: false,
      liveMotorRpm: createEmptyMotorRpm(),
      statusMessage: `Loaded angle limits from "${slot.name}".`,
    });
    if (get().motionTab === 'path' && get().pickPlacePlan !== null) {
      get().generatePickPlacePath();
    }
  },

  renameAngleLimitSlot: (slotId, name) => {
    const trimmed = name.trim();
    if (!trimmed) return;
    const s = get();
    const idx = s.pickPlaceAngleLimitSlots.findIndex((sl) => sl.id === slotId);
    if (idx < 0) return;
    const nextSlots = [...s.pickPlaceAngleLimitSlots];
    nextSlots[idx] = {
      ...nextSlots[idx],
      name: trimmed,
      updatedAt: new Date().toISOString(),
    };
    saveAngleLimitSlotsLocal(nextSlots);
    void syncAngleLimitSlotsToDisk(nextSlots);
    set({
      pickPlaceAngleLimitSlots: nextSlots,
    });
  },

  deleteAngleLimitSlot: (slotId) => {
    const s = get();
    const target = s.pickPlaceAngleLimitSlots.find((sl) => sl.id === slotId);
    if (!target) return;
    const nextSlots = s.pickPlaceAngleLimitSlots.filter((sl) => sl.id !== slotId);
    saveAngleLimitSlotsLocal(nextSlots);
    void syncAngleLimitSlotsToDisk(nextSlots);
    set({
      pickPlaceAngleLimitSlots: nextSlots,
      activeAngleLimitSlotId:
        s.activeAngleLimitSlotId === slotId ? null : s.activeAngleLimitSlotId,
      statusMessage: `Deleted angle limit slot "${target.name}".`,
    });
  },

  setPickPlaceObstacle: (patch, options) => {
    const s = get();
    const targetId = s.selectedObstacleId ?? s.pickPlaceObstacles[0]?.id ?? null;
    if (!targetId) {
      if (patch.enabled === false) return;
      const created = get().addObstacleCube(patch);
      if (patch.linkCylinderRadiusM !== undefined) {
        get().setLinkCylinderRadiusM(patch.linkCylinderRadiusM, options);
      }
      if ((options?.regenerate ?? true) && get().motionTab === 'path' && get().pickPlacePlan !== null) {
        get().generatePickPlacePath();
      }
      void created;
      return;
    }
    get().updateObstacleCube(targetId, patch, options);
  },

  selectObstacle: (id) =>
    set((s) => {
      if (id === null) {
        return {
          selectedObstacleId: null,
          pickPlaceGizmoTarget:
            s.pickPlaceGizmoTarget === 'obstacle_move' ||
            s.pickPlaceGizmoTarget === 'obstacle_scale'
              ? 'none'
              : s.pickPlaceGizmoTarget,
        };
      }
      const synced = getSyncedSelectedObstacle(
        s.pickPlaceObstacles,
        id,
        s.linkCylinderRadiusM,
      );
      return {
        selectedObstacleId: synced.selectedId,
        pickPlaceObstacle: synced.selected,
      };
    }),

  addObstacleCube: (patch) => {
    const s = get();
    const ee =
      s.ikEndEffector && s.components[s.ikEndEffector.componentId]
        ? s.ikEndEffector
        : getDefaultEndEffector(s.components, s.joints, s.transmissions);
    let armCylinders;
    if (ee) {
      const fk = computeForwardKinematics(s.components, s.joints, s.transmissions);
      armCylinders = extractArmCylinders(s.components, fk, ee, s.linkCylinderRadiusM).cylinders;
    }
    const created = createSmartObstacleCube({
      existing: s.pickPlaceObstacles,
      pickWorld: s.pickPointWorld,
      placeWorld: s.placePointWorld,
      linkCylinderRadiusM: s.linkCylinderRadiusM,
      armCylinders,
      patch,
      seed: ++obstaclePresetSeed,
    });
    const nextList = [...s.pickPlaceObstacles, created];
    set({
      pickPlaceObstacles: nextList,
      selectedObstacleId: created.id,
      pickPlaceObstacle: created,
      pickPlaceDirty: true,
      pickPlacePlaying: false,
      liveMotorRpm: createEmptyMotorRpm(),
      statusMessage: `Added ${created.name}.`,
    });
    if (get().motionTab === 'path' && get().pickPlacePlan !== null) {
      get().generatePickPlacePath();
    }
    return created;
  },

  generateObstaclePreset: (preset) => {
    const s = get();
    const ee =
      s.ikEndEffector && s.components[s.ikEndEffector.componentId]
        ? s.ikEndEffector
        : getDefaultEndEffector(s.components, s.joints, s.transmissions);
    let armCylinders;
    if (ee) {
      const fk = computeForwardKinematics(s.components, s.joints, s.transmissions);
      armCylinders = extractArmCylinders(s.components, fk, ee, s.linkCylinderRadiusM).cylinders;
    }
    const nextList = generateObstaclePresetCubes(preset, {
      pickWorld: s.pickPointWorld,
      placeWorld: s.placePointWorld,
      linkCylinderRadiusM: s.linkCylinderRadiusM,
      armCylinders,
      seed: ++obstaclePresetSeed,
    });
    const synced = getSyncedSelectedObstacle(
      nextList,
      nextList[0]?.id ?? null,
      s.linkCylinderRadiusM,
    );
    set({
      pickPlaceObstacles: nextList,
      selectedObstacleId: synced.selectedId,
      pickPlaceObstacle: synced.selected,
      pickPlaceDirty: true,
      pickPlacePlaying: false,
      liveMotorRpm: createEmptyMotorRpm(),
      statusMessage: `Generated ${preset.replace('_', ' ')} (${nextList.length} cubes).`,
    });
    if (get().motionTab === 'path') {
      get().generatePickPlacePath();
    }
  },

  updateObstacleCube: (id, patch, options) => {
    const s = get();
    const idx = s.pickPlaceObstacles.findIndex((o) => o.id === id);
    if (idx < 0) return;

    const nextRadius =
      patch.linkCylinderRadiusM !== undefined && Number.isFinite(patch.linkCylinderRadiusM)
        ? Math.max(
            MIN_LINK_CYLINDER_RADIUS_M,
            Math.min(MAX_LINK_CYLINDER_RADIUS_M, patch.linkCylinderRadiusM),
          )
        : s.linkCylinderRadiusM;
    const prevItem = s.pickPlaceObstacles[idx];
    const san = sanitizeObstacleCube({ ...patch, linkCylinderRadiusM: nextRadius }, prevItem);
    const updatedItem: ObstacleCubeItem = {
      ...san,
      id: prevItem.id,
      name: patch.name?.trim() || prevItem.name,
    };
    const nextList = syncObstaclesWithRadius(
      s.pickPlaceObstacles.map((o, i) => (i === idx ? updatedItem : o)),
      nextRadius,
    );
    const synced = getSyncedSelectedObstacle(
      nextList,
      s.selectedObstacleId ?? id,
      nextRadius,
    );
    const nextGizmo =
      !updatedItem.enabled &&
      s.selectedObstacleId === id &&
      (s.pickPlaceGizmoTarget === 'obstacle_move' ||
        s.pickPlaceGizmoTarget === 'obstacle_scale')
        ? 'none'
        : s.pickPlaceGizmoTarget;

    // Dynamic mid-playback reactive avoidance across ALL enabled cubes
    if (s.pickPlacePlaying && s.pickPlacePlan && s.pickPlacePlan.valid) {
      const ee =
        s.ikEndEffector && s.components[s.ikEndEffector.componentId]
          ? s.ikEndEffector
          : getDefaultEndEffector(s.components, s.joints, s.transmissions);
      if (ee) {
        const remCheck = isRemainingPlanClearOfObstacle(
          s.pickPlacePlan,
          s.pickPlaceTimeSec,
          s.components,
          s.joints,
          s.transmissions,
          ee,
          nextList,
        );
        if (remCheck.clear) {
          set({
            pickPlaceObstacles: nextList,
            selectedObstacleId: synced.selectedId,
            pickPlaceObstacle: synced.selected,
            linkCylinderRadiusM: nextRadius,
            pickPlaceGizmoTarget: nextGizmo,
          });
          return;
        }
        const curPhase = evaluatePickPlacePlan(s.pickPlacePlan, s.pickPlaceTimeSec).phase;
        const startAtPhase: 'approach_pick' | 'transit' | 'retreat_place' =
          curPhase === 'approach_pick' || curPhase === 'descend_pick' || curPhase === 'pick_dwell'
            ? 'approach_pick'
            : curPhase === 'place_dwell' || curPhase === 'retreat_place'
              ? 'retreat_place'
              : 'transit';
        const replan = planPickAndPlace({
          placements: s.components,
          joints: s.joints,
          transmissions: s.transmissions,
          endEffector: ee,
          pickWorld: s.pickPointWorld,
          placeWorld: s.placePointWorld,
          liftHeightM: s.pickPlaceLiftHeightM,
          dwellSec: s.pickPlaceDwellSec,
          returnToApproach: s.pickPlaceReturnToApproach,
          motionLimits: DEFAULT_MOTION_LIMITS,
          solverMode: s.ikSolverMode,
          pitchMode: s.ikPitchMode,
          targetPitchRad: (s.ikTargetPitchDeg * Math.PI) / 180,
          branchPreference: s.ikBranchPreference,
          preferredBranchKey: s.ikLastBranchKey,
          j4LockEnabled: s.j4OrientationLockEnabled,
          j4LockedAngleDeg: s.j4LockedAngleDeg,
          enforceSafePosture: s.safePostureEnabled,
          profileType: s.pickPlaceProfileType,
          motorMaxRpmLimits: s.motorMaxRpmLimits,
          jointAngleLimits: buildActiveJointAngleLimitsMap(s.pickPlaceJointAngleLimits),
          obstacles: nextList,
          floorSurfaceZM: s.floorSurfaceZM,
          linkCylinderRadiusM: nextRadius,
          startAtPhase,
        });
        set({
          pickPlaceObstacles: nextList,
          selectedObstacleId: synced.selectedId,
          pickPlaceObstacle: synced.selected,
          linkCylinderRadiusM: nextRadius,
          pickPlaceGizmoTarget: nextGizmo,
          pickPlacePlan: replan,
          pickPlaceDirty: false,
          pickPlaceTimeSec: 0,
          pickPlacePlaying: replan.valid,
          liveMotorRpm: replan.valid ? s.liveMotorRpm : createEmptyMotorRpm(),
        });
        return;
      }
    }

    set({
      pickPlaceObstacles: nextList,
      selectedObstacleId: synced.selectedId,
      pickPlaceObstacle: synced.selected,
      linkCylinderRadiusM: nextRadius,
      pickPlaceGizmoTarget: nextGizmo,
      pickPlaceDirty: true,
      pickPlacePlaying: false,
      liveMotorRpm: createEmptyMotorRpm(),
    });
    if ((options?.regenerate ?? true) && get().motionTab === 'path' && get().pickPlacePlan !== null) {
      get().generatePickPlacePath();
    }
  },

  removeObstacleCube: (id) => {
    const s = get();
    const nextList = s.pickPlaceObstacles.filter((o) => o.id !== id);
    const synced = getSyncedSelectedObstacle(
      nextList,
      s.selectedObstacleId === id ? null : s.selectedObstacleId,
      s.linkCylinderRadiusM,
    );
    const nextGizmo =
      nextList.length === 0 &&
      (s.pickPlaceGizmoTarget === 'obstacle_move' ||
        s.pickPlaceGizmoTarget === 'obstacle_scale')
        ? 'none'
        : s.pickPlaceGizmoTarget;
    set({
      pickPlaceObstacles: nextList,
      selectedObstacleId: synced.selectedId,
      pickPlaceObstacle: synced.selected,
      pickPlaceGizmoTarget: nextGizmo,
      pickPlaceDirty: true,
      pickPlacePlaying: false,
      liveMotorRpm: createEmptyMotorRpm(),
    });
    if (get().motionTab === 'path' && get().pickPlacePlan !== null) {
      get().generatePickPlacePath();
    }
  },

  clearAllObstacles: () => {
    set((s) => ({
      pickPlaceObstacles: [],
      selectedObstacleId: null,
      pickPlaceObstacle: getSyncedSelectedObstacle([], null, s.linkCylinderRadiusM).selected,
      pickPlaceGizmoTarget:
        s.pickPlaceGizmoTarget === 'obstacle_move' ||
        s.pickPlaceGizmoTarget === 'obstacle_scale'
          ? 'none'
          : s.pickPlaceGizmoTarget,
      pickPlaceDirty: true,
      pickPlacePlaying: false,
      liveMotorRpm: createEmptyMotorRpm(),
    }));
    if (get().motionTab === 'path' && get().pickPlacePlan !== null) {
      get().generatePickPlacePath();
    }
  },

  setLinkCylinderRadiusM: (radiusM, options) => {
    if (!Number.isFinite(radiusM)) return;
    const clamped = Math.max(
      MIN_LINK_CYLINDER_RADIUS_M,
      Math.min(MAX_LINK_CYLINDER_RADIUS_M, radiusM),
    );
    set((s) => {
      const nextList = syncObstaclesWithRadius(s.pickPlaceObstacles, clamped);
      const synced = getSyncedSelectedObstacle(nextList, s.selectedObstacleId, clamped);
      return {
        linkCylinderRadiusM: clamped,
        pickPlaceObstacles: nextList,
        selectedObstacleId: synced.selectedId,
        pickPlaceObstacle: synced.selected,
        pickPlaceDirty: true,
        pickPlacePlaying: false,
        liveMotorRpm: createEmptyMotorRpm(),
      };
    });
    if ((options?.regenerate ?? true) && get().motionTab === 'path' && get().pickPlacePlan !== null) {
      get().generatePickPlacePath();
    }
  },

  resetPickPlaceObstacle: () => {
    const def = createDefaultObstacleItem(DEFAULT_LINK_CYLINDER_RADIUS_M);
    set({
      pickPlaceObstacles: [def],
      selectedObstacleId: def.id,
      pickPlaceObstacle: def,
      linkCylinderRadiusM: DEFAULT_LINK_CYLINDER_RADIUS_M,
      pickPlaceDirty: true,
      pickPlacePlaying: false,
      liveMotorRpm: createEmptyMotorRpm(),
    });
    if (get().motionTab === 'path' && get().pickPlacePlan !== null) {
      get().generatePickPlacePath();
    }
  },

  toggleShowLinkCylinders: () => set((s) => ({ showLinkCylinders: !s.showLinkCylinders })),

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
      pickPlaceDirty: true,
      pickPlacePlaying: false,
      pickPlaceTimeSec: 0,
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
      pickPlaceDirty: true,
      pickPlacePlaying: false,
      pickPlaceTimeSec: 0,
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
