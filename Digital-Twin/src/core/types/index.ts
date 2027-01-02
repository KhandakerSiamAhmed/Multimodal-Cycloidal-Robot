export type Vec3 = [number, number, number];
export type Quat = [number, number, number, number]; // [x, y, z, w]

export interface LocalTransform {
  position: Vec3;
  rotation: Quat;
}

// Layer 1: Immutable CAD Asset (import only)
export interface CadNodeManifest {
  id: string; // Stable instance path from STEP tree
  name: string;
  partFile: string | null;
  parentId: string | null;
  importedMatrix: number[]; // 16-element column-major 4x4 matrix (metres, world frame)
}

export interface CadWorldAlignment {
  originReference: string;
  swToWorldRotation: string;
  bottomPlateBoundsMm: { min: Vec3; max: Vec3 };
  totalAssemblyBoundsMm: { min: Vec3; max: Vec3 };
}

export interface CadAssetManifest {
  assetId: string;
  revision: string;
  sourceUnits: 'mm' | 'm' | 'inch';
  sourceHashes: Record<string, string>;
  partInstanceCount?: number;
  uniquePartCount?: number;
  worldAlignment?: CadWorldAlignment;
  nodes: CadNodeManifest[];
}

export interface CadCatalogRevision {
  revision: string;
  path: string; // e.g. "/models/current_assembly/rev_A"
  partInstanceCount: number;
  convertedAt: string;
}

export interface CadCatalogAsset {
  assetId: string;
  name: string;
  revisions: CadCatalogRevision[];
}

export interface CadAssetCatalog {
  defaultAsset: { assetId: string; revision: string };
  assets: CadCatalogAsset[];
}

export type CadLoadStatus = 'idle' | 'loading' | 'loaded' | 'error';

export type ComponentSourceType = 'manifest' | 'duplicate' | 'imported_extra';

// Layer 2: Component Placement (editable in Assembly Editor)
export interface ComponentPlacement {
  id: string;
  name: string;
  parentId: string | null;
  assetNodeId: string | null;
  sourceType?: ComponentSourceType;
  sourceFileName?: string;
  localTransform: LocalTransform;
  importedTransform: LocalTransform;
  visible: boolean;
  locked: boolean;
}

// Layer 3: Mechanical Relationship
export type RelationshipType = 'fixed' | 'revolute';

export interface AssemblyRelationship {
  id: string;
  type: RelationshipType;
  parentComponentId: string;
  childComponentId: string;
  origin: LocalTransform; // Expressed in parent component frame
}

// Layer 4: Simulation Joint & Transmission
export type JointId = 'J1' | 'J2' | 'J3' | 'J4';
export type JointStatus = 'unconfigured' | 'provisional' | 'verified';

export interface TransmissionDef {
  id: string;
  name: string;
  ratio: number; // Positive reduction ratio R: θ_out = s * θ_motor / R + θ_0
  verified: boolean;
}

export interface JointLimits {
  min: number; // radians
  max: number; // radians
}

export interface JointDef {
  id: JointId;
  name: string;
  status: JointStatus;
  parentComponentId?: string;
  childComponentId?: string;
  additionalDrivenIds?: string[];
  origin?: LocalTransform; // In parent component frame
  axis?: Vec3; // Unit vector in parent frame
  limits?: JointLimits | null; // null or undefined = continuous rotation
  zeroOffset: number; // radians
  direction: 1 | -1;
  transmissionId?: string;
  motorAngleRad: number;
  motorVelocityRadPerSec: number;
}

export interface JointWorldAxis {
  jointId: JointId;
  originWorld: Vec3;
  axisWorld: Vec3;
  status: JointStatus;
}

export interface AppConfiguration {
  schemaVersion: 1;
  id: string;
  name: string;
  updatedAt: string;
  assets: Array<{ assetId: string; revision: string; sourceHashes?: Record<string, string> }>;
  placements: Record<string, ComponentPlacement>;
  relationships: Record<string, AssemblyRelationship>;
  joints: Record<JointId, JointDef>;
  transmissions: Record<string, TransmissionDef>;
}

export interface ConfigCompatibilityReport {
  compatible: boolean;
  revisionMismatches: Array<{ assetId: string; expected: string; actual: string | null }>;
  missingInManifest: string[];
  newInManifest: string[];
  customComponents: string[];
  modifiedSourceFiles: string[];
}

export type TransformMode = 'select' | 'translate' | 'rotate';
export type TransformSpace = 'local' | 'world';
export type CameraMode = 'perspective' | 'orthographic';
export type ViewPreset = 'iso' | 'top' | 'front' | 'right' | 'fit';

// Inverse Kinematics (pure solver types — AppConfiguration schemaVersion 1 unchanged)
export interface EndEffectorConfig {
  componentId: string;
  localOffset: Vec3; // metres, in the end-effector component's local frame
}

export type IkStatus =
  | 'reached'
  | 'unreachable'
  | 'limit_clamped'
  | 'singularity_blocked'
  | 'jump_blocked'
  | 'no_driving_joints'
  | 'invalid_end_effector';

export type SingularityKind =
  | 'none'
  | 'base_axis'
  | 'elbow_extension'
  | 'elbow_fold'
  | 'jacobian';

export type IkSolverMode = 'analytical' | 'numerical_dls';
export type IkSolverUsed =
  | 'analytical_2dof'
  | 'analytical_3dof'
  | 'analytical_4dof'
  | 'numerical_dls';
export type IkPitchMode = 'auto' | 'fixed';
export type IkBranchPreference = 'auto' | 0 | 1 | 2 | 3;

export interface Analytical2DofGeometry {
  joint1Id: JointId;
  joint2Id: JointId;
  effectiveRadiusM: number;
  lateralOffsetM: number;
  zMinWorldM: number;
  zMaxWorldM: number;
}

export interface Analytical3DofGeometry {
  jointIds: [JointId, JointId, JointId];
  link1LengthM: number;
  link2LengthM: number;
  lateralOffsetM: number;
  minReachM: number;
  maxReachM: number;
  zMinWorldM: number;
  zMaxWorldM: number;
}

export interface Analytical4DofGeometry {
  jointIds: [JointId, JointId, JointId, JointId];
  link1LengthM: number;
  link2LengthM: number;
  link3LengthM: number;
  lateralOffsetM: number;
  minReachM: number;
  maxReachM: number;
  zMinWorldM: number;
  zMaxWorldM: number;
}

export interface AnalyticalIkBranch {
  branchIndex: number;
  label: string;
  branchKey?: string;
  azimuthSide?: 'front' | 'back';
  elbowSign?: 1 | -1;
  elbowAngleRad?: number;
  outputAnglesRad: Partial<Record<JointId, number>>;
  motorAnglesRad: Partial<Record<JointId, number>>;
  achievedPositionWorld: Vec3;
  positionErrorM: number;
  withinLimits: boolean;
  clampedJointIds: JointId[];
  angularDistanceRad: number;
}

export interface IkSolveResult {
  status: IkStatus;
  reachable: boolean;
  activeJointIds: JointId[];
  solvedOutputAnglesRad: Partial<Record<JointId, number>>;
  solvedMotorAnglesRad: Partial<Record<JointId, number>>;
  achievedPositionWorld: Vec3;
  targetPositionWorld: Vec3;
  positionErrorM: number;
  iterations: number;
  clampedJointIds: JointId[];
  message: string;
  solverUsed?: IkSolverUsed;
  branches?: AnalyticalIkBranch[];
  selectedBranchIndex?: number;
  geometrySummary?: Analytical2DofGeometry;
  geometrySummary3Dof?: Analytical3DofGeometry;
  geometrySummary4Dof?: Analytical4DofGeometry;
  achievedToolPitchRad?: number;
  blocked?: boolean;
  warning?: string | null;
  singularityKind?: SingularityKind;
  minSigmaMPerRad?: number;
  pathType?: 'cartesian' | 'joint_space' | 'direct';
}

export type MotionPanelTab = 'fk' | 'ik' | 'path';

// Pick & Place Smooth Trajectory Types (pure solver types — AppConfiguration schemaVersion 1 unchanged)
export type PickPlacePhase =
  | 'approach_pick'
  | 'descend_pick'
  | 'pick_dwell'
  | 'lift_pick'
  | 'transit'
  | 'descend_place'
  | 'place_dwell'
  | 'retreat_place';

export type PickPlaceGizmoTarget =
  | 'none'
  | 'pick'
  | 'place'
  | 'tcp'
  | 'obstacle_move'
  | 'obstacle_scale';

export interface ObstacleCubeConfig {
  id?: string;
  name?: string;
  enabled: boolean;
  centerWorld: Vec3; // metres [x, y, z]
  sizeM: Vec3; // full side lengths [sx, sy, sz] in metres
  safetyRadiusM: number; // clearance radius from cube surface in metres
  linkCylinderRadiusM: number; // physical safety cylinder radius around each arm link in metres
}

export interface ObstacleCubeItem extends ObstacleCubeConfig {
  id: string;
  name: string;
}

export type ObstacleGeneratorPreset = 'random_3' | 'slalom' | 'gate' | 'wall';

export interface ArmLinkCylinder {
  part: string;
  a: Vec3;
  b: Vec3;
  radiusM: number;
}

export type ObstacleDetourStrategy =
  | 'none'
  | 'clear'
  | 'overtake_outer'
  | 'overtake_side'
  | 'overtake_over'
  | 'overtake_diag'
  | 'slalom_overtake'
  | 'astar_3d'
  | 'arch_over'
  | 'detour_outer'
  | 'detour_side'
  | 'potential_push'
  | 'rrt_connect'
  | 'joint_via';

export type MotionProfileType = 'scurve' | 'trapezoidal';

export type MotorRpmLimits = Record<JointId, number>;

export interface MotorRpmStats {
  minRpm: number; // minimum signed motor RPM across trajectory/session
  maxRpm: number; // maximum signed motor RPM across trajectory/session
  peakAbsRpm: number; // maximum |RPM|
}

export interface PathJointAngleLimit {
  enabled: boolean;
  minDeg: number; // lower output angle limit in degrees
  maxDeg: number; // upper output angle limit in degrees
}

export interface JointAngleStats {
  minDeg: number;
  maxDeg: number;
}

export interface JointAngleLimitPreview {
  jointId: JointId;
  bound: 'min' | 'max';
  angleDeg: number;
}

export interface JointAngleLimitSlot {
  id: string;
  name: string;
  updatedAt: string;
  limits: Record<JointId, PathJointAngleLimit>;
}

export interface JointAngleLimitSlotsFile {
  schemaVersion: 1;
  updatedAt: string;
  slots: JointAngleLimitSlot[];
}

export interface PickPlaceMotionLimits {
  maxOutputSpeedRadPerSec: number;
  maxOutputAccelRadPerSec2: number;
  maxOutputJerkRadPerSec3: number;
}

export interface PickPlacePhaseSegment {
  phase: PickPlacePhase;
  label: string;
  startTimeSec: number;
  endTimeSec: number;
  durationSec: number;
  isDwell: boolean;
  pathType: 'cartesian' | 'joint_space' | 'dwell';
  profileType: MotionProfileType;
  accelFraction?: number;
  motorWaypoints: Array<Partial<Record<JointId, number>>>;
  cumulativeArc: number[];
  totalArcRad: number;
  maxJointDeltaRad: number;
  jointSlopes?: Partial<Record<JointId, number[]>>;
}

export interface PickPlaceTcpSample {
  timeSec: number;
  position: Vec3;
  phase: PickPlacePhase;
}

export interface PickPlacePlan {
  valid: boolean;
  blocked: boolean;
  failedPhase: PickPlacePhase | null;
  warning: string | null;
  message: string;
  profileType: MotionProfileType;
  activeJointIds: JointId[];
  pickWorld: Vec3;
  placeWorld: Vec3;
  pickApproachWorld: Vec3;
  placeApproachWorld: Vec3;
  startMotorAnglesRad: Partial<Record<JointId, number>>;
  segments: PickPlacePhaseSegment[];
  totalDurationSec: number;
  totalTcpDistanceM: number;
  peakOutputSpeedRadPerSec: number;
  peakOutputAccelRadPerSec2: number;
  peakOutputJerkRadPerSec3: number;
  motorRpmStats: Record<JointId, MotorRpmStats>;
  jointAngleStats: Record<JointId, JointAngleStats>;
  tcpPathSamples: PickPlaceTcpSample[];
  minSigmaMPerRad: number;
  obstacleActive: boolean;
  obstacleDetourStrategy: ObstacleDetourStrategy;
  minObstacleClearanceM: number | null; // min(armDistanceToCubeSurface - safetyRadiusM), null if obstacle disabled
}

// Pure mathematical 3D safe workspace sphere & flat solid floor surface protection
export interface SafeWorkspaceSphere {
  centerWorld: Vec3; // shoulder center projected onto J1 yaw axis
  outerRadiusM: number; // safe outer 3D sphere radius (with elbow singularity margin)
  innerRadiusM: number; // safe inner 3D cavity radius (with elbow fold margin)
  baseCylinderRadiusM: number; // minimum XY radial distance from J1 yaw axis
  floorSurfaceZM: number; // flat solid surface world Z height (metres)
  minSafeTcpZM: number; // minimum safe Pick/Place TCP Z above solid surface
  maxSafeTcpZM: number; // maximum safe TCP Z on outer sphere
  j3MinZM: number; // minimum safe J3 elbow origin Z above solid surface
  j4MinZM: number; // minimum safe J4 wrist origin Z above solid surface
  tcpFloorClearanceM: number; // vertical clearance kept between TCP and solid surface
  maxGeometricReachM: number; // unmargined geometric reach (L1 + L2 + L3)
  dof: 2 | 3 | 4;
}

export type SafePointViolationKind =
  | 'none'
  | 'below_floor'
  | 'outside_outer_sphere'
  | 'inside_inner_sphere'
  | 'inside_base_cylinder'
  | 'kinematic_unreachable'
  | 'arm_below_floor'
  | 'singular';

export interface SafePointEvaluation {
  safe: boolean;
  violation: SafePointViolationKind;
  reason: string | null;
  distFromCenterM: number;
  radialXyM: number;
  zAboveFloorM: number;
  maxHorizontalRadiusAtZM: number;
  nearestSafePoint: Vec3;
}

export interface ArmFloorClearanceResult {
  clear: boolean;
  minClearanceM: number;
  worstPart: 'TCP' | 'J4' | 'J3' | 'J2';
  worstZM: number;
  minAllowedZM: number;
  floorSurfaceZM: number;
}
