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
