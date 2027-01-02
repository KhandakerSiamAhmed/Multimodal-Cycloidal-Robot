import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { TransformControls } from 'three/examples/jsm/controls/TransformControls.js';
import { RoomEnvironment } from 'three/examples/jsm/environments/RoomEnvironment.js';
import { applyPartMaterial } from './PartMaterials';
import {
  OBSTACLE_MAX_SIZE_M,
  OBSTACLE_MIN_SIZE_M,
} from '../core/trajectory/ObstacleAvoidance';
import type {
  ArmLinkCylinder,
  CameraMode,
  ComponentPlacement,
  JointWorldAxis,
  LocalTransform,
  ObstacleCubeConfig,
  ObstacleCubeItem,
  PickPlaceGizmoTarget,
  PickPlacePhase,
  PickPlaceTcpSample,
  TransformMode,
  TransformSpace,
  Vec3,
  ViewPreset,
} from '../core/types';

const DEFAULT_TARGET = new THREE.Vector3(0, 0, 0.12);
const DEFAULT_PERSP_POS = new THREE.Vector3(0.6, -0.6, 0.45);
const ORTHO_BASE_HALF_HEIGHT = 0.45;
const HIGHLIGHT_TINT = new THREE.Color(0x3b82f6);
const HIGHLIGHT_EMISSIVE = 0x1d4ed8;
const HIGHLIGHT_INTENSITY = 0.35;
const CLICK_MOVE_THRESHOLD_PX = 5;

function isHierarchyVisible(obj: THREE.Object3D): boolean {
  let curr: THREE.Object3D | null = obj;
  while (curr) {
    if (!curr.visible) return false;
    curr = curr.parent;
  }
  return true;
}

function readLocalTransform(obj: THREE.Object3D): LocalTransform {
  const q = obj.quaternion.clone().normalize();
  return {
    position: [obj.position.x, obj.position.y, obj.position.z],
    rotation: [q.x, q.y, q.z, q.w],
  };
}

export interface TransformCallbacks {
  onLive?: (nodeId: string, transform: LocalTransform) => void;
  onCommit?: (nodeId: string, transform: LocalTransform) => void;
}

export interface IkCallbacks {
  onTargetDrag?: (worldPos: Vec3) => void;
  onTargetCommit?: (worldPos: Vec3) => void;
}

export interface IkVisualsParams {
  visible: boolean;
  gizmoActive: boolean;
  tcpWorld: Vec3 | null;
  targetWorld: Vec3 | null;
  reachable: boolean | null;
  blocked?: boolean;
}

export interface PickPlaceCallbacks {
  clampPoint?: (kind: 'pick' | 'place', worldPos: Vec3) => Vec3;
  onPickDrag?: (worldPos: Vec3) => void;
  onPickCommit?: (worldPos: Vec3) => void;
  onPlaceDrag?: (worldPos: Vec3) => void;
  onPlaceCommit?: (worldPos: Vec3) => void;
}

export interface PickPlaceVisualsParams {
  visible: boolean;
  pickWorld: Vec3;
  placeWorld: Vec3;
  pickApproachWorld?: Vec3 | null;
  placeApproachWorld?: Vec3 | null;
  gizmoTarget: PickPlaceGizmoTarget;
  tcpPathSamples: PickPlaceTcpSample[];
  currentTimeSec: number;
  planValid: boolean | null;
  blocked: boolean;
}

export interface ObstacleCallbacks {
  onObstacleDrag?: (obstacleId: string, patch: Partial<ObstacleCubeConfig>) => void;
  onObstacleCommit?: (obstacleId: string, patch: Partial<ObstacleCubeConfig>) => void;
  onObstacleSelect?: (obstacleId: string) => void;
}

export interface ObstacleVisualsParams {
  visible: boolean;
  obstacles: ObstacleCubeItem[];
  selectedObstacleId: string | null;
  gizmoTarget: PickPlaceGizmoTarget;
  blocked: boolean;
}

interface ObstacleVisualEntry {
  id: string;
  transformNode: THREE.Group;
  cubeMesh: THREE.Mesh;
  cubeMat: THREE.MeshStandardMaterial;
  edgesLine: THREE.LineSegments;
  edgesMat: THREE.LineBasicMaterial;
  safetyShellGroup: THREE.Group;
  safetyMesh: THREE.Mesh;
  safetyMat: THREE.MeshBasicMaterial;
  contourMat: THREE.LineBasicMaterial;
  loopXY: THREE.LineLoop;
  loopXZ: THREE.LineLoop;
  loopYZ: THREE.LineLoop;
  footprintLine: THREE.LineLoop;
  shellKey: string;
  safetyRadiusM: number;
}

function buildRoundedBoxGeometry(sizeM: Vec3, radiusM: number): THREE.BufferGeometry {
  const hx = Math.max(sizeM[0] * 0.5, 0.001);
  const hy = Math.max(sizeM[1] * 0.5, 0.001);
  const hz = Math.max(sizeM[2] * 0.5, 0.001);
  const r = Math.max(radiusM, 0.0005);
  const geom = new THREE.BoxGeometry(
    (hx + r) * 2,
    (hy + r) * 2,
    (hz + r) * 2,
    8,
    8,
    8,
  );
  const pos = geom.getAttribute('position') as THREE.BufferAttribute;
  for (let i = 0; i < pos.count; i++) {
    const x = pos.getX(i);
    const y = pos.getY(i);
    const z = pos.getZ(i);
    const cx = Math.max(-hx, Math.min(hx, x));
    const cy = Math.max(-hy, Math.min(hy, y));
    const cz = Math.max(-hz, Math.min(hz, z));
    let dx = x - cx;
    let dy = y - cy;
    let dz = z - cz;
    const len = Math.hypot(dx, dy, dz);
    if (len > 1e-8) {
      dx /= len;
      dy /= len;
      dz /= len;
      pos.setXYZ(i, cx + dx * r, cy + dy * r, cz + dz * r);
    }
  }
  pos.needsUpdate = true;
  geom.computeVertexNormals();
  geom.computeBoundingSphere();
  return geom;
}

function buildRoundedRectLoop(
  halfA: number,
  halfB: number,
  radius: number,
  plane: 'xy' | 'xz' | 'yz',
  offsetZ = 0,
): THREE.BufferGeometry {
  const arcSteps = 8;
  const corners: Array<[number, number, number, number]> = [
    [halfA, halfB, 0, Math.PI * 0.5],
    [-halfA, halfB, Math.PI * 0.5, Math.PI],
    [-halfA, -halfB, Math.PI, Math.PI * 1.5],
    [halfA, -halfB, Math.PI * 1.5, Math.PI * 2],
  ];
  const pts: number[] = [];
  for (const [ca, cb, startAng, endAng] of corners) {
    for (let i = 0; i <= arcSteps; i++) {
      const ang = startAng + ((endAng - startAng) * i) / arcSteps;
      const a = ca + Math.cos(ang) * radius;
      const b = cb + Math.sin(ang) * radius;
      if (plane === 'xy') pts.push(a, b, offsetZ);
      else if (plane === 'xz') pts.push(a, 0, b);
      else pts.push(0, a, b);
    }
  }
  const geom = new THREE.BufferGeometry();
  geom.setAttribute('position', new THREE.BufferAttribute(new Float32Array(pts), 3));
  return geom;
}

function getPhaseColorHex(phase: PickPlacePhase): number {
  switch (phase) {
    case 'approach_pick':
    case 'retreat_place':
      return 0x38bdf8;
    case 'descend_pick':
    case 'lift_pick':
    case 'descend_place':
      return 0x22c55e;
    case 'transit':
      return 0xf59e0b;
    default:
      return 0x94a3b8;
  }
}

export class SceneManager {
  private readonly container: HTMLElement;
  private readonly renderer: THREE.WebGLRenderer;
  private readonly envRenderTarget: THREE.WebGLRenderTarget;
  private readonly scene: THREE.Scene;
  private readonly perspectiveCamera: THREE.PerspectiveCamera;
  private readonly orthoCamera: THREE.OrthographicCamera;
  private activeCamera: THREE.PerspectiveCamera | THREE.OrthographicCamera;
  private cameraMode: CameraMode = 'perspective';
  private readonly controls: OrbitControls;
  private readonly transformControls: TransformControls;
  private readonly transformHelper: THREE.Object3D;
  private readonly floorSurfaceGroup: THREE.Group;
  private floorSurfaceZM = -0.01;
  private readonly gridHelper: THREE.GridHelper;
  private readonly axesHelper: THREE.AxesHelper;
  private readonly assemblyRoot: THREE.Group;
  private readonly jointAxesGroup: THREE.Group;
  private readonly ikOverlayGroup: THREE.Group;
  private readonly tcpMarker: THREE.Group;
  private readonly ikTargetMarker: THREE.Group;
  private readonly ikTargetHaloMat: THREE.MeshBasicMaterial;
  private readonly ikErrorLine: THREE.Line;
  private readonly pickPlaceOverlayGroup: THREE.Group;
  private readonly pickMarker: THREE.Group;
  private readonly placeMarker: THREE.Group;
  private readonly pickDropLine: THREE.Line;
  private readonly placeDropLine: THREE.Line;
  private readonly pickApproachDot: THREE.Mesh;
  private readonly placeApproachDot: THREE.Mesh;
  private readonly pickPlacePathLine: THREE.Line;
  private readonly pickPlaceProgressLine: THREE.Line;
  private readonly obstacleOverlayGroup: THREE.Group;
  private readonly obstacleVisuals = new Map<string, ObstacleVisualEntry>();
  private readonly sharedUnitBoxGeom = new THREE.BoxGeometry(1, 1, 1);
  private readonly sharedUnitEdgesGeom = new THREE.EdgesGeometry(new THREE.BoxGeometry(1, 1, 1));
  private activeObstacleGizmoId: string | null = null;
  private readonly linkCylindersGroup: THREE.Group;
  private loadedSceneRoot: THREE.Object3D | null = null;
  private readonly resizeObserver: ResizeObserver;
  private readonly raycaster = new THREE.Raycaster();
  private readonly pointerNdc = new THREE.Vector2();
  private pointerDownPos: { x: number; y: number } | null = null;
  private pointerDownOnGizmo = false;
  private isGizmoDragging = false;
  private attachedNodeId: string | null = null;
  private selectedNodeId: string | null = null;
  private gizmoTargetKind:
    | 'component'
    | 'ik'
    | 'pick'
    | 'place'
    | 'obstacle_move'
    | 'obstacle_scale'
    | null = null;
  private nodeMap = new Map<string, THREE.Object3D>();
  private onSelectCallback: ((id: string | null) => void) | null = null;
  private transformCallbacks: TransformCallbacks = {};
  private ikCallbacks: IkCallbacks = {};
  private pickPlaceCallbacks: PickPlaceCallbacks = {};
  private obstacleCallbacks: ObstacleCallbacks = {};
  private originalEmissives = new Map<
    THREE.MeshStandardMaterial,
    { albedo: number; color: number; intensity: number }
  >();
  private rafId: number | null = null;
  private disposed = false;

  constructor(container: HTMLElement) {
    this.container = container;

    const width = Math.max(container.clientWidth, 1);
    const height = Math.max(container.clientHeight, 1);
    const aspect = width / height;

    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color('#131417');

    // World frame is Z-up (metres). Set camera.up BEFORE constructing OrbitControls.
    this.perspectiveCamera = new THREE.PerspectiveCamera(45, aspect, 0.005, 50);
    this.perspectiveCamera.up.set(0, 0, 1);
    this.perspectiveCamera.position.copy(DEFAULT_PERSP_POS);

    this.orthoCamera = new THREE.OrthographicCamera(
      -ORTHO_BASE_HALF_HEIGHT * aspect,
      ORTHO_BASE_HALF_HEIGHT * aspect,
      ORTHO_BASE_HALF_HEIGHT,
      -ORTHO_BASE_HALF_HEIGHT,
      0.005,
      50,
    );
    this.orthoCamera.up.set(0, 0, 1);
    this.orthoCamera.position.copy(DEFAULT_PERSP_POS);

    this.activeCamera = this.perspectiveCamera;

    this.renderer = new THREE.WebGLRenderer({ antialias: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.setSize(width, height);
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.0;
    container.appendChild(this.renderer.domElement);

    const pmremGenerator = new THREE.PMREMGenerator(this.renderer);
    this.envRenderTarget = pmremGenerator.fromScene(new RoomEnvironment(), 0.04);
    this.scene.environment = this.envRenderTarget.texture;
    this.scene.environmentIntensity = 0.55;
    pmremGenerator.dispose();

    this.controls = new OrbitControls(this.activeCamera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.08;
    this.controls.target.copy(DEFAULT_TARGET);
    this.controls.update();

    // TransformControls (Three.js r170+ requires adding getHelper() to the scene)
    this.transformControls = new TransformControls(this.activeCamera, this.renderer.domElement);
    this.transformControls.setSize(0.75);
    this.transformHelper = this.transformControls.getHelper();
    this.scene.add(this.transformHelper);

    this.transformControls.addEventListener('dragging-changed', (event) => {
      const dragging = Boolean(event.value);
      this.isGizmoDragging = dragging;
      this.controls.enabled = !dragging;
      if (!dragging) {
        if (this.gizmoTargetKind === 'ik') {
          const p = this.ikTargetMarker.position;
          this.ikCallbacks.onTargetCommit?.([p.x, p.y, p.z]);
        } else if (this.gizmoTargetKind === 'pick') {
          const rawPos: Vec3 = [
            this.pickMarker.position.x,
            this.pickMarker.position.y,
            this.pickMarker.position.z,
          ];
          const finalPos = this.pickPlaceCallbacks.clampPoint
            ? this.pickPlaceCallbacks.clampPoint('pick', rawPos)
            : rawPos;
          this.pickMarker.position.set(finalPos[0], finalPos[1], finalPos[2]);
          this.syncDropLine(this.pickDropLine, this.pickMarker.position);
          this.pickPlaceCallbacks.onPickCommit?.(finalPos);
        } else if (this.gizmoTargetKind === 'place') {
          const rawPos: Vec3 = [
            this.placeMarker.position.x,
            this.placeMarker.position.y,
            this.placeMarker.position.z,
          ];
          const finalPos = this.pickPlaceCallbacks.clampPoint
            ? this.pickPlaceCallbacks.clampPoint('place', rawPos)
            : rawPos;
          this.placeMarker.position.set(finalPos[0], finalPos[1], finalPos[2]);
          this.syncDropLine(this.placeDropLine, this.placeMarker.position);
          this.pickPlaceCallbacks.onPlaceCommit?.(finalPos);
        } else if (this.gizmoTargetKind === 'obstacle_move' && this.activeObstacleGizmoId) {
          const entry = this.obstacleVisuals.get(this.activeObstacleGizmoId);
          if (entry) {
            const p = entry.transformNode.position;
            this.syncObstacleEntryPosition(entry, p.x, p.y, p.z);
            this.obstacleCallbacks.onObstacleCommit?.(entry.id, {
              centerWorld: [p.x, p.y, p.z],
            });
          }
        } else if (this.gizmoTargetKind === 'obstacle_scale' && this.activeObstacleGizmoId) {
          const entry = this.obstacleVisuals.get(this.activeObstacleGizmoId);
          if (entry) {
            const sx = Math.max(
              OBSTACLE_MIN_SIZE_M,
              Math.min(OBSTACLE_MAX_SIZE_M, Math.abs(entry.transformNode.scale.x)),
            );
            const sy = Math.max(
              OBSTACLE_MIN_SIZE_M,
              Math.min(OBSTACLE_MAX_SIZE_M, Math.abs(entry.transformNode.scale.y)),
            );
            const sz = Math.max(
              OBSTACLE_MIN_SIZE_M,
              Math.min(OBSTACLE_MAX_SIZE_M, Math.abs(entry.transformNode.scale.z)),
            );
            entry.transformNode.scale.set(sx, sy, sz);
            this.rebuildObstacleEntryShell(entry, [sx, sy, sz], entry.safetyRadiusM);
            this.obstacleCallbacks.onObstacleCommit?.(entry.id, { sizeM: [sx, sy, sz] });
          }
        } else if (this.attachedNodeId && this.transformControls.object) {
          this.transformCallbacks.onCommit?.(
            this.attachedNodeId,
            readLocalTransform(this.transformControls.object),
          );
        }
      }
    });

    this.transformControls.addEventListener('objectChange', () => {
      if (!this.isGizmoDragging) return;
      if (this.gizmoTargetKind === 'ik') {
        const p = this.ikTargetMarker.position;
        this.ikCallbacks.onTargetDrag?.([p.x, p.y, p.z]);
      } else if (this.gizmoTargetKind === 'pick') {
        const rawPos: Vec3 = [
          this.pickMarker.position.x,
          this.pickMarker.position.y,
          this.pickMarker.position.z,
        ];
        const finalPos = this.pickPlaceCallbacks.clampPoint
          ? this.pickPlaceCallbacks.clampPoint('pick', rawPos)
          : rawPos;
        if (this.pickPlaceCallbacks.clampPoint) {
          this.pickMarker.position.set(finalPos[0], finalPos[1], finalPos[2]);
        }
        this.syncDropLine(this.pickDropLine, this.pickMarker.position);
        this.pickPlaceCallbacks.onPickDrag?.(finalPos);
      } else if (this.gizmoTargetKind === 'place') {
        const rawPos: Vec3 = [
          this.placeMarker.position.x,
          this.placeMarker.position.y,
          this.placeMarker.position.z,
        ];
        const finalPos = this.pickPlaceCallbacks.clampPoint
          ? this.pickPlaceCallbacks.clampPoint('place', rawPos)
          : rawPos;
        if (this.pickPlaceCallbacks.clampPoint) {
          this.placeMarker.position.set(finalPos[0], finalPos[1], finalPos[2]);
        }
        this.syncDropLine(this.placeDropLine, this.placeMarker.position);
        this.pickPlaceCallbacks.onPlaceDrag?.(finalPos);
      } else if (this.gizmoTargetKind === 'obstacle_move' && this.activeObstacleGizmoId) {
        const entry = this.obstacleVisuals.get(this.activeObstacleGizmoId);
        if (entry) {
          const p = entry.transformNode.position;
          this.syncObstacleEntryPosition(entry, p.x, p.y, p.z);
          this.obstacleCallbacks.onObstacleDrag?.(entry.id, {
            centerWorld: [p.x, p.y, p.z],
          });
        }
      } else if (this.gizmoTargetKind === 'obstacle_scale' && this.activeObstacleGizmoId) {
        const entry = this.obstacleVisuals.get(this.activeObstacleGizmoId);
        if (entry) {
          const sx = Math.max(
            OBSTACLE_MIN_SIZE_M,
            Math.min(OBSTACLE_MAX_SIZE_M, Math.abs(entry.transformNode.scale.x)),
          );
          const sy = Math.max(
            OBSTACLE_MIN_SIZE_M,
            Math.min(OBSTACLE_MAX_SIZE_M, Math.abs(entry.transformNode.scale.y)),
          );
          const sz = Math.max(
            OBSTACLE_MIN_SIZE_M,
            Math.min(OBSTACLE_MAX_SIZE_M, Math.abs(entry.transformNode.scale.z)),
          );
          entry.transformNode.scale.set(sx, sy, sz);
          this.rebuildObstacleEntryShell(entry, [sx, sy, sz], entry.safetyRadiusM);
          this.obstacleCallbacks.onObstacleDrag?.(entry.id, { sizeM: [sx, sy, sz] });
        }
      } else if (this.attachedNodeId && this.transformControls.object) {
        this.transformCallbacks.onLive?.(
          this.attachedNodeId,
          readLocalTransform(this.transformControls.object),
        );
      }
    });

    // Neutral studio lighting so white 3D-printed parts stay crisp white and metals gleam
    const hemiLight = new THREE.HemisphereLight(0xf1f4f8, 0x2a2d35, 0.5);
    hemiLight.position.set(0, 0, 2);
    this.scene.add(hemiLight);

    const keyLight = new THREE.DirectionalLight(0xffffff, 1.15);
    keyLight.position.set(1.5, -1.8, 2.2);
    this.scene.add(keyLight);

    const fillLight = new THREE.DirectionalLight(0xd8e0ea, 0.42);
    fillLight.position.set(-1.6, 1.4, 1.0);
    this.scene.add(fillLight);

    // Flat solid surface slab directly under the robot base (top face at floorSurfaceZM)
    const slabThickness = 0.018;
    this.floorSurfaceGroup = new THREE.Group();
    this.floorSurfaceGroup.name = 'SolidFloorSurface';
    this.floorSurfaceGroup.userData.isFloorSurface = true;
    const slabGeom = new THREE.BoxGeometry(1.4, 1.4, slabThickness);
    const slabMat = new THREE.MeshStandardMaterial({
      color: 0x1b1e24,
      roughness: 0.86,
      metalness: 0.08,
    });
    const slabMesh = new THREE.Mesh(slabGeom, slabMat);
    slabMesh.position.z = -slabThickness * 0.5;
    slabMesh.userData.isFloorSurface = true;
    this.floorSurfaceGroup.add(slabMesh);

    const rimGeom = new THREE.EdgesGeometry(slabGeom);
    const rimMat = new THREE.LineBasicMaterial({
      color: 0x333944,
      transparent: true,
      opacity: 0.75,
    });
    const rimLines = new THREE.LineSegments(rimGeom, rimMat);
    rimLines.position.z = -slabThickness * 0.5;
    rimLines.userData.isFloorSurface = true;
    this.floorSurfaceGroup.add(rimLines);
    this.floorSurfaceGroup.position.z = this.floorSurfaceZM;
    this.scene.add(this.floorSurfaceGroup);

    // 1.0 m x 1.0 m ground grid with 20 divisions -> 50 mm cells resting on top of the solid floor
    this.gridHelper = new THREE.GridHelper(1.0, 20, 0x30343d, 0x1d2026);
    this.gridHelper.rotation.x = Math.PI / 2;
    this.gridHelper.position.z = this.floorSurfaceZM + 0.0005;
    this.scene.add(this.gridHelper);

    // World origin axes (X red, Y green, Z blue = up)
    this.axesHelper = new THREE.AxesHelper(0.25);
    this.scene.add(this.axesHelper);

    // Container where CAD assemblies mount
    this.assemblyRoot = new THREE.Group();
    this.assemblyRoot.name = 'AssemblyRoot';
    this.scene.add(this.assemblyRoot);

    // Overlay group rendering live world-space joint axes (pivot + bidirectional arrow)
    this.jointAxesGroup = new THREE.Group();
    this.jointAxesGroup.name = 'JointAxesGroup';
    this.scene.add(this.jointAxesGroup);

    // Overlay group rendering IK TCP marker, draggable target marker, and error line
    this.ikOverlayGroup = new THREE.Group();
    this.ikOverlayGroup.name = 'IkOverlayGroup';
    this.ikOverlayGroup.visible = false;

    this.tcpMarker = new THREE.Group();
    this.tcpMarker.name = 'IkTcpMarker';
    const tcpMat = new THREE.MeshBasicMaterial({
      color: 0x22d3ee,
      depthTest: false,
      transparent: true,
      opacity: 0.95,
    });
    const tcpSphere = new THREE.Mesh(new THREE.SphereGeometry(0.0055, 16, 12), tcpMat);
    tcpSphere.renderOrder = 1000;
    this.tcpMarker.add(tcpSphere);
    const tcpCrossLen = 0.022;
    const crossGeom = new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(-tcpCrossLen, 0, 0),
      new THREE.Vector3(tcpCrossLen, 0, 0),
      new THREE.Vector3(0, -tcpCrossLen, 0),
      new THREE.Vector3(0, tcpCrossLen, 0),
      new THREE.Vector3(0, 0, -tcpCrossLen),
      new THREE.Vector3(0, 0, tcpCrossLen),
    ]);
    const crossMat = new THREE.LineBasicMaterial({
      color: 0x22d3ee,
      depthTest: false,
      transparent: true,
      opacity: 0.85,
    });
    const tcpCross = new THREE.LineSegments(crossGeom, crossMat);
    tcpCross.renderOrder = 1000;
    this.tcpMarker.add(tcpCross);
    this.ikOverlayGroup.add(this.tcpMarker);

    this.ikTargetMarker = new THREE.Group();
    this.ikTargetMarker.name = 'IkTargetMarker';
    const targetMat = new THREE.MeshBasicMaterial({
      color: 0xe879f9,
      depthTest: false,
      transparent: true,
      opacity: 0.92,
    });
    const targetSphere = new THREE.Mesh(new THREE.SphereGeometry(0.0075, 18, 14), targetMat);
    targetSphere.renderOrder = 1001;
    this.ikTargetMarker.add(targetSphere);
    const haloMat = new THREE.MeshBasicMaterial({
      color: 0xf5d0fe,
      depthTest: false,
      transparent: true,
      opacity: 0.8,
    });
    this.ikTargetHaloMat = haloMat;
    const halo = new THREE.Mesh(new THREE.TorusGeometry(0.015, 0.0016, 10, 28), haloMat);
    halo.renderOrder = 1001;
    this.ikTargetMarker.add(halo);
    this.ikOverlayGroup.add(this.ikTargetMarker);

    const errGeom = new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(),
      new THREE.Vector3(),
    ]);
    const errMat = new THREE.LineBasicMaterial({
      color: 0x56d364,
      depthTest: false,
      transparent: true,
      opacity: 0.9,
    });
    this.ikErrorLine = new THREE.Line(errGeom, errMat);
    this.ikErrorLine.renderOrder = 999;
    this.ikErrorLine.visible = false;
    this.ikOverlayGroup.add(this.ikErrorLine);

    this.scene.add(this.ikOverlayGroup);

    // Overlay group rendering Pick & Place markers, drop lines, approach corners, and smooth path curves
    this.pickPlaceOverlayGroup = new THREE.Group();
    this.pickPlaceOverlayGroup.name = 'PickPlaceOverlayGroup';
    this.pickPlaceOverlayGroup.visible = false;

    const makePointMarker = (name: string, colorHex: number): THREE.Group => {
      const grp = new THREE.Group();
      grp.name = name;
      const mat = new THREE.MeshBasicMaterial({
        color: colorHex,
        depthTest: false,
        transparent: true,
        opacity: 0.94,
      });
      const sphere = new THREE.Mesh(new THREE.SphereGeometry(0.008, 18, 14), mat);
      sphere.renderOrder = 1002;
      grp.add(sphere);
      const ringMat = new THREE.MeshBasicMaterial({
        color: colorHex,
        depthTest: false,
        transparent: true,
        opacity: 0.65,
      });
      const ring = new THREE.Mesh(new THREE.TorusGeometry(0.017, 0.0016, 10, 32), ringMat);
      ring.renderOrder = 1001;
      grp.add(ring);
      return grp;
    };

    this.pickMarker = makePointMarker('PickMarker', 0x22c55e);
    this.placeMarker = makePointMarker('PlaceMarker', 0xf59e0b);
    this.pickPlaceOverlayGroup.add(this.pickMarker);
    this.pickPlaceOverlayGroup.add(this.placeMarker);

    const makeDropLine = (colorHex: number): THREE.Line => {
      const g = new THREE.BufferGeometry().setFromPoints([
        new THREE.Vector3(),
        new THREE.Vector3(),
      ]);
      const m = new THREE.LineBasicMaterial({
        color: colorHex,
        transparent: true,
        opacity: 0.45,
      });
      const line = new THREE.Line(g, m);
      line.renderOrder = 997;
      return line;
    };

    this.pickDropLine = makeDropLine(0x22c55e);
    this.placeDropLine = makeDropLine(0xf59e0b);
    this.pickPlaceOverlayGroup.add(this.pickDropLine);
    this.pickPlaceOverlayGroup.add(this.placeDropLine);

    const makeCornerDot = (colorHex: number): THREE.Mesh => {
      const m = new THREE.MeshBasicMaterial({
        color: colorHex,
        depthTest: false,
        transparent: true,
        opacity: 0.78,
      });
      const mesh = new THREE.Mesh(new THREE.SphereGeometry(0.0038, 12, 10), m);
      mesh.renderOrder = 999;
      mesh.visible = false;
      return mesh;
    };

    this.pickApproachDot = makeCornerDot(0x22c55e);
    this.placeApproachDot = makeCornerDot(0xf59e0b);
    this.pickPlaceOverlayGroup.add(this.pickApproachDot);
    this.pickPlaceOverlayGroup.add(this.placeApproachDot);

    const pathLineMat = new THREE.LineBasicMaterial({
      vertexColors: true,
      depthTest: false,
      transparent: true,
      opacity: 0.85,
    });
    this.pickPlacePathLine = new THREE.Line(new THREE.BufferGeometry(), pathLineMat);
    this.pickPlacePathLine.renderOrder = 998;
    this.pickPlacePathLine.visible = false;
    this.pickPlaceOverlayGroup.add(this.pickPlacePathLine);

    const progressMat = new THREE.LineBasicMaterial({
      color: 0xe0f2fe,
      depthTest: false,
      transparent: true,
      opacity: 0.98,
    });
    this.pickPlaceProgressLine = new THREE.Line(new THREE.BufferGeometry(), progressMat);
    this.pickPlaceProgressLine.renderOrder = 1000;
    this.pickPlaceProgressLine.visible = false;
    this.pickPlaceOverlayGroup.add(this.pickPlaceProgressLine);

    this.scene.add(this.pickPlaceOverlayGroup);

    // Overlay group managing any number of movable/scalable obstacle cubes + sibling rounded shells
    this.obstacleOverlayGroup = new THREE.Group();
    this.obstacleOverlayGroup.name = 'ObstacleOverlayGroup';
    this.obstacleOverlayGroup.visible = false;
    this.scene.add(this.obstacleOverlayGroup);

    // Overlay group rendering translucent safety cylinders wrapping each arm link
    this.linkCylindersGroup = new THREE.Group();
    this.linkCylindersGroup.name = 'LinkSafetyCylindersGroup';
    this.linkCylindersGroup.visible = false;
    this.scene.add(this.linkCylindersGroup);

    this.renderer.domElement.addEventListener('pointerdown', this.handlePointerDown);
    this.renderer.domElement.addEventListener('pointerup', this.handlePointerUp);

    this.resizeObserver = new ResizeObserver(() => this.handleResize());
    this.resizeObserver.observe(this.container);

    this.animate();
  }

  setOnSelect(cb: ((id: string | null) => void) | null): void {
    this.onSelectCallback = cb;
  }

  setTransformCallbacks(callbacks: TransformCallbacks): void {
    this.transformCallbacks = callbacks;
  }

  setIkCallbacks(callbacks: IkCallbacks): void {
    this.ikCallbacks = callbacks;
  }

  setPickPlaceCallbacks(callbacks: PickPlaceCallbacks): void {
    this.pickPlaceCallbacks = callbacks;
  }

  private clearLinkCylinders(): void {
    this.linkCylindersGroup.traverse((obj) => {
      if (obj instanceof THREE.Mesh) {
        obj.geometry?.dispose();
        const mats = Array.isArray(obj.material) ? obj.material : [obj.material];
        for (const m of mats) m?.dispose();
      }
    });
    while (this.linkCylindersGroup.children.length > 0) {
      this.linkCylindersGroup.remove(this.linkCylindersGroup.children[0]);
    }
  }

  setLinkCylinderVisuals(
    cylinders: Array<ArmLinkCylinder & { clear: boolean }>,
    visible: boolean,
  ): void {
    this.clearLinkCylinders();
    this.linkCylindersGroup.visible = visible && cylinders.length > 0;
    if (!this.linkCylindersGroup.visible) return;

    const up = new THREE.Vector3(0, 1, 0);
    for (const cyl of cylinders) {
      const a = new THREE.Vector3(cyl.a[0], cyl.a[1], cyl.a[2]);
      const b = new THREE.Vector3(cyl.b[0], cyl.b[1], cyl.b[2]);
      const delta = b.clone().sub(a);
      const len = delta.length();
      if (len < 1e-4) continue;
      const mid = a.clone().addScaledVector(delta, 0.5);
      const dir = delta.normalize();
      const colorHex = cyl.clear ? 0x22d3ee : 0xef4444;

      const group = new THREE.Group();
      group.position.copy(mid);
      group.quaternion.setFromUnitVectors(up, dir);

      const shellMat = new THREE.MeshBasicMaterial({
        color: colorHex,
        transparent: true,
        opacity: cyl.clear ? 0.14 : 0.26,
        depthWrite: false,
      });
      const capMesh = new THREE.Mesh(
        new THREE.CapsuleGeometry(cyl.radiusM, Math.max(len, 0.001), 6, 16),
        shellMat,
      );
      capMesh.renderOrder = 990;
      group.add(capMesh);

      const ringMat = new THREE.MeshBasicMaterial({
        color: colorHex,
        transparent: true,
        opacity: cyl.clear ? 0.45 : 0.72,
        depthWrite: false,
      });
      const ringGeom = new THREE.TorusGeometry(cyl.radiusM, 0.0009, 6, 24);
      const ringTop = new THREE.Mesh(ringGeom, ringMat);
      ringTop.rotation.x = Math.PI / 2;
      ringTop.position.y = len * 0.5;
      ringTop.renderOrder = 991;
      const ringBot = new THREE.Mesh(ringGeom.clone(), ringMat.clone());
      ringBot.rotation.x = Math.PI / 2;
      ringBot.position.y = -len * 0.5;
      ringBot.renderOrder = 991;
      group.add(ringTop, ringBot);

      this.linkCylindersGroup.add(group);
    }
  }

  setObstacleCallbacks(callbacks: ObstacleCallbacks): void {
    this.obstacleCallbacks = callbacks;
  }

  private createObstacleEntry(id: string): ObstacleVisualEntry {
    const transformNode = new THREE.Group();
    transformNode.name = `ObstacleCubeNode_${id}`;

    const cubeMat = new THREE.MeshStandardMaterial({
      color: 0xef4444,
      roughness: 0.45,
      metalness: 0.15,
      transparent: true,
      opacity: 0.58,
    });
    const cubeMesh = new THREE.Mesh(this.sharedUnitBoxGeom, cubeMat);
    cubeMesh.renderOrder = 994;
    cubeMesh.userData.obstacleId = id;
    transformNode.add(cubeMesh);

    const edgesMat = new THREE.LineBasicMaterial({
      color: 0xfca5a5,
      transparent: true,
      opacity: 0.95,
    });
    const edgesLine = new THREE.LineSegments(this.sharedUnitEdgesGeom, edgesMat);
    edgesLine.renderOrder = 995;
    transformNode.add(edgesLine);
    this.obstacleOverlayGroup.add(transformNode);

    // Sibling safety shell so TransformControls scale never distorts Euclidean safety radius
    const safetyShellGroup = new THREE.Group();
    safetyShellGroup.name = `ObstacleSafetyShell_${id}`;
    const safetyMat = new THREE.MeshBasicMaterial({
      color: 0xf97316,
      transparent: true,
      opacity: 0.13,
      depthWrite: false,
      side: THREE.FrontSide,
    });
    const safetyMesh = new THREE.Mesh(new THREE.BufferGeometry(), safetyMat);
    safetyMesh.renderOrder = 992;
    safetyShellGroup.add(safetyMesh);

    const contourMat = new THREE.LineBasicMaterial({
      color: 0xfb923c,
      transparent: true,
      opacity: 0.52,
      depthWrite: false,
    });
    const loopXY = new THREE.LineLoop(new THREE.BufferGeometry(), contourMat);
    const loopXZ = new THREE.LineLoop(new THREE.BufferGeometry(), contourMat);
    const loopYZ = new THREE.LineLoop(new THREE.BufferGeometry(), contourMat);
    loopXY.renderOrder = 993;
    loopXZ.renderOrder = 993;
    loopYZ.renderOrder = 993;
    safetyShellGroup.add(loopXY, loopXZ, loopYZ);
    this.obstacleOverlayGroup.add(safetyShellGroup);

    const footprintLine = new THREE.LineLoop(new THREE.BufferGeometry(), contourMat);
    footprintLine.renderOrder = 991;
    this.obstacleOverlayGroup.add(footprintLine);

    return {
      id,
      transformNode,
      cubeMesh,
      cubeMat,
      edgesLine,
      edgesMat,
      safetyShellGroup,
      safetyMesh,
      safetyMat,
      contourMat,
      loopXY,
      loopXZ,
      loopYZ,
      footprintLine,
      shellKey: '',
      safetyRadiusM: 0.035,
    };
  }

  private disposeObstacleEntry(entry: ObstacleVisualEntry): void {
    if (this.transformControls.object === entry.transformNode) {
      this.transformControls.detach();
      this.gizmoTargetKind = null;
      this.activeObstacleGizmoId = null;
    }
    this.obstacleOverlayGroup.remove(
      entry.transformNode,
      entry.safetyShellGroup,
      entry.footprintLine,
    );
    entry.cubeMat.dispose();
    entry.edgesMat.dispose();
    entry.safetyMesh.geometry.dispose();
    entry.safetyMat.dispose();
    entry.contourMat.dispose();
    entry.loopXY.geometry.dispose();
    entry.loopXZ.geometry.dispose();
    entry.loopYZ.geometry.dispose();
    entry.footprintLine.geometry.dispose();
  }

  private syncDropLine(line: THREE.Line, markerPos: THREE.Vector3): void {
    const attr = line.geometry.getAttribute('position') as THREE.BufferAttribute;
    attr.setXYZ(0, markerPos.x, markerPos.y, this.floorSurfaceZM);
    attr.setXYZ(1, markerPos.x, markerPos.y, markerPos.z);
    attr.needsUpdate = true;
    line.geometry.computeBoundingSphere();
  }

  setFloorSurfaceZ(zM: number): void {
    if (!Number.isFinite(zM)) return;
    this.floorSurfaceZM = zM;
    this.floorSurfaceGroup.position.z = zM;
    this.gridHelper.position.z = zM + 0.0005;
    for (const entry of this.obstacleVisuals.values()) {
      entry.footprintLine.position.z = zM + 0.001;
    }
    this.syncDropLine(this.pickDropLine, this.pickMarker.position);
    this.syncDropLine(this.placeDropLine, this.placeMarker.position);
  }

  private syncObstacleEntryPosition(
    entry: ObstacleVisualEntry,
    x: number,
    y: number,
    z: number,
  ): void {
    entry.safetyShellGroup.position.set(x, y, z);
    entry.footprintLine.position.set(x, y, this.floorSurfaceZM + 0.001);
  }

  private rebuildObstacleEntryShell(
    entry: ObstacleVisualEntry,
    sizeM: Vec3,
    radiusM: number,
  ): void {
    const key = `${sizeM[0].toFixed(4)}|${sizeM[1].toFixed(4)}|${sizeM[2].toFixed(4)}|${radiusM.toFixed(4)}`;
    if (key === entry.shellKey) return;
    entry.shellKey = key;

    const prevShell = entry.safetyMesh.geometry;
    entry.safetyMesh.geometry = buildRoundedBoxGeometry(sizeM, radiusM);
    prevShell.dispose();

    const hx = Math.max(sizeM[0] * 0.5, 0.001);
    const hy = Math.max(sizeM[1] * 0.5, 0.001);
    const hz = Math.max(sizeM[2] * 0.5, 0.001);

    const prevXY = entry.loopXY.geometry;
    entry.loopXY.geometry = buildRoundedRectLoop(hx, hy, radiusM, 'xy', 0);
    prevXY.dispose();

    const prevXZ = entry.loopXZ.geometry;
    entry.loopXZ.geometry = buildRoundedRectLoop(hx, hz, radiusM, 'xz');
    prevXZ.dispose();

    const prevYZ = entry.loopYZ.geometry;
    entry.loopYZ.geometry = buildRoundedRectLoop(hy, hz, radiusM, 'yz');
    prevYZ.dispose();

    const prevFoot = entry.footprintLine.geometry;
    entry.footprintLine.geometry = buildRoundedRectLoop(hx, hy, radiusM, 'xy', 0);
    prevFoot.dispose();
  }

  setObstacleVisuals(params: ObstacleVisualsParams): void {
    const { visible, obstacles, selectedObstacleId, gizmoTarget, blocked } = params;
    const enabledList = visible ? obstacles.filter((o) => o.enabled) : [];
    this.obstacleOverlayGroup.visible = visible && enabledList.length > 0;

    // Remove deleted cubes
    const activeIds = new Set(obstacles.map((o) => o.id));
    for (const [id, entry] of Array.from(this.obstacleVisuals.entries())) {
      if (!activeIds.has(id)) {
        this.disposeObstacleEntry(entry);
        this.obstacleVisuals.delete(id);
      }
    }

    // Create/update each cube
    for (const obs of obstacles) {
      let entry = this.obstacleVisuals.get(obs.id);
      if (!entry) {
        entry = this.createObstacleEntry(obs.id);
        this.obstacleVisuals.set(obs.id, entry);
      }
      entry.safetyRadiusM = obs.safetyRadiusM;
      const showThis = visible && obs.enabled;
      entry.transformNode.visible = showThis;
      entry.safetyShellGroup.visible = showThis;
      entry.footprintLine.visible = showThis;
      if (!showThis) continue;

      const isDraggingThis =
        this.isGizmoDragging &&
        this.activeObstacleGizmoId === obs.id &&
        (this.gizmoTargetKind === 'obstacle_move' ||
          this.gizmoTargetKind === 'obstacle_scale');
      if (!isDraggingThis) {
        entry.transformNode.position.set(
          obs.centerWorld[0],
          obs.centerWorld[1],
          obs.centerWorld[2],
        );
        entry.transformNode.scale.set(obs.sizeM[0], obs.sizeM[1], obs.sizeM[2]);
        this.syncObstacleEntryPosition(
          entry,
          obs.centerWorld[0],
          obs.centerWorld[1],
          obs.centerWorld[2],
        );
        this.rebuildObstacleEntryShell(entry, obs.sizeM, obs.safetyRadiusM);
      }

      const isSelected = obs.id === selectedObstacleId;
      if (blocked) {
        entry.safetyMat.color.setHex(0xef4444);
        entry.safetyMat.opacity = isSelected ? 0.24 : 0.16;
        entry.contourMat.color.setHex(0xf87171);
        entry.edgesMat.color.setHex(isSelected ? 0xfef08a : 0xfecaca);
      } else {
        entry.safetyMat.color.setHex(0xf97316);
        entry.safetyMat.opacity = isSelected ? 0.16 : 0.1;
        entry.contourMat.color.setHex(isSelected ? 0xfb923c : 0xea580c);
        entry.edgesMat.color.setHex(isSelected ? 0xfef08a : 0xfca5a5);
      }
    }

    const selEntry = selectedObstacleId ? this.obstacleVisuals.get(selectedObstacleId) : undefined;
    if (
      visible &&
      selEntry &&
      selEntry.transformNode.visible &&
      gizmoTarget === 'obstacle_move'
    ) {
      this.transformControls.setMode('translate');
      this.transformControls.setSpace('world');
      if (this.transformControls.object !== selEntry.transformNode) {
        this.transformControls.attach(selEntry.transformNode);
      }
      this.gizmoTargetKind = 'obstacle_move';
      this.activeObstacleGizmoId = selEntry.id;
      this.attachedNodeId = null;
    } else if (
      visible &&
      selEntry &&
      selEntry.transformNode.visible &&
      gizmoTarget === 'obstacle_scale'
    ) {
      this.transformControls.setMode('scale');
      this.transformControls.setSpace('local');
      if (this.transformControls.object !== selEntry.transformNode) {
        this.transformControls.attach(selEntry.transformNode);
      }
      this.gizmoTargetKind = 'obstacle_scale';
      this.activeObstacleGizmoId = selEntry.id;
      this.attachedNodeId = null;
    } else if (
      this.gizmoTargetKind === 'obstacle_move' ||
      this.gizmoTargetKind === 'obstacle_scale'
    ) {
      this.transformControls.detach();
      this.gizmoTargetKind = null;
      this.activeObstacleGizmoId = null;
    }
  }

  setPickPlaceVisuals(params: PickPlaceVisualsParams): void {
    const {
      visible,
      pickWorld,
      placeWorld,
      pickApproachWorld,
      placeApproachWorld,
      gizmoTarget,
      tcpPathSamples,
      currentTimeSec,
      blocked,
    } = params;

    this.pickPlaceOverlayGroup.visible = visible;

    if (visible) {
      if (!(this.isGizmoDragging && this.gizmoTargetKind === 'pick')) {
        this.pickMarker.position.set(pickWorld[0], pickWorld[1], pickWorld[2]);
      }
      if (!(this.isGizmoDragging && this.gizmoTargetKind === 'place')) {
        this.placeMarker.position.set(placeWorld[0], placeWorld[1], placeWorld[2]);
      }

      this.syncDropLine(this.pickDropLine, this.pickMarker.position);
      this.syncDropLine(this.placeDropLine, this.placeMarker.position);

      if (pickApproachWorld) {
        this.pickApproachDot.visible = true;
        this.pickApproachDot.position.set(
          pickApproachWorld[0],
          pickApproachWorld[1],
          pickApproachWorld[2],
        );
      } else {
        this.pickApproachDot.visible = false;
      }

      if (placeApproachWorld) {
        this.placeApproachDot.visible = true;
        this.placeApproachDot.position.set(
          placeApproachWorld[0],
          placeApproachWorld[1],
          placeApproachWorld[2],
        );
      } else {
        this.placeApproachDot.visible = false;
      }

      // Rebuild full vertex-colored path line
      if (tcpPathSamples.length >= 2) {
        const positions = new Float32Array(tcpPathSamples.length * 3);
        const colors = new Float32Array(tcpPathSamples.length * 3);
        const tmpColor = new THREE.Color();
        for (let i = 0; i < tcpPathSamples.length; i++) {
          const s = tcpPathSamples[i];
          positions[i * 3] = s.position[0];
          positions[i * 3 + 1] = s.position[1];
          positions[i * 3 + 2] = s.position[2];
          tmpColor.setHex(blocked ? 0xef4444 : getPhaseColorHex(s.phase));
          colors[i * 3] = tmpColor.r;
          colors[i * 3 + 1] = tmpColor.g;
          colors[i * 3 + 2] = tmpColor.b;
        }
        const prevGeom = this.pickPlacePathLine.geometry;
        const nextGeom = new THREE.BufferGeometry();
        nextGeom.setAttribute('position', new THREE.BufferAttribute(positions, 3));
        nextGeom.setAttribute('color', new THREE.BufferAttribute(colors, 3));
        this.pickPlacePathLine.geometry = nextGeom;
        prevGeom.dispose();
        this.pickPlacePathLine.visible = true;

        // Rebuild elapsed progress highlight up to currentTimeSec
        const progPoints: number[] = [];
        for (let i = 0; i < tcpPathSamples.length; i++) {
          const s = tcpPathSamples[i];
          if (s.timeSec <= currentTimeSec + 1e-6) {
            progPoints.push(s.position[0], s.position[1], s.position[2]);
          } else {
            break;
          }
        }
        if (progPoints.length >= 6) {
          const prevProg = this.pickPlaceProgressLine.geometry;
          const nextProg = new THREE.BufferGeometry();
          nextProg.setAttribute(
            'position',
            new THREE.BufferAttribute(new Float32Array(progPoints), 3),
          );
          this.pickPlaceProgressLine.geometry = nextProg;
          prevProg.dispose();
          this.pickPlaceProgressLine.visible = true;
        } else {
          this.pickPlaceProgressLine.visible = false;
        }
      } else {
        this.pickPlacePathLine.visible = false;
        this.pickPlaceProgressLine.visible = false;
      }
    } else {
      this.pickPlacePathLine.visible = false;
      this.pickPlaceProgressLine.visible = false;
      this.pickApproachDot.visible = false;
      this.placeApproachDot.visible = false;
    }

    if (visible && gizmoTarget === 'pick') {
      this.transformControls.setMode('translate');
      this.transformControls.setSpace('world');
      if (this.transformControls.object !== this.pickMarker) {
        this.transformControls.attach(this.pickMarker);
      }
      this.gizmoTargetKind = 'pick';
      this.attachedNodeId = null;
    } else if (visible && gizmoTarget === 'place') {
      this.transformControls.setMode('translate');
      this.transformControls.setSpace('world');
      if (this.transformControls.object !== this.placeMarker) {
        this.transformControls.attach(this.placeMarker);
      }
      this.gizmoTargetKind = 'place';
      this.attachedNodeId = null;
    } else if (this.gizmoTargetKind === 'pick' || this.gizmoTargetKind === 'place') {
      this.transformControls.detach();
      this.gizmoTargetKind = null;
    }
  }

  setIkVisuals(params: IkVisualsParams): void {
    const { visible, gizmoActive, tcpWorld, targetWorld, reachable, blocked = false } = params;
    this.ikOverlayGroup.visible = visible;
    this.ikTargetHaloMat.color.setHex(blocked ? 0xf87171 : 0xf5d0fe);

    if (visible && tcpWorld) {
      this.tcpMarker.visible = true;
      this.tcpMarker.position.set(tcpWorld[0], tcpWorld[1], tcpWorld[2]);
    } else {
      this.tcpMarker.visible = false;
    }

    if (visible && targetWorld) {
      this.ikTargetMarker.visible = true;
      if (!(this.isGizmoDragging && this.gizmoTargetKind === 'ik')) {
        this.ikTargetMarker.position.set(targetWorld[0], targetWorld[1], targetWorld[2]);
      }
    } else {
      this.ikTargetMarker.visible = false;
    }

    if (visible && tcpWorld && targetWorld) {
      const dist = Math.hypot(
        targetWorld[0] - tcpWorld[0],
        targetWorld[1] - tcpWorld[1],
        targetWorld[2] - tcpWorld[2],
      );
      if (dist > 0.001) {
        this.ikErrorLine.visible = true;
        const posAttr = this.ikErrorLine.geometry.getAttribute(
          'position',
        ) as THREE.BufferAttribute;
        posAttr.setXYZ(0, tcpWorld[0], tcpWorld[1], tcpWorld[2]);
        posAttr.setXYZ(1, targetWorld[0], targetWorld[1], targetWorld[2]);
        posAttr.needsUpdate = true;
        this.ikErrorLine.geometry.computeBoundingSphere();
        const mat = this.ikErrorLine.material as THREE.LineBasicMaterial;
        mat.color.setHex(blocked ? 0xef4444 : reachable === false ? 0xf59e0b : 0x56d364);
      } else {
        this.ikErrorLine.visible = false;
      }
    } else {
      this.ikErrorLine.visible = false;
    }

    if (gizmoActive && targetWorld) {
      this.transformControls.setMode('translate');
      this.transformControls.setSpace('world');
      if (this.transformControls.object !== this.ikTargetMarker) {
        this.transformControls.attach(this.ikTargetMarker);
      }
      this.gizmoTargetKind = 'ik';
      this.attachedNodeId = null;
    } else if (!gizmoActive && this.gizmoTargetKind === 'ik') {
      this.transformControls.detach();
      this.gizmoTargetKind = null;
    }
  }

  setTransformGizmo(
    mode: TransformMode,
    space: TransformSpace,
    selectedId: string | null,
    canEdit: boolean,
  ): void {
    if (
      this.gizmoTargetKind === 'ik' ||
      this.gizmoTargetKind === 'pick' ||
      this.gizmoTargetKind === 'place' ||
      this.gizmoTargetKind === 'obstacle_move' ||
      this.gizmoTargetKind === 'obstacle_scale'
    ) {
      return;
    }
    if (mode === 'select' || !selectedId || !canEdit) {
      this.transformControls.detach();
      this.attachedNodeId = null;
      this.gizmoTargetKind = null;
      return;
    }
    const target = this.nodeMap.get(selectedId);
    if (!target || !isHierarchyVisible(target)) {
      this.transformControls.detach();
      this.attachedNodeId = null;
      this.gizmoTargetKind = null;
      return;
    }
    this.transformControls.setMode(mode);
    this.transformControls.setSpace(space);
    if (this.transformControls.object !== target) {
      this.transformControls.attach(target);
    }
    this.attachedNodeId = selectedId;
    this.gizmoTargetKind = 'component';
  }

  mountAssembly(sceneRoot: THREE.Object3D, nodeMap: Map<string, THREE.Object3D>): void {
    if (this.gizmoTargetKind !== 'ik') {
      this.transformControls.detach();
      this.gizmoTargetKind = null;
    }
    this.attachedNodeId = null;
    this.selectedNodeId = null;
    this.clearHighlights();
    this.clearAssembly();

    this.loadedSceneRoot = sceneRoot;
    this.nodeMap = nodeMap;

    // Assign nodeId tags and apply realistic PBR materials per CAD component
    for (const [nodeId, obj] of nodeMap) {
      const hasDirectMesh =
        obj instanceof THREE.Mesh || obj.children.some((c) => c instanceof THREE.Mesh);
      if (!hasDirectMesh) continue;
      const tagAndStyle = (mesh: THREE.Mesh) => {
        mesh.userData.nodeId = nodeId;
        applyPartMaterial(mesh, nodeId);
      };
      if (obj instanceof THREE.Mesh) {
        tagAndStyle(obj);
      } else {
        for (const child of obj.children) {
          if (child instanceof THREE.Mesh) tagAndStyle(child);
        }
      }
    }

    this.assemblyRoot.add(sceneRoot);
    this.fitToAssembly();
  }

  syncFromPlacements(
    placements: Record<string, ComponentPlacement>,
    effectiveOverrides?: Record<string, LocalTransform>,
  ): void {
    if (!this.loadedSceneRoot) return;

    // Detach gizmo if its target was removed or locked/hidden
    if (this.attachedNodeId) {
      const ap = placements[this.attachedNodeId];
      if (!ap || ap.locked || !ap.visible) {
        this.transformControls.detach();
        this.attachedNodeId = null;
      }
    }

    // 1. Remove deleted nodes from Three.js scene
    const toRemove: string[] = [];
    for (const nodeId of this.nodeMap.keys()) {
      if (!placements[nodeId]) toRemove.push(nodeId);
    }
    for (const nodeId of toRemove) {
      const obj = this.nodeMap.get(nodeId);
      if (obj) {
        if (obj.parent) obj.parent.remove(obj);
        obj.traverse((child) => {
          if (child instanceof THREE.Mesh) {
            const mats = Array.isArray(child.material) ? child.material : [child.material];
            for (const m of mats) {
              if (m instanceof THREE.MeshStandardMaterial) {
                this.originalEmissives.delete(m);
              }
              m?.dispose();
            }
          }
        });
      }
      this.nodeMap.delete(nodeId);
    }

    // 2. Sync parent hierarchy (re-parent without altering localTransform — store owns the math)
    for (const [nodeId, p] of Object.entries(placements)) {
      const obj = this.nodeMap.get(nodeId);
      if (!obj) continue;
      const desiredParent = p.parentId
        ? (this.nodeMap.get(p.parentId) ?? this.loadedSceneRoot)
        : this.loadedSceneRoot;
      if (obj.parent !== desiredParent) {
        desiredParent.add(obj);
      }
    }

    // 3. Sync visibility and local transforms (Layer 4 FK overrides applied here without mutating Layer 2)
    for (const [nodeId, p] of Object.entries(placements)) {
      const obj = this.nodeMap.get(nodeId);
      if (!obj) continue;
      obj.visible = p.visible;
      if (this.isGizmoDragging && this.transformControls.object === obj) continue;
      const activeT = effectiveOverrides?.[nodeId] ?? p.localTransform;
      obj.position.set(activeT.position[0], activeT.position[1], activeT.position[2]);
      obj.quaternion.set(
        activeT.rotation[0],
        activeT.rotation[1],
        activeT.rotation[2],
        activeT.rotation[3],
      );
    }
  }

  private clearJointAxes(): void {
    this.jointAxesGroup.traverse((obj) => {
      if (obj instanceof THREE.Mesh) {
        obj.geometry?.dispose();
        const mats = Array.isArray(obj.material) ? obj.material : [obj.material];
        for (const m of mats) m?.dispose();
      }
    });
    while (this.jointAxesGroup.children.length > 0) {
      this.jointAxesGroup.remove(this.jointAxesGroup.children[0]);
    }
  }

  setJointAxes(axes: JointWorldAxis[], visible: boolean): void {
    this.clearJointAxes();
    this.jointAxesGroup.visible = visible;
    if (!visible || axes.length === 0) return;

    const up = new THREE.Vector3(0, 1, 0);
    for (const ax of axes) {
      const color = ax.status === 'verified' ? 0x38bdf8 : 0xf59e0b;
      const group = new THREE.Group();
      group.position.set(ax.originWorld[0], ax.originWorld[1], ax.originWorld[2]);

      const dir = new THREE.Vector3(ax.axisWorld[0], ax.axisWorld[1], ax.axisWorld[2]).normalize();
      const quat = new THREE.Quaternion().setFromUnitVectors(up, dir);
      group.quaternion.copy(quat);

      const mat = new THREE.MeshBasicMaterial({
        color,
        depthTest: false,
        transparent: true,
        opacity: 0.9,
      });

      const pivot = new THREE.Mesh(new THREE.SphereGeometry(0.0045, 16, 12), mat);
      pivot.renderOrder = 999;
      group.add(pivot);

      const shaft = new THREE.Mesh(new THREE.CylinderGeometry(0.0014, 0.0014, 0.16, 10), mat);
      shaft.renderOrder = 999;
      group.add(shaft);

      const cone = new THREE.Mesh(new THREE.ConeGeometry(0.0045, 0.014, 12), mat);
      cone.position.y = 0.085;
      cone.renderOrder = 999;
      group.add(cone);

      this.jointAxesGroup.add(group);
    }
  }

  cloneSubtree(sourceId: string, idMap: Record<string, string>): void {
    const sourceObj = this.nodeMap.get(sourceId);
    const newRootId = idMap[sourceId];
    if (!sourceObj || !newRootId || this.nodeMap.has(newRootId)) return;

    const cloned = sourceObj.clone(true);

    // Build reverse map from original nodeId -> cloned nodeId
    const walkPair = (src: THREE.Object3D, dst: THREE.Object3D) => {
      const srcNodeId = typeof src.userData?.nodeId === 'string' ? src.userData.nodeId : null;
      if (srcNodeId && idMap[srcNodeId]) {
        const mappedId = idMap[srcNodeId];
        dst.userData = { ...dst.userData, nodeId: mappedId };
        if (src === sourceObj || this.nodeMap.get(srcNodeId) === src) {
          dst.name = mappedId;
          this.nodeMap.set(mappedId, dst);
        }
      }
      if (dst instanceof THREE.Mesh) {
        if (Array.isArray(dst.material)) {
          dst.material = dst.material.map((m) => m.clone());
        } else if (dst.material) {
          dst.material = dst.material.clone();
        }
      }
      const len = Math.min(src.children.length, dst.children.length);
      for (let i = 0; i < len; i++) {
        walkPair(src.children[i], dst.children[i]);
      }
    };

    walkPair(sourceObj, cloned);
    const parentObj = sourceObj.parent ?? this.loadedSceneRoot ?? this.assemblyRoot;
    parentObj.add(cloned);
  }

  mountExtraComponent(
    nodeId: string,
    parentId: string | null,
    object3d: THREE.Object3D,
  ): void {
    object3d.name = nodeId;
    object3d.userData = { ...object3d.userData, nodeId };
    object3d.traverse((child) => {
      if (child instanceof THREE.Mesh) {
        child.userData = { ...child.userData, nodeId };
        if (Array.isArray(child.material)) {
          child.material = child.material.map((m) => m.clone());
        } else if (child.material) {
          child.material = child.material.clone();
        }
      }
    });
    const parentObj =
      (parentId ? this.nodeMap.get(parentId) : null) ??
      this.loadedSceneRoot ??
      this.assemblyRoot;
    parentObj.add(object3d);
    this.nodeMap.set(nodeId, object3d);
  }

  private clearAssembly(): void {
    const disposedGeoms = new Set<THREE.BufferGeometry>();
    const disposedMats = new Set<THREE.Material>();
    this.assemblyRoot.traverse((obj) => {
      if (obj instanceof THREE.Mesh) {
        if (obj.geometry && !disposedGeoms.has(obj.geometry)) {
          disposedGeoms.add(obj.geometry);
          obj.geometry.dispose();
        }
        const mats = Array.isArray(obj.material) ? obj.material : [obj.material];
        for (const mat of mats) {
          if (mat && !disposedMats.has(mat)) {
            disposedMats.add(mat);
            mat.dispose();
          }
        }
      }
    });
    while (this.assemblyRoot.children.length > 0) {
      this.assemblyRoot.remove(this.assemblyRoot.children[0]);
    }
    this.loadedSceneRoot = null;
    this.nodeMap.clear();
  }

  private clearHighlights(): void {
    for (const [mat, prev] of this.originalEmissives) {
      mat.color.setHex(prev.albedo);
      mat.emissive.setHex(prev.color);
      mat.emissiveIntensity = prev.intensity;
    }
    this.originalEmissives.clear();
  }

  private applyNodeHighlight(nodeId: string, colorHex: number, intensity: number): void {
    const target = this.nodeMap.get(nodeId);
    if (!target) return;
    target.traverse((obj) => {
      if (!(obj instanceof THREE.Mesh)) return;
      const mats = Array.isArray(obj.material) ? obj.material : [obj.material];
      for (const mat of mats) {
        if (mat instanceof THREE.MeshStandardMaterial) {
          if (!this.originalEmissives.has(mat)) {
            this.originalEmissives.set(mat, {
              albedo: mat.color.getHex(),
              color: mat.emissive.getHex(),
              intensity: mat.emissiveIntensity,
            });
          }
          mat.color.lerp(HIGHLIGHT_TINT, 0.72);
          mat.emissive.setHex(colorHex);
          mat.emissiveIntensity = intensity;
        }
      }
    });
  }

  private refreshHighlights(): void {
    this.clearHighlights();
    if (this.selectedNodeId) {
      this.applyNodeHighlight(this.selectedNodeId, HIGHLIGHT_EMISSIVE, HIGHLIGHT_INTENSITY);
    }
  }

  setSelected(nodeId: string | null): void {
    this.selectedNodeId = nodeId;
    this.refreshHighlights();
  }

  private handlePointerDown = (event: PointerEvent): void => {
    if (event.button !== 0) return;
    this.pointerDownPos = { x: event.clientX, y: event.clientY };
    this.pointerDownOnGizmo = this.transformControls.axis !== null;
  };

  private handlePointerUp = (event: PointerEvent): void => {
    if (event.button !== 0 || !this.pointerDownPos) return;
    const dx = event.clientX - this.pointerDownPos.x;
    const dy = event.clientY - this.pointerDownPos.y;
    const wasOnGizmo = this.pointerDownOnGizmo;
    this.pointerDownPos = null;
    this.pointerDownOnGizmo = false;
    if (wasOnGizmo || this.isGizmoDragging || Math.hypot(dx, dy) > CLICK_MOVE_THRESHOLD_PX) {
      return;
    }

    if (!this.onSelectCallback || this.assemblyRoot.children.length === 0) return;

    const rect = this.renderer.domElement.getBoundingClientRect();
    this.pointerNdc.x = ((event.clientX - rect.left) / rect.width) * 2 - 1;
    this.pointerNdc.y = -((event.clientY - rect.top) / rect.height) * 2 + 1;

    this.raycaster.setFromCamera(this.pointerNdc, this.activeCamera);

    // Clicking a solid obstacle cube mesh (never translucent safety shells) selects that cube
    if (this.obstacleOverlayGroup.visible && this.obstacleCallbacks.onObstacleSelect) {
      const cubeMeshes: THREE.Mesh[] = [];
      for (const entry of this.obstacleVisuals.values()) {
        if (entry.transformNode.visible) cubeMeshes.push(entry.cubeMesh);
      }
      if (cubeMeshes.length > 0) {
        const obsHits = this.raycaster.intersectObjects(cubeMeshes, false);
        if (obsHits.length > 0) {
          const obsId = obsHits[0].object.userData?.obstacleId;
          if (typeof obsId === 'string' && obsId) {
            this.obstacleCallbacks.onObstacleSelect(obsId);
            return;
          }
        }
      }
    }

    const hits = this.raycaster.intersectObject(this.assemblyRoot, true);
    for (const hit of hits) {
      if (!isHierarchyVisible(hit.object)) continue;
      const nodeId = hit.object.userData?.nodeId;
      if (typeof nodeId === 'string' && nodeId) {
        this.onSelectCallback(nodeId);
        return;
      }
    }
    this.onSelectCallback(null);
  };

  private handleResize(): void {
    if (this.disposed) return;
    const width = Math.max(this.container.clientWidth, 1);
    const height = Math.max(this.container.clientHeight, 1);
    const aspect = width / height;

    this.perspectiveCamera.aspect = aspect;
    this.perspectiveCamera.updateProjectionMatrix();

    const dist = this.activeCamera.position.distanceTo(this.controls.target);
    const halfH = Math.max(
      dist * Math.tan(THREE.MathUtils.degToRad(this.perspectiveCamera.fov * 0.5)),
      0.05,
    );
    this.orthoCamera.left = -halfH * aspect;
    this.orthoCamera.right = halfH * aspect;
    this.orthoCamera.top = halfH;
    this.orthoCamera.bottom = -halfH;
    this.orthoCamera.updateProjectionMatrix();

    this.renderer.setSize(width, height);
  }

  private animate = (): void => {
    if (this.disposed) return;
    this.rafId = requestAnimationFrame(this.animate);
    this.controls.update();
    this.renderer.render(this.scene, this.activeCamera);
  };

  setCameraMode(mode: CameraMode): void {
    if (mode === this.cameraMode) return;
    const prevCamera = this.activeCamera;
    const target = this.controls.target.clone();
    const dist = Math.max(prevCamera.position.distanceTo(target), 0.05);
    const width = Math.max(this.container.clientWidth, 1);
    const height = Math.max(this.container.clientHeight, 1);
    const aspect = width / height;

    const nextCamera = mode === 'perspective' ? this.perspectiveCamera : this.orthoCamera;
    nextCamera.position.copy(prevCamera.position);
    nextCamera.up.set(0, 0, 1);

    if (mode === 'orthographic') {
      const halfH = Math.max(
        dist * Math.tan(THREE.MathUtils.degToRad(this.perspectiveCamera.fov * 0.5)),
        0.05,
      );
      this.orthoCamera.left = -halfH * aspect;
      this.orthoCamera.right = halfH * aspect;
      this.orthoCamera.top = halfH;
      this.orthoCamera.bottom = -halfH;
      this.orthoCamera.zoom = 1;
      this.orthoCamera.updateProjectionMatrix();
    } else {
      this.perspectiveCamera.aspect = aspect;
      this.perspectiveCamera.updateProjectionMatrix();
    }

    this.activeCamera = nextCamera;
    this.cameraMode = mode;
    this.controls.object = nextCamera;
    this.transformControls.camera = nextCamera;
    this.controls.target.copy(target);
    this.controls.update();
  }

  setGridVisible(visible: boolean): void {
    this.gridHelper.visible = visible;
  }

  setAxesVisible(visible: boolean): void {
    this.axesHelper.visible = visible;
  }

  applyViewPreset(preset: ViewPreset): void {
    switch (preset) {
      case 'iso':
        this.activeCamera.position.copy(DEFAULT_PERSP_POS);
        this.controls.target.copy(DEFAULT_TARGET);
        break;
      case 'top':
        // Small Y offset prevents Z-up gimbal lock in OrbitControls
        this.activeCamera.position.set(0, -0.001, 0.9);
        this.controls.target.set(0, 0, 0);
        break;
      case 'front':
        this.activeCamera.position.set(0, -0.8, 0.15);
        this.controls.target.set(0, 0, 0.15);
        break;
      case 'right':
        this.activeCamera.position.set(0.8, 0, 0.15);
        this.controls.target.set(0, 0, 0.15);
        break;
      case 'fit':
        this.fitToAssembly();
        return;
    }

    if (this.cameraMode === 'orthographic') {
      this.syncOrthoToCurrentDistance();
    }
    this.controls.update();
  }

  private fitToAssembly(): void {
    if (this.assemblyRoot.children.length === 0) {
      this.applyViewPreset('iso');
      return;
    }
    const box = new THREE.Box3().setFromObject(this.assemblyRoot);
    if (box.isEmpty()) {
      this.applyViewPreset('iso');
      return;
    }
    const center = box.getCenter(new THREE.Vector3());
    const size = box.getSize(new THREE.Vector3());
    const maxDim = Math.max(size.x, size.y, size.z, 0.05);
    const fovRad = THREE.MathUtils.degToRad(this.perspectiveCamera.fov);
    const dist = (maxDim / (2 * Math.tan(fovRad / 2))) * 1.6;
    const dir = new THREE.Vector3(1, -1, 0.75).normalize();

    this.controls.target.copy(center);
    this.activeCamera.position.copy(center).addScaledVector(dir, dist);
    if (this.cameraMode === 'orthographic') {
      this.syncOrthoToCurrentDistance();
    }
    this.controls.update();
  }

  private syncOrthoToCurrentDistance(): void {
    const width = Math.max(this.container.clientWidth, 1);
    const height = Math.max(this.container.clientHeight, 1);
    const aspect = width / height;
    const dist = Math.max(this.activeCamera.position.distanceTo(this.controls.target), 0.05);
    const halfH = Math.max(
      dist * Math.tan(THREE.MathUtils.degToRad(this.perspectiveCamera.fov * 0.5)),
      0.05,
    );
    this.orthoCamera.left = -halfH * aspect;
    this.orthoCamera.right = halfH * aspect;
    this.orthoCamera.top = halfH;
    this.orthoCamera.bottom = -halfH;
    this.orthoCamera.zoom = 1;
    this.orthoCamera.updateProjectionMatrix();
  }

  dispose(): void {
    this.disposed = true;
    if (this.rafId !== null) {
      cancelAnimationFrame(this.rafId);
      this.rafId = null;
    }
    this.renderer.domElement.removeEventListener('pointerdown', this.handlePointerDown);
    this.renderer.domElement.removeEventListener('pointerup', this.handlePointerUp);
    this.resizeObserver.disconnect();
    this.transformControls.detach();
    this.scene.remove(this.transformHelper);
    this.transformControls.dispose();
    this.clearJointAxes();
    this.ikOverlayGroup.traverse((obj) => {
      if (obj instanceof THREE.Mesh || obj instanceof THREE.Line || obj instanceof THREE.LineSegments) {
        obj.geometry?.dispose();
        const mats = Array.isArray(obj.material) ? obj.material : [obj.material];
        for (const m of mats) m?.dispose();
      }
    });
    this.pickPlaceOverlayGroup.traverse((obj) => {
      if (obj instanceof THREE.Mesh || obj instanceof THREE.Line || obj instanceof THREE.LineSegments) {
        obj.geometry?.dispose();
        const mats = Array.isArray(obj.material) ? obj.material : [obj.material];
        for (const m of mats) m?.dispose();
      }
    });
    for (const entry of Array.from(this.obstacleVisuals.values())) {
      this.disposeObstacleEntry(entry);
    }
    this.obstacleVisuals.clear();
    this.sharedUnitBoxGeom.dispose();
    this.sharedUnitEdgesGeom.dispose();
    this.clearLinkCylinders();
    this.floorSurfaceGroup.traverse((obj) => {
      if (obj instanceof THREE.Mesh || obj instanceof THREE.LineSegments) {
        obj.geometry?.dispose();
        const mats = Array.isArray(obj.material) ? obj.material : [obj.material];
        for (const m of mats) m?.dispose();
      }
    });
    this.scene.remove(this.floorSurfaceGroup);
    this.clearHighlights();
    this.clearAssembly();
    this.scene.environment = null;
    this.envRenderTarget.dispose();
    this.controls.dispose();
    this.renderer.dispose();
    if (this.renderer.domElement.parentNode === this.container) {
      this.container.removeChild(this.renderer.domElement);
    }
  }
}
