import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { TransformControls } from 'three/examples/jsm/controls/TransformControls.js';
import { RoomEnvironment } from 'three/examples/jsm/environments/RoomEnvironment.js';
import { applyPartMaterial } from './PartMaterials';
import type {
  CameraMode,
  ComponentPlacement,
  JointWorldAxis,
  LocalTransform,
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
  private loadedSceneRoot: THREE.Object3D | null = null;
  private readonly resizeObserver: ResizeObserver;
  private readonly raycaster = new THREE.Raycaster();
  private readonly pointerNdc = new THREE.Vector2();
  private pointerDownPos: { x: number; y: number } | null = null;
  private pointerDownOnGizmo = false;
  private isGizmoDragging = false;
  private attachedNodeId: string | null = null;
  private selectedNodeId: string | null = null;
  private gizmoTargetKind: 'component' | 'ik' | 'pick' | 'place' | null = null;
  private nodeMap = new Map<string, THREE.Object3D>();
  private onSelectCallback: ((id: string | null) => void) | null = null;
  private transformCallbacks: TransformCallbacks = {};
  private ikCallbacks: IkCallbacks = {};
  private pickPlaceCallbacks: PickPlaceCallbacks = {};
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
          const p = this.pickMarker.position;
          this.pickPlaceCallbacks.onPickCommit?.([p.x, p.y, p.z]);
        } else if (this.gizmoTargetKind === 'place') {
          const p = this.placeMarker.position;
          this.pickPlaceCallbacks.onPlaceCommit?.([p.x, p.y, p.z]);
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
        const p = this.pickMarker.position;
        this.pickPlaceCallbacks.onPickDrag?.([p.x, p.y, p.z]);
      } else if (this.gizmoTargetKind === 'place') {
        const p = this.placeMarker.position;
        this.pickPlaceCallbacks.onPlaceDrag?.([p.x, p.y, p.z]);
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

    // 1.0 m x 1.0 m ground grid with 20 divisions -> 50 mm cells on the XY plane (Z = 0)
    this.gridHelper = new THREE.GridHelper(1.0, 20, 0x30343d, 0x1d2026);
    this.gridHelper.rotation.x = Math.PI / 2;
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

      const pPos = this.pickMarker.position;
      const pickDropAttr = this.pickDropLine.geometry.getAttribute(
        'position',
      ) as THREE.BufferAttribute;
      pickDropAttr.setXYZ(0, pPos.x, pPos.y, 0);
      pickDropAttr.setXYZ(1, pPos.x, pPos.y, pPos.z);
      pickDropAttr.needsUpdate = true;
      this.pickDropLine.geometry.computeBoundingSphere();

      const lPos = this.placeMarker.position;
      const placeDropAttr = this.placeDropLine.geometry.getAttribute(
        'position',
      ) as THREE.BufferAttribute;
      placeDropAttr.setXYZ(0, lPos.x, lPos.y, 0);
      placeDropAttr.setXYZ(1, lPos.x, lPos.y, lPos.z);
      placeDropAttr.needsUpdate = true;
      this.placeDropLine.geometry.computeBoundingSphere();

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
      this.gizmoTargetKind === 'place'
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
