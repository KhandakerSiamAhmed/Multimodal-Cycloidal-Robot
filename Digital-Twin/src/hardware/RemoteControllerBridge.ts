import {
  computeEndEffectorWorldPose,
  computeForwardKinematics,
  computeJointOutput,
  JOINT_ORDER,
} from '../core/kinematics/KinematicsEngine';
import { computeJ4GroundPitchRad } from '../core/kinematics/J4OrientationLock';
import { getDefaultEndEffector } from '../core/kinematics/InverseKinematicsSolver';
import { radPerSecToRpm, rpmToRadPerSec } from '../core/transmission/TransmissionModel';
import type {
  IkBranchPreference,
  IkPitchMode,
  IkSolverMode,
  IkStatus,
  JointId,
  Vec3,
} from '../core/types';
import { useAppStore, type AppStore } from '../state/useAppStore';
import { isWebSerialSupported } from './Esp32HardwareBridge';
import type { NavigatorWithSerial, WebSerialPort } from './HardwareInterface';

const RAD_TO_DEG = 180 / Math.PI;
const DEG_TO_RAD = Math.PI / 180;
const M_TO_MM = 1000;
const MM_TO_M = 0.001;

const VALID_JOINTS = new Set<string>(JOINT_ORDER);

function asFiniteNumber(v: unknown): number | undefined {
  return typeof v === 'number' && Number.isFinite(v) ? v : undefined;
}

function asJointId(v: unknown): JointId | null {
  return typeof v === 'string' && VALID_JOINTS.has(v) ? (v as JointId) : null;
}

function asBranchPref(v: unknown): IkBranchPreference | undefined {
  if (v === 'auto' || v === 0 || v === 1 || v === 2 || v === 3) return v;
  return undefined;
}

function asPitchMode(v: unknown): IkPitchMode | undefined {
  if (v === 'auto' || v === 'fixed') return v;
  return undefined;
}

export type RemoteCommand =
  | { type: 'fk_joint'; joint: JointId; deg: number }
  | { type: 'fk_all'; j1?: number; j2?: number; j3?: number; j4?: number }
  | { type: 'fk_vel'; joint: JointId; rpm: number; run?: boolean }
  | {
      type: 'ik_target';
      x: number;
      y: number;
      z: number;
      pitchMode?: IkPitchMode;
      pitchDeg?: number;
      branch?: IkBranchPreference;
    }
  | { type: 'ik_nudge'; dx: number; dy: number; dz: number }
  | { type: 'j4_lock'; enabled: boolean; deg?: number }
  | { type: 'estop' }
  | { type: 'home' }
  | { type: 'ping'; t?: number };

export interface RemoteJointSnapshot {
  deg: number;
  motorDeg: number;
  rpm: number;
  running: boolean;
  minDeg: number | null;
  maxDeg: number | null;
  status: string;
}

export interface TwinStateSnapshot {
  type: 'state';
  protocol: 'robot-remote-v1';
  ts: number;
  joints: Record<JointId, RemoteJointSnapshot>;
  tcpMm: [number, number, number] | null;
  ik: {
    enabled: boolean;
    targetMm: [number, number, number] | null;
    status: IkStatus | null;
    errorMm: number | null;
    pitchMode: IkPitchMode;
    pitchDeg: number;
    branch: IkBranchPreference;
    activeBranch: number | null;
    solver: IkSolverMode;
  };
  j4Lock: {
    enabled: boolean;
    deg: number;
    groundDeg: number | null;
  };
}

export interface RemoteBridgeStatus {
  wsConnected: boolean;
  controllerCount: number;
  lanHosts: string[];
  port: number;
  btSerialConnected: boolean;
  lastCommandAt: number | null;
  error: string | null;
}

function round2(val: number): number {
  const r = Math.round(val * 100) / 100;
  return Object.is(r, -0) ? 0 : r;
}

/**
 * Parse and validate an incoming robot-remote-v1 command from JSON text or object.
 */
export function parseRemoteCommand(raw: string | unknown): RemoteCommand | null {
  let parsed: unknown = raw;
  if (typeof raw === 'string') {
    const trimmed = raw.trim();
    if (!trimmed.startsWith('{')) return null;
    try {
      parsed = JSON.parse(trimmed);
    } catch {
      return null;
    }
  }
  if (!parsed || typeof parsed !== 'object' || Array.isArray(parsed)) return null;
  const obj = parsed as Record<string, unknown>;
  const type = obj.type;

  switch (type) {
    case 'fk_joint': {
      const joint = asJointId(obj.joint);
      const deg = asFiniteNumber(obj.deg);
      if (!joint || deg === undefined) return null;
      return { type: 'fk_joint', joint, deg };
    }
    case 'fk_all': {
      const j1 = asFiniteNumber(obj.j1);
      const j2 = asFiniteNumber(obj.j2);
      const j3 = asFiniteNumber(obj.j3);
      const j4 = asFiniteNumber(obj.j4);
      if (j1 === undefined && j2 === undefined && j3 === undefined && j4 === undefined) {
        return null;
      }
      return { type: 'fk_all', j1, j2, j3, j4 };
    }
    case 'fk_vel': {
      const joint = asJointId(obj.joint);
      const rpm = asFiniteNumber(obj.rpm);
      if (!joint || rpm === undefined) return null;
      const run = typeof obj.run === 'boolean' ? obj.run : undefined;
      return { type: 'fk_vel', joint, rpm, run };
    }
    case 'ik_target': {
      const x = asFiniteNumber(obj.x);
      const y = asFiniteNumber(obj.y);
      const z = asFiniteNumber(obj.z);
      if (x === undefined || y === undefined || z === undefined) return null;
      return {
        type: 'ik_target',
        x,
        y,
        z,
        pitchMode: asPitchMode(obj.pitchMode),
        pitchDeg: asFiniteNumber(obj.pitchDeg),
        branch: asBranchPref(obj.branch),
      };
    }
    case 'ik_nudge': {
      const dx = asFiniteNumber(obj.dx) ?? 0;
      const dy = asFiniteNumber(obj.dy) ?? 0;
      const dz = asFiniteNumber(obj.dz) ?? 0;
      if (dx === 0 && dy === 0 && dz === 0) return null;
      return { type: 'ik_nudge', dx, dy, dz };
    }
    case 'j4_lock': {
      if (typeof obj.enabled !== 'boolean') return null;
      return {
        type: 'j4_lock',
        enabled: obj.enabled,
        deg: asFiniteNumber(obj.deg),
      };
    }
    case 'estop':
      return { type: 'estop' };
    case 'home':
      return { type: 'home' };
    case 'ping':
      return { type: 'ping', t: asFiniteNumber(obj.t) };
    default:
      return null;
  }
}

/**
 * Build a compact robot-remote-v1 telemetry snapshot from the current Zustand store.
 */
export function buildTwinStateSnapshot(state: AppStore, nowMs = Date.now()): TwinStateSnapshot {
  const joints = {} as Record<JointId, RemoteJointSnapshot>;
  for (const id of JOINT_ORDER) {
    const j = state.joints[id];
    const out = computeJointOutput(j, state.transmissions);
    joints[id] = {
      deg: round2(out.outputAngleRad * RAD_TO_DEG),
      motorDeg: round2(j.motorAngleRad * RAD_TO_DEG),
      rpm: round2(radPerSecToRpm(j.motorVelocityRadPerSec)),
      running: Boolean(state.runningJoints[id]),
      minDeg: j.limits ? round2(j.limits.min * RAD_TO_DEG) : null,
      maxDeg: j.limits ? round2(j.limits.max * RAD_TO_DEG) : null,
      status: j.status,
    };
  }

  const ee =
    state.ikEndEffector ??
    getDefaultEndEffector(state.components, state.joints, state.transmissions);
  let tcpMm: [number, number, number] | null = null;
  if (ee) {
    const fk = computeForwardKinematics(state.components, state.joints, state.transmissions);
    const pose = computeEndEffectorWorldPose(
      state.components,
      fk.effectiveLocalTransforms,
      ee,
    );
    if (pose) {
      tcpMm = [
        round2(pose.position[0] * M_TO_MM),
        round2(pose.position[1] * M_TO_MM),
        round2(pose.position[2] * M_TO_MM),
      ];
    }
  }

  const groundRad = computeJ4GroundPitchRad(
    state.components,
    state.joints,
    state.transmissions,
  );
  const targetMm: [number, number, number] | null = state.ikTargetWorld
    ? [
        round2(state.ikTargetWorld[0] * M_TO_MM),
        round2(state.ikTargetWorld[1] * M_TO_MM),
        round2(state.ikTargetWorld[2] * M_TO_MM),
      ]
    : tcpMm;

  return {
    type: 'state',
    protocol: 'robot-remote-v1',
    ts: nowMs,
    joints,
    tcpMm,
    ik: {
      enabled: state.ikEnabled,
      targetMm,
      status: state.ikLastResult?.status ?? null,
      errorMm:
        state.ikLastResult?.positionErrorM !== undefined
          ? round2(state.ikLastResult.positionErrorM * M_TO_MM)
          : null,
      pitchMode: state.ikPitchMode,
      pitchDeg: round2(state.ikTargetPitchDeg),
      branch: state.ikBranchPreference,
      activeBranch: state.ikLastResult?.selectedBranchIndex ?? null,
      solver: state.ikSolverMode,
    },
    j4Lock: {
      enabled: state.j4OrientationLockEnabled,
      deg: round2(state.j4LockedAngleDeg),
      groundDeg: groundRad !== null ? round2(groundRad * RAD_TO_DEG) : null,
    },
  };
}

/**
 * Apply a validated remote command to the Digital Twin Zustand store.
 */
export function applyRemoteCommandToStore(cmd: RemoteCommand, store: AppStore): void {
  switch (cmd.type) {
    case 'fk_joint':
      store.setJointOutputAngleRad(cmd.joint, cmd.deg * DEG_TO_RAD);
      return;
    case 'fk_all': {
      const pairs: Array<[JointId, number | undefined]> = [
        ['J1', cmd.j1],
        ['J2', cmd.j2],
        ['J3', cmd.j3],
        ['J4', cmd.j4],
      ];
      for (const [id, deg] of pairs) {
        if (deg !== undefined) {
          store.setJointOutputAngleRad(id, deg * DEG_TO_RAD);
        }
      }
      return;
    }
    case 'fk_vel':
      store.setJointMotorVelocityRad(cmd.joint, rpmToRadPerSec(cmd.rpm));
      if (cmd.run !== undefined) {
        store.setJointRunning(cmd.joint, cmd.run);
      }
      return;
    case 'ik_target': {
      if (!store.ikEndEffector) {
        store.initDefaultIkEndEffector();
      }
      if (cmd.pitchMode !== undefined) {
        store.setIkPitchMode(cmd.pitchMode);
      }
      if (cmd.pitchDeg !== undefined) {
        store.setIkTargetPitchDeg(cmd.pitchDeg);
      }
      if (cmd.branch !== undefined) {
        store.setIkBranchPreference(cmd.branch);
      }
      const targetM: Vec3 = [cmd.x * MM_TO_M, cmd.y * MM_TO_M, cmd.z * MM_TO_M];
      store.setIkTargetWorld(targetM, { solve: true });
      return;
    }
    case 'ik_nudge': {
      if (!store.ikEndEffector) {
        store.initDefaultIkEndEffector();
      }
      const refreshed = useAppStore.getState();
      let baseM: Vec3 | null = refreshed.ikTargetWorld;
      if (!baseM) {
        const ee =
          refreshed.ikEndEffector ??
          getDefaultEndEffector(
            refreshed.components,
            refreshed.joints,
            refreshed.transmissions,
          );
        if (ee) {
          const fk = computeForwardKinematics(
            refreshed.components,
            refreshed.joints,
            refreshed.transmissions,
          );
          const pose = computeEndEffectorWorldPose(
            refreshed.components,
            fk.effectiveLocalTransforms,
            ee,
          );
          if (pose) baseM = pose.position;
        }
      }
      if (!baseM) return;
      const nextM: Vec3 = [
        baseM[0] + cmd.dx * MM_TO_M,
        baseM[1] + cmd.dy * MM_TO_M,
        baseM[2] + cmd.dz * MM_TO_M,
      ];
      refreshed.setIkTargetWorld(nextM, { solve: true });
      return;
    }
    case 'j4_lock':
      store.setJ4OrientationLock(cmd.enabled, cmd.deg);
      return;
    case 'estop':
      store.stopAllJoints();
      return;
    case 'home':
      store.homeAllJoints();
      return;
    case 'ping':
      return;
  }
}

export type RemoteStatusListener = (status: RemoteBridgeStatus) => void;

/**
 * Browser-side remote controller bridge connecting the Digital Twin to:
 *  1. Vite LAN WebSocket relay (/ws/remote?role=twin) for Android Wi-Fi control
 *  2. Optional Web Serial Bluetooth Incoming COM port (115200 baud) for Bluetooth SPP control
 */
export class RemoteControllerBridge {
  private ws: WebSocket | null = null;
  private reconnectTimer: number | null = null;
  private infoTimer: number | null = null;
  private broadcastTimer: number | null = null;
  private storeUnsub: (() => void) | null = null;
  private running = false;
  private lastBroadcastJson = '';
  private lastBroadcastTs = 0;

  private btPort: WebSerialPort | null = null;
  private btReader: ReadableStreamDefaultReader<Uint8Array> | null = null;
  private btActive = false;
  private btLineBuf = '';
  private readonly encoder = new TextEncoder();

  private statusListeners = new Set<RemoteStatusListener>();
  private status: RemoteBridgeStatus = {
    wsConnected: false,
    controllerCount: 0,
    lanHosts: [],
    port: typeof window !== 'undefined' && window.location.port ? Number(window.location.port) : 5173,
    btSerialConnected: false,
    lastCommandAt: null,
    error: null,
  };

  getStatus(): RemoteBridgeStatus {
    return this.status;
  }

  onStatusChange(listener: RemoteStatusListener): () => void {
    this.statusListeners.add(listener);
    listener(this.status);
    return () => this.statusListeners.delete(listener);
  }

  private updateStatus(patch: Partial<RemoteBridgeStatus>): void {
    this.status = { ...this.status, ...patch };
    for (const l of this.statusListeners) l(this.status);
  }

  start(): void {
    if (this.running || typeof window === 'undefined') return;
    this.running = true;

    this.connectWs();
    void this.fetchInfo();
    this.infoTimer = window.setInterval(() => {
      void this.fetchInfo();
    }, 5000);

    this.storeUnsub = useAppStore.subscribe(() => {
      this.scheduleBroadcast();
    });
  }

  stop(): void {
    this.running = false;
    if (this.reconnectTimer !== null) {
      window.clearTimeout(this.reconnectTimer);
      this.reconnectTimer = null;
    }
    if (this.infoTimer !== null) {
      window.clearInterval(this.infoTimer);
      this.infoTimer = null;
    }
    if (this.broadcastTimer !== null) {
      window.clearTimeout(this.broadcastTimer);
      this.broadcastTimer = null;
    }
    if (this.storeUnsub) {
      this.storeUnsub();
      this.storeUnsub = null;
    }
    if (this.ws) {
      try {
        this.ws.close();
      } catch {
        // Ignore
      }
      this.ws = null;
    }
    void this.disconnectBluetoothSerial();
    this.updateStatus({ wsConnected: false });
  }

  private connectWs(): void {
    if (!this.running || typeof window === 'undefined') return;
    const proto = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
    const wsUrl = `${proto}//${window.location.host}/ws/remote?role=twin`;

    try {
      const ws = new WebSocket(wsUrl);
      this.ws = ws;

      ws.onopen = () => {
        if (!this.running) return;
        this.updateStatus({ wsConnected: true, error: null });
        void this.fetchInfo();
        this.sendStateSnapshot(true);
      };

      ws.onmessage = (event) => {
        if (typeof event.data !== 'string') return;
        this.handleIncomingLine(event.data);
      };

      ws.onclose = () => {
        this.ws = null;
        this.updateStatus({ wsConnected: false });
        if (this.running) {
          this.reconnectTimer = window.setTimeout(() => this.connectWs(), 3000);
        }
      };

      ws.onerror = () => {
        // onclose will trigger reconnect
      };
    } catch (err) {
      this.updateStatus({
        wsConnected: false,
        error: err instanceof Error ? err.message : String(err),
      });
      if (this.running) {
        this.reconnectTimer = window.setTimeout(() => this.connectWs(), 3000);
      }
    }
  }

  private async fetchInfo(): Promise<void> {
    if (typeof fetch === 'undefined') return;
    try {
      const res = await fetch('/api/remote/info', { cache: 'no-store' });
      if (!res.ok) return;
      const data = (await res.json()) as {
        port?: number;
        hosts?: string[];
        controllerCount?: number;
      };
      this.updateStatus({
        port: typeof data.port === 'number' ? data.port : this.status.port,
        lanHosts: Array.isArray(data.hosts) ? data.hosts : this.status.lanHosts,
        controllerCount:
          typeof data.controllerCount === 'number' ? data.controllerCount : 0,
      });
    } catch {
      // Dev server may be reloading or running in preview mode
    }
  }

  private handleIncomingLine(raw: string): void {
    const cmd = parseRemoteCommand(raw);
    if (!cmd) return;
    if (cmd.type === 'ping') {
      this.sendStateSnapshot(true);
      return;
    }
    applyRemoteCommandToStore(cmd, useAppStore.getState());
    this.updateStatus({ lastCommandAt: Date.now() });
    this.sendStateSnapshot(true);
  }

  private scheduleBroadcast(): void {
    if (!this.running) return;
    if (!this.ws && !this.btActive) return;

    const elapsed = performance.now() - this.lastBroadcastTs;
    if (elapsed >= 50) {
      this.sendStateSnapshot(false);
    } else if (this.broadcastTimer === null) {
      this.broadcastTimer = window.setTimeout(() => {
        this.broadcastTimer = null;
        this.sendStateSnapshot(false);
      }, 50 - elapsed);
    }
  }

  private sendStateSnapshot(force: boolean): void {
    const snapshot = buildTwinStateSnapshot(useAppStore.getState());
    const json = JSON.stringify(snapshot);
    if (!force && json === this.lastBroadcastJson) return;

    this.lastBroadcastJson = json;
    this.lastBroadcastTs = performance.now();

    if (this.ws && this.ws.readyState === WebSocket.OPEN) {
      try {
        this.ws.send(json);
      } catch {
        // Ignore send race
      }
    }

    if (this.btActive && this.btPort?.writable) {
      void this.writeBtLine(json).catch(() => {
        // Ignore transient write errors
      });
    }
  }

  private async writeBtLine(line: string): Promise<void> {
    if (!this.btPort?.writable) return;
    const writer = this.btPort.writable.getWriter();
    try {
      await writer.write(this.encoder.encode(`${line}\n`));
    } finally {
      writer.releaseLock();
    }
  }

  async connectBluetoothSerial(): Promise<void> {
    if (!isWebSerialSupported()) {
      this.updateStatus({
        error: 'Web Serial is unavailable. Use Chrome/Edge for Bluetooth COM SPP.',
      });
      return;
    }
    await this.disconnectBluetoothSerial();
    const nav = navigator as NavigatorWithSerial;
    try {
      const port = await nav.serial!.requestPort();
      await port.open({ baudRate: 115200 });
      this.btPort = port;
      this.btActive = true;
      this.updateStatus({ btSerialConnected: true, error: null });
      this.sendStateSnapshot(true);
      void this.readBtLoop();
    } catch (err) {
      this.btActive = false;
      this.btPort = null;
      this.updateStatus({
        btSerialConnected: false,
        error: err instanceof Error ? err.message : String(err),
      });
    }
  }

  private async readBtLoop(): Promise<void> {
    const decoder = new TextDecoder();
    try {
      while (this.btPort?.readable && this.btActive) {
        this.btReader = this.btPort.readable.getReader();
        try {
          while (this.btActive) {
            const { value, done } = await this.btReader.read();
            if (done) break;
            if (!value || value.length === 0) continue;

            this.btLineBuf += decoder.decode(value, { stream: true });
            const lines = this.btLineBuf.split('\n');
            this.btLineBuf = lines.pop() ?? '';
            for (const line of lines) {
              this.handleIncomingLine(line);
            }
          }
        } finally {
          try {
            this.btReader?.releaseLock();
          } catch {
            // Ignore
          }
          this.btReader = null;
        }
      }
    } catch (err) {
      if (this.btActive) {
        this.updateStatus({
          error: err instanceof Error ? err.message : String(err),
        });
      }
    } finally {
      this.btActive = false;
      this.btLineBuf = '';
      this.updateStatus({ btSerialConnected: false });
    }
  }

  async disconnectBluetoothSerial(): Promise<void> {
    this.btActive = false;
    if (this.btReader) {
      try {
        await this.btReader.cancel();
      } catch {
        // Ignore
      }
      this.btReader = null;
    }
    if (this.btPort) {
      try {
        await this.btPort.close();
      } catch {
        // Ignore
      }
      this.btPort = null;
    }
    this.btLineBuf = '';
    if (this.status.btSerialConnected) {
      this.updateStatus({ btSerialConnected: false });
    }
  }
}

export const remoteControllerBridge = new RemoteControllerBridge();
