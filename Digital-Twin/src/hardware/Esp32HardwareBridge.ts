import type {
  Esp32TelemetryPacket,
  HardwareConnectionState,
  HardwareMotorMode,
  NavigatorWithSerial,
  WebSerialPort,
} from './HardwareInterface';

function asFiniteNumber(v: unknown): number | undefined {
  return typeof v === 'number' && Number.isFinite(v) ? v : undefined;
}

function asBoolean(v: unknown): boolean | undefined {
  return typeof v === 'boolean' ? v : undefined;
}

export function isWebSerialSupported(): boolean {
  if (typeof navigator === 'undefined') return false;
  return 'serial' in (navigator as NavigatorWithSerial);
}

/**
 * Parse a decoded JSON object emitted by Joint1_ESP32C6_AS5600.ino
 * (from /status, /angle, or USB Serial JSON-only stream).
 */
export function parseTelemetryObject(
  raw: unknown,
  nowMs = Date.now(),
): Esp32TelemetryPacket | null {
  if (!raw || typeof raw !== 'object' || Array.isArray(raw)) return null;
  const obj = raw as Record<string, unknown>;

  const joint1 = asFiniteNumber(obj.joint1);
  const joint2 = asFiniteNumber(obj.joint2);
  const joint3 = asFiniteNumber(obj.joint3);
  const joint4 = asFiniteNumber(obj.joint4);
  const cumulative = asFiniteNumber(obj.cumulative);

  // Ignore command ACKs / status lines without any angle reading
  if (
    joint1 === undefined &&
    joint2 === undefined &&
    joint3 === undefined &&
    joint4 === undefined &&
    cumulative === undefined
  ) {
    return null;
  }

  return {
    joint1,
    joint2,
    joint3,
    joint4,
    cumulative,
    speedRpm: asFiniteNumber(obj.speed_rpm),
    cmdRpm: asFiniteNumber(obj.cmd_rpm),
    dirPin: asFiniteNumber(obj.dir_pin),
    raw: asFiniteNumber(obj.raw),
    agc: asFiniteNumber(obj.agc),
    magnetDetected: asBoolean(obj.magnet_detected),
    magnetWeak: asBoolean(obj.magnet_weak),
    magnetStrong: asBoolean(obj.magnet_strong),
    status: typeof obj.status === 'string' ? obj.status : undefined,
    rssi: asFiniteNumber(obj.rssi),
    timestampMs: nowMs,
  };
}

/** Parse one newline-terminated USB Serial line safely. */
export function parseTelemetryLine(
  line: string,
  nowMs = Date.now(),
): Esp32TelemetryPacket | null {
  const trimmed = line.trim();
  if (!trimmed.startsWith('{')) return null;
  try {
    return parseTelemetryObject(JSON.parse(trimmed), nowMs);
  } catch {
    return null;
  }
}

export function normalizeWifiBaseUrl(host: string): string {
  const trimmed = host.trim().replace(/\/+$/, '');
  if (!trimmed) return 'http://joint1.local';
  if (/^https?:\/\//i.test(trimmed)) return trimmed;
  return `http://${trimmed}`;
}

export type TelemetryListener = (packet: Esp32TelemetryPacket) => void;
export type StateListener = (state: HardwareConnectionState, error?: string | null) => void;

/**
 * ESP32-C6 communication bridge compatible with Multimodal-Cycloidal-Robot
 * Firmware/Joint1_ESP32C6_AS5600/Joint1_ESP32C6_AS5600.ino:
 *   - USB Web Serial (115200 baud, ~33 Hz JSON lines, 'j' toggle, 'z' zero, 't' test, JSON motor cmds)
 *   - Wi-Fi HTTP polling (GET /status with /angle fallback, POST /api/zero)
 */
export class Esp32HardwareBridge {
  private state: HardwareConnectionState = 'disconnected';
  private activeTransport: 'serial' | 'wifi' | null = null;
  private serialPort: WebSerialPort | null = null;
  private serialReader: ReadableStreamDefaultReader<Uint8Array> | null = null;
  private serialActive = false;
  private serialLineBuf = '';
  private wifiBaseUrl: string | null = null;
  private wifiTimer: number | null = null;
  private wifiAbort: AbortController | null = null;
  private wifiStatusSupported = true;
  private readonly encoder = new TextEncoder();
  private telemetryListeners = new Set<TelemetryListener>();
  private stateListeners = new Set<StateListener>();

  getState(): HardwareConnectionState {
    return this.state;
  }

  getActiveTransport(): 'serial' | 'wifi' | null {
    return this.activeTransport;
  }

  getSerialPortLabel(): string | null {
    if (!this.serialPort) return null;
    try {
      const info = this.serialPort.getInfo();
      if (info.usbVendorId !== undefined && info.usbProductId !== undefined) {
        return `VID:${info.usbVendorId.toString(16).toUpperCase()} PID:${info.usbProductId.toString(16).toUpperCase()}`;
      }
    } catch {
      // Ignore
    }
    return 'Serial Port';
  }

  onTelemetry(listener: TelemetryListener): () => void {
    this.telemetryListeners.add(listener);
    return () => this.telemetryListeners.delete(listener);
  }

  onStateChange(listener: StateListener): () => void {
    this.stateListeners.add(listener);
    return () => this.stateListeners.delete(listener);
  }

  private emitState(state: HardwareConnectionState, error: string | null = null): void {
    this.state = state;
    for (const l of this.stateListeners) l(state, error);
  }

  private emitTelemetry(pkt: Esp32TelemetryPacket): void {
    for (const l of this.telemetryListeners) l(pkt);
  }

  async connectSerial(): Promise<void> {
    if (!isWebSerialSupported()) {
      this.emitState('error', 'Web Serial API is not supported in this browser (use Chrome or Edge).');
      return;
    }
    if (this.serialActive) return;
    await this.disconnect();

    const nav = navigator as NavigatorWithSerial;
    try {
      const port = await nav.serial!.requestPort();
      this.serialPort = port;
      this.activeTransport = 'serial';
      this.emitState('connecting', null);

      // Open without bufferSize — ESP32-C6 native USB CDC compatibility
      await port.open({ baudRate: 115200 });
      this.serialActive = true;

      // Wait ~2 s for ESP32-C6 USB-CDC DTR boot reset before toggling JSON stream
      await new Promise((resolve) => setTimeout(resolve, 2000));
      if (!this.serialActive) return;

      await this.writeSerialRaw('j\n').catch(() => {
        // Non-fatal: firmware may already be streaming JSON
      });

      void this.readSerialLoop();
    } catch (err) {
      const name = err instanceof Error ? err.name : '';
      const msg =
        name === 'NetworkError'
          ? 'Port in use — close Serial Monitor first'
          : err instanceof Error
            ? err.message
            : String(err);
      this.serialActive = false;
      this.activeTransport = null;
      if (this.serialPort) {
        try {
          await this.serialPort.close();
        } catch {
          // Ignore
        }
        this.serialPort = null;
      }
      this.emitState('error', msg);
    }
  }

  private async readSerialLoop(): Promise<void> {
    const decoder = new TextDecoder();
    try {
      while (this.serialPort && this.serialPort.readable && this.serialActive) {
        this.serialReader = this.serialPort.readable.getReader();
        try {
          while (this.serialActive) {
            const { value, done } = await this.serialReader.read();
            if (done) break;
            if (!value || value.length === 0) continue;

            this.serialLineBuf += decoder.decode(value, { stream: true });
            const lines = this.serialLineBuf.split('\n');
            this.serialLineBuf = lines.pop() ?? '';

            for (const line of lines) {
              const pkt = parseTelemetryLine(line);
              if (pkt) {
                if (this.state !== 'connected') {
                  this.emitState('connected', null);
                }
                this.emitTelemetry(pkt);
              }
            }
          }
        } finally {
          try {
            this.serialReader?.releaseLock();
          } catch {
            // Ignore
          }
          this.serialReader = null;
        }
      }
    } catch (err) {
      if (this.serialActive) {
        this.emitState('error', err instanceof Error ? err.message : String(err));
      }
    } finally {
      if (this.serialActive) {
        this.serialActive = false;
        this.activeTransport = null;
        this.emitState('disconnected', null);
      }
    }
  }

  async connectWifi(host: string, intervalMs = 50): Promise<void> {
    await this.disconnect();
    this.wifiBaseUrl = normalizeWifiBaseUrl(host);
    this.wifiStatusSupported = true;
    this.activeTransport = 'wifi';
    this.emitState('connecting', null);

    let inFlight = false;
    const poll = async () => {
      if (!this.wifiBaseUrl || this.activeTransport !== 'wifi' || inFlight) return;
      inFlight = true;
      const controller = new AbortController();
      this.wifiAbort = controller;
      try {
        const endpoint = this.wifiStatusSupported ? '/status' : '/angle';
        const res = await fetch(`${this.wifiBaseUrl}${endpoint}`, {
          signal: controller.signal,
        });
        if (res.status === 404 && this.wifiStatusSupported) {
          this.wifiStatusSupported = false;
          inFlight = false;
          return;
        }
        if (!res.ok) {
          throw new Error(`HTTP ${res.status} from ${this.wifiBaseUrl}${endpoint}`);
        }
        const json: unknown = await res.json();
        const pkt = parseTelemetryObject(json);
        if (pkt) {
          if (this.state !== 'connected') this.emitState('connected', null);
          this.emitTelemetry(pkt);
        }
      } catch (err) {
        if (err instanceof Error && err.name === 'AbortError') return;
        this.emitState(
          'error',
          `Cannot reach ${this.wifiBaseUrl}: ${err instanceof Error ? err.message : String(err)}`,
        );
      } finally {
        inFlight = false;
      }
    };

    void poll();
    this.wifiTimer = window.setInterval(() => {
      void poll();
    }, intervalMs);
  }

  async disconnect(): Promise<void> {
    // Stop Wi-Fi polling
    if (this.wifiTimer !== null) {
      window.clearInterval(this.wifiTimer);
      this.wifiTimer = null;
    }
    if (this.wifiAbort) {
      this.wifiAbort.abort();
      this.wifiAbort = null;
    }
    this.wifiBaseUrl = null;

    // Stop Web Serial stream
    const wasSerial = this.serialActive;
    this.serialActive = false;
    if (this.serialReader) {
      try {
        await this.serialReader.cancel();
      } catch {
        // Ignore
      }
      this.serialReader = null;
    }
    if (this.serialPort) {
      if (wasSerial) {
        // Restore human-readable mode on ESP32 before closing
        await this.writeSerialRaw('j\n').catch(() => {
          // Ignore
        });
      }
      try {
        await this.serialPort.close();
      } catch {
        // Ignore
      }
      this.serialPort = null;
    }
    this.serialLineBuf = '';
    this.activeTransport = null;
    if (this.state !== 'disconnected') {
      this.emitState('disconnected', null);
    }
  }

  private async writeSerialRaw(text: string): Promise<void> {
    if (!this.serialPort || !this.serialPort.writable) {
      throw new Error('Serial port is not writable.');
    }
    const writer = this.serialPort.writable.getWriter();
    try {
      await writer.write(this.encoder.encode(text));
    } finally {
      writer.releaseLock();
    }
  }

  private async sendSerialJson(payload: Record<string, unknown>): Promise<void> {
    if (!this.serialActive) return;
    await this.writeSerialRaw(`${JSON.stringify(payload)}\n`);
  }

  async sendMotorMode(mode: HardwareMotorMode): Promise<void> {
    await this.sendSerialJson({ mode });
  }

  async sendContinuousRpm(rpm: number): Promise<void> {
    await this.sendSerialJson({ mode: 'continuous', rpm });
  }

  async sendSetpointDeg(deg: number): Promise<void> {
    await this.sendSerialJson({ setpoint: Math.round(deg * 100) / 100 });
  }

  async sendPidGains(kp: number, ki: number, kd: number): Promise<void> {
    await this.sendSerialJson({ kp, ki, kd });
  }

  async toggleOpenLoopTest(): Promise<void> {
    if (!this.serialActive) return;
    await this.writeSerialRaw('t\n');
  }

  async sendHardwareZero(): Promise<void> {
    if (this.activeTransport === 'serial' && this.serialActive) {
      await this.writeSerialRaw('z\n');
    } else if (this.activeTransport === 'wifi' && this.wifiBaseUrl) {
      await fetch(`${this.wifiBaseUrl}/api/zero`, { method: 'POST' });
    }
  }
}

export const esp32Bridge = new Esp32HardwareBridge();
