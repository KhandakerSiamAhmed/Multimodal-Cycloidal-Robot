import type { JointId } from '../core/types';

/**
 * Hardware communication boundary for ESP32-C6 joint nodes (AS5600 encoder + TMC2209/TB6600).
 * The digital twin simulator always runs standalone without hardware attached.
 */
export type HardwareConnectionState = 'disconnected' | 'connecting' | 'connected' | 'error';
export type HardwareTransport = 'serial' | 'wifi';
export type HardwareEncoderSide = 'motor' | 'output';
export type HardwareMotorMode = 'continuous' | 'pid';

export interface JointFeedback {
  jointId: JointId;
  encoderAngleRad: number;
  velocityRadPerSec: number;
  timestampMs: number;
}

export interface MotorCommand {
  jointId: JointId;
  targetAngleRad?: number;
  targetVelocityRadPerSec?: number;
}

/**
 * Telemetry packet matching Joint1_ESP32C6_AS5600.ino JSON output
 * over both USB Serial (115200 baud, ~33 Hz) and Wi-Fi HTTP (/status, /angle).
 */
export interface Esp32TelemetryPacket {
  joint1?: number;
  joint2?: number;
  joint3?: number;
  joint4?: number;
  cumulative?: number;
  speedRpm?: number;
  cmdRpm?: number;
  dirPin?: number;
  raw?: number;
  agc?: number;
  magnetDetected?: boolean;
  magnetWeak?: boolean;
  magnetStrong?: boolean;
  status?: string;
  rssi?: number;
  timestampMs: number;
}

export interface HardwareInterface {
  readonly state: HardwareConnectionState;
  connect(endpoint: string): Promise<void>;
  disconnect(): Promise<void>;
  sendCommand(command: MotorCommand): Promise<void>;
  onFeedback(listener: (feedback: JointFeedback) => void): () => void;
}

// Minimal browser Web Serial API typings (zero extra npm dependencies)
export interface WebSerialPortInfo {
  usbVendorId?: number;
  usbProductId?: number;
}

export interface WebSerialPort {
  readable: ReadableStream<Uint8Array> | null;
  writable: WritableStream<Uint8Array> | null;
  open(options: { baudRate: number }): Promise<void>;
  close(): Promise<void>;
  getInfo(): WebSerialPortInfo;
}

export interface NavigatorWithSerial extends Navigator {
  serial?: {
    requestPort(): Promise<WebSerialPort>;
  };
}
