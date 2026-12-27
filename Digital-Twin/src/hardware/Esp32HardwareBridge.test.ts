import { describe, expect, it } from 'vitest';
import { computeJointOutput } from '../core/kinematics/KinematicsEngine';
import { createInitialState, useAppStore } from '../state/useAppStore';
import {
  normalizeWifiBaseUrl,
  parseTelemetryLine,
  parseTelemetryObject,
} from './Esp32HardwareBridge';

const DEG = Math.PI / 180;

describe('Esp32HardwareBridge telemetry parsing', () => {
  it('parses full USB Serial /status JSON lines from Joint1_ESP32C6_AS5600.ino', () => {
    const line =
      '{"joint1":142.35,"speed_rpm":12.50,"cmd_rpm":15.00,"dir_pin":1,"cumulative":502.35,"raw":1620,"agc":118,"magnet_detected":true,"magnet_weak":false,"magnet_strong":false,"status":"Optimal","rssi":-54}';
    const pkt = parseTelemetryLine(line, 1000);
    expect(pkt).toEqual({
      joint1: 142.35,
      joint2: undefined,
      joint3: undefined,
      joint4: undefined,
      cumulative: 502.35,
      speedRpm: 12.5,
      cmdRpm: 15,
      dirPin: 1,
      raw: 1620,
      agc: 118,
      magnetDetected: true,
      magnetWeak: false,
      magnetStrong: false,
      status: 'Optimal',
      rssi: -54,
      timestampMs: 1000,
    });
  });

  it('parses minimal /angle JSON response', () => {
    const pkt = parseTelemetryObject({ joint1: 88.2 }, 2000);
    expect(pkt?.joint1).toBe(88.2);
    expect(pkt?.cumulative).toBeUndefined();
    expect(pkt?.timestampMs).toBe(2000);
  });

  it('ignores non-JSON banners, malformed lines, and ACKs without angle fields', () => {
    expect(parseTelemetryLine('[Joint 1] Angle:  12.34 deg | CmdRPM: 0.00')).toBeNull();
    expect(parseTelemetryLine('{bad json')).toBeNull();
    expect(parseTelemetryLine('{"status":"ok","message":"Zero calibrated"}')).toBeNull();
    expect(parseTelemetryLine('')).toBeNull();
  });

  it('normalizes Wi-Fi base URLs cleanly', () => {
    expect(normalizeWifiBaseUrl('joint1.local')).toBe('http://joint1.local');
    expect(normalizeWifiBaseUrl('192.168.1.50/')).toBe('http://192.168.1.50');
    expect(normalizeWifiBaseUrl('http://192.168.1.50:8080/')).toBe('http://192.168.1.50:8080');
  });
});

describe('Store hardware telemetry mapping', () => {
  it('maps AS5600 cumulative angle through motor ratio (11:1) and applies soft zero', () => {
    const init = createInitialState();
    useAppStore.setState({
      ...init,
      hardwareTargetJoint: 'J1',
      hardwareEncoderSide: 'motor',
      hardwareSoftZeroDeg: null,
      joints: {
        ...init.joints,
        J1: {
          ...init.joints.J1,
          status: 'verified',
          parentComponentId: 'p',
          childComponentId: 'c',
          axis: [0, 1, 0],
          direction: 1,
          zeroOffset: 0,
          limits: null,
        },
        J2: {
          ...init.joints.J2,
          status: 'verified',
          parentComponentId: 'p',
          childComponentId: 'c',
          axis: [1, 0, 0],
          direction: 1,
          zeroOffset: 0,
          limits: null,
        },
      },
    });

    // Motor-side encoder: 360° cumulative -> 32.7273° output on J1 (11:1)
    useAppStore.getState().applyHardwareTelemetry({
      joint1: 0,
      cumulative: 360,
      timestampMs: 1,
    });
    let s = useAppStore.getState();
    expect(s.joints.J1.motorAngleRad / DEG).toBeCloseTo(360, 4);
    expect(computeJointOutput(s.joints.J1, s.transmissions).outputAngleRad / DEG).toBeCloseTo(
      360 / 11,
      4,
    );

    // Apply soft zero at 100°: 460° -> 360° effective motor angle
    s.setHardwareSoftZero(100);
    s.applyHardwareTelemetry({ joint1: 100, cumulative: 460, timestampMs: 2 });
    s = useAppStore.getState();
    expect(s.joints.J1.motorAngleRad / DEG).toBeCloseTo(360, 4);
    expect(computeJointOutput(s.joints.J1, s.transmissions).outputAngleRad / DEG).toBeCloseTo(
      360 / 11,
      4,
    );

    // Output-side encoder on J2 (22:1): 45° cumulative -> 45° output, 990° motor
    s.clearHardwareSoftZero();
    s.setHardwareTargetJoint('J2');
    s.setHardwareEncoderSide('output');
    s.applyHardwareTelemetry({ joint1: 45, cumulative: 45, timestampMs: 3 });
    s = useAppStore.getState();
    expect(s.joints.J2.motorAngleRad / DEG).toBeCloseTo(990, 4);
    expect(computeJointOutput(s.joints.J2, s.transmissions).outputAngleRad / DEG).toBeCloseTo(
      45,
      4,
    );
  });
});
