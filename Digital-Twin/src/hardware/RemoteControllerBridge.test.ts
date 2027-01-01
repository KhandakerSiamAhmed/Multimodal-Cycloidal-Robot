import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { describe, expect, it, beforeEach } from 'vitest';
import {
  computeWsAcceptKey,
  decodeWsFrames,
  encodeWsControlFrame,
  encodeWsTextFrame,
} from '../../scripts/remoteBridgePlugin.mjs';
import { buildPlacementsFromManifest, validateManifest } from '../cad/CadImportManager';
import {
  applyRemoteCommandToStore,
  buildTwinStateSnapshot,
  parseRemoteCommand,
} from './RemoteControllerBridge';
import { createInitialState, useAppStore } from '../state/useAppStore';

function encodeMaskedClientTextFrame(text: string): Buffer {
  const payload = Buffer.from(text, 'utf8');
  const mask = Buffer.from([0x12, 0x34, 0x56, 0x78]);
  let header: Buffer;
  if (payload.length < 126) {
    header = Buffer.allocUnsafe(2);
    header[0] = 0x81;
    header[1] = 0x80 | payload.length;
  } else {
    header = Buffer.allocUnsafe(4);
    header[0] = 0x81;
    header[1] = 0x80 | 126;
    header.writeUInt16BE(payload.length, 2);
  }
  const masked = Buffer.allocUnsafe(payload.length);
  for (let i = 0; i < payload.length; i++) {
    masked[i] = payload[i] ^ mask[i & 3];
  }
  return Buffer.concat([header, mask, masked]);
}

describe('remoteBridgePlugin RFC 6455 helpers', () => {
  it('computes standard RFC 6455 Sec-WebSocket-Accept key', () => {
    // Official RFC 6455 Section 1.3 test vector
    expect(computeWsAcceptKey('dGhlIHNhbXBsZSBub25jZQ==')).toBe(
      's3pPLMBiTxaQ9kYGzzhZRbK+xOo=',
    );
  });

  it('round-trips short and extended (>125B) masked and unmasked frames', () => {
    const shortText = '{"type":"ping","t":123}';
    const serverFrame = encodeWsTextFrame(shortText);
    const d1 = decodeWsFrames(serverFrame);
    expect(d1.frames).toHaveLength(1);
    expect(d1.frames[0].opcode).toBe(0x1);
    expect(d1.frames[0].payload.toString('utf8')).toBe(shortText);
    expect(d1.remaining.length).toBe(0);

    const longText = JSON.stringify({ type: 'state', pad: 'x'.repeat(300) });
    const maskedLong = encodeMaskedClientTextFrame(longText);
    // Split mid-frame to verify partial chunk buffering
    const partA = maskedLong.subarray(0, 40);
    const partB = maskedLong.subarray(40);
    const rA = decodeWsFrames(partA);
    expect(rA.frames).toHaveLength(0);
    expect(rA.remaining.length).toBe(40);

    const rB = decodeWsFrames(Buffer.concat([rA.remaining, partB]));
    expect(rB.frames).toHaveLength(1);
    expect(rB.frames[0].payload.toString('utf8')).toBe(longText);
    expect(rB.remaining.length).toBe(0);
  });

  it('encodes pong control frames', () => {
    const pong = encodeWsControlFrame(0xa, Buffer.from('hi'));
    const decoded = decodeWsFrames(pong);
    expect(decoded.frames).toHaveLength(1);
    expect(decoded.frames[0].opcode).toBe(0xa);
    expect(decoded.frames[0].payload.toString('utf8')).toBe('hi');
  });
});

describe('parseRemoteCommand', () => {
  it('parses every valid robot-remote-v1 command type', () => {
    expect(parseRemoteCommand('{"type":"fk_joint","joint":"J2","deg":-25.5}')).toEqual({
      type: 'fk_joint',
      joint: 'J2',
      deg: -25.5,
    });
    expect(parseRemoteCommand({ type: 'fk_all', j1: 10, j3: -45 })).toEqual({
      type: 'fk_all',
      j1: 10,
      j2: undefined,
      j3: -45,
      j4: undefined,
    });
    expect(parseRemoteCommand({ type: 'fk_vel', joint: 'J1', rpm: 12, run: true })).toEqual({
      type: 'fk_vel',
      joint: 'J1',
      rpm: 12,
      run: true,
    });
    expect(
      parseRemoteCommand({
        type: 'ik_target',
        x: 200,
        y: -150,
        z: 180,
        pitchMode: 'fixed',
        pitchDeg: -90,
        branch: 1,
      }),
    ).toEqual({
      type: 'ik_target',
      x: 200,
      y: -150,
      z: 180,
      pitchMode: 'fixed',
      pitchDeg: -90,
      branch: 1,
    });
    expect(parseRemoteCommand({ type: 'ik_nudge', dx: 10, dy: 0, dz: -5 })).toEqual({
      type: 'ik_nudge',
      dx: 10,
      dy: 0,
      dz: -5,
    });
    expect(parseRemoteCommand({ type: 'j4_lock', enabled: true, deg: 0 })).toEqual({
      type: 'j4_lock',
      enabled: true,
      deg: 0,
    });
    expect(parseRemoteCommand({ type: 'estop' })).toEqual({ type: 'estop' });
    expect(parseRemoteCommand({ type: 'home' })).toEqual({ type: 'home' });
    expect(parseRemoteCommand({ type: 'ping', t: 42 })).toEqual({ type: 'ping', t: 42 });
  });

  it('rejects malformed or out-of-contract payloads', () => {
    expect(parseRemoteCommand('not json')).toBeNull();
    expect(parseRemoteCommand('[]')).toBeNull();
    expect(parseRemoteCommand({ type: 'fk_joint', joint: 'J9', deg: 10 })).toBeNull();
    expect(parseRemoteCommand({ type: 'fk_joint', joint: 'J1', deg: NaN })).toBeNull();
    expect(parseRemoteCommand({ type: 'fk_all' })).toBeNull();
    expect(parseRemoteCommand({ type: 'ik_nudge', dx: 0, dy: 0, dz: 0 })).toBeNull();
    expect(parseRemoteCommand({ type: 'j4_lock', enabled: 'yes' })).toBeNull();
    expect(parseRemoteCommand({ type: 'unknown' })).toBeNull();
  });
});

describe('applyRemoteCommandToStore & buildTwinStateSnapshot', () => {
  beforeEach(() => {
    const dir = path.dirname(fileURLToPath(import.meta.url));
    const manifestPath = path.resolve(
      dir,
      '../../public/models/current_assembly/rev_C/manifest.json',
    );
    const manifest = validateManifest(JSON.parse(fs.readFileSync(manifestPath, 'utf8')));
    const built = buildPlacementsFromManifest(manifest);

    useAppStore.setState({
      ...createInitialState(),
      cadStatus: 'loaded',
      manifest,
      rootComponentIds: built.rootIds,
      childrenByParent: built.childrenByParent,
      components: built.placements,
    });
    useAppStore.getState().applyDefaultRevAJointsIfUnconfigured();
    useAppStore.getState().setIkEnabled(true);
  });

  it('applies FK joint, E-Stop, Home, and emits consistent state snapshot', () => {
    applyRemoteCommandToStore({ type: 'fk_joint', joint: 'J1', deg: 30 }, useAppStore.getState());
    let snap = buildTwinStateSnapshot(useAppStore.getState(), 1000);
    expect(snap.type).toBe('state');
    expect(snap.protocol).toBe('robot-remote-v1');
    expect(snap.joints.J1.deg).toBeCloseTo(30, 1);
    expect(snap.tcpMm).not.toBeNull();

    applyRemoteCommandToStore(
      { type: 'fk_vel', joint: 'J1', rpm: 15, run: true },
      useAppStore.getState(),
    );
    expect(useAppStore.getState().runningJoints.J1).toBe(true);

    applyRemoteCommandToStore({ type: 'estop' }, useAppStore.getState());
    expect(useAppStore.getState().runningJoints.J1).toBe(false);

    applyRemoteCommandToStore({ type: 'home' }, useAppStore.getState());
    snap = buildTwinStateSnapshot(useAppStore.getState(), 1001);
    expect(snap.joints.J1.deg).toBeCloseTo(0, 1);
  });

  it('applies ik_target and ik_nudge in mm on rev_C 4-DOF arm', () => {
    const startSnap = buildTwinStateSnapshot(useAppStore.getState(), 1000);
    expect(startSnap.tcpMm).not.toBeNull();
    const [tx, ty, tz] = startSnap.tcpMm!;

    applyRemoteCommandToStore(
      {
        type: 'ik_target',
        x: tx,
        y: ty,
        z: tz + 15,
        pitchMode: 'fixed',
        pitchDeg: 0,
        branch: 0,
      },
      useAppStore.getState(),
    );
    const s1 = useAppStore.getState();
    expect(s1.ikPitchMode).toBe('fixed');
    expect(s1.ikTargetPitchDeg).toBe(0);
    expect(s1.ikBranchPreference).toBe(0);
    expect(s1.ikTargetWorld).not.toBeNull();
    expect(s1.ikTargetWorld![2]).toBeCloseTo((tz + 15) / 1000, 2);

    const beforeNudgeZ = s1.ikTargetWorld![2];
    applyRemoteCommandToStore({ type: 'ik_nudge', dx: 0, dy: 0, dz: -5 }, s1);
    const s2 = useAppStore.getState();
    expect(s2.ikTargetWorld![2]).toBeCloseTo(beforeNudgeZ - 0.005, 2);
  });
});
