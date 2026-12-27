import { describe, expect, it } from 'vitest';
import {
  BlackBoxTransmissionModel,
  radPerSecToRpm,
  rpmToRadPerSec,
  wrapAngleDeg,
} from './TransmissionModel';

const DEG = Math.PI / 180;
const model = new BlackBoxTransmissionModel();

describe('BlackBoxTransmissionModel', () => {
  it('applies Base 11:1 reduction accurately', () => {
    const out = model.apply({
      motorAngleRad: 360 * DEG,
      motorVelocityRadPerSec: 110 * DEG,
      ratio: 11,
      direction: 1,
      zeroOffsetRad: 0,
    });
    expect(out.outputAngleRad / DEG).toBeCloseTo(360 / 11, 4);
    expect(out.outputVelocityRadPerSec / DEG).toBeCloseTo(10, 4);
  });

  it('applies Shoulder 22:1 reduction accurately (360° motor -> 16.3636° out)', () => {
    const out = model.apply({
      motorAngleRad: 360 * DEG,
      motorVelocityRadPerSec: 220 * DEG,
      ratio: 22,
      direction: 1,
      zeroOffsetRad: 0,
    });
    expect(out.outputAngleRad / DEG).toBeCloseTo(16.363636, 4);
    expect(out.outputVelocityRadPerSec / DEG).toBeCloseTo(10, 4);
  });

  it('applies direction sign, zero offset, and round-trips invertOutputAngle', () => {
    const params = { ratio: 22, direction: -1 as const, zeroOffsetRad: 15 * DEG };
    const motorIn = 440 * DEG;
    const out = model.apply({
      motorAngleRad: motorIn,
      motorVelocityRadPerSec: 44 * DEG,
      ...params,
    });
    expect(out.outputAngleRad / DEG).toBeCloseTo(-20 + 15, 6);
    expect(out.outputVelocityRadPerSec / DEG).toBeCloseTo(-2, 6);
    expect(model.invertOutputAngle(out.outputAngleRad, params) / DEG).toBeCloseTo(440, 6);
  });

  it('preserves continuous unwrapped angle and wraps only for display', () => {
    const out = model.apply({
      motorAngleRad: 7200 * DEG,
      motorVelocityRadPerSec: 0,
      ratio: 11,
      direction: 1,
      zeroOffsetRad: 0,
    });
    expect(out.outputAngleRad / DEG).toBeCloseTo(7200 / 11, 4);
    expect(wrapAngleDeg(370)).toBeCloseTo(10, 6);
    expect(wrapAngleDeg(-190)).toBeCloseTo(170, 6);
  });

  it('rejects non-positive or non-finite ratios', () => {
    expect(() =>
      model.apply({
        motorAngleRad: 0,
        motorVelocityRadPerSec: 0,
        ratio: 0,
        direction: 1,
        zeroOffsetRad: 0,
      }),
    ).toThrow(/ratio/i);
  });

  it('converts motor speed accurately between rad/s and RPM', () => {
    expect(radPerSecToRpm(Math.PI / 2)).toBeCloseTo(15, 6);
    expect(rpmToRadPerSec(15)).toBeCloseTo(Math.PI / 2, 6);
    expect(radPerSecToRpm(rpmToRadPerSec(-33.5))).toBeCloseTo(-33.5, 6);
    expect(rpmToRadPerSec(0)).toBe(0);
  });
});
