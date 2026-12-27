import { describe, expect, it } from 'vitest';
import { stepJointMotor } from './MotorSimulator';
import type { JointDef, TransmissionDef } from '../types';

const DEG = Math.PI / 180;
const transmissions: Record<string, TransmissionDef> = {
  TX_BASE: { id: 'TX_BASE', name: 'Base 11:1', ratio: 11, verified: true },
};

function makeJoint(overrides: Partial<JointDef> = {}): JointDef {
  return {
    id: 'J1',
    name: 'Base',
    status: 'verified',
    parentComponentId: 'p',
    childComponentId: 'c',
    origin: { position: [0, 0, 0], rotation: [0, 0, 0, 1] },
    axis: [0, 0, 1],
    limits: null,
    zeroOffset: 0,
    direction: 1,
    transmissionId: 'TX_BASE',
    motorAngleRad: 0,
    motorVelocityRadPerSec: 110 * DEG,
    ...overrides,
  };
}

describe('stepJointMotor', () => {
  it('integrates continuously when limits are null', () => {
    const j = makeJoint({ motorAngleRad: 5000 * DEG, limits: null });
    const res = stepJointMotor(j, transmissions, true, 1.0);
    expect(res.isRunning).toBe(true);
    expect(res.limitWarning).toBeNull();
    expect(res.motorAngleRad / DEG).toBeCloseTo(5110, 4);
    expect(res.outputAngleRad / DEG).toBeCloseTo(5110 / 11, 4);
  });

  it('clamps to max limit, stops motor, and returns warning', () => {
    const j = makeJoint({
      motorAngleRad: 11 * 44 * DEG,
      motorVelocityRadPerSec: 110 * DEG,
      limits: { min: -45 * DEG, max: 45 * DEG },
    });
    const res = stepJointMotor(j, transmissions, true, 0.5);
    expect(res.isRunning).toBe(false);
    expect(res.outputAngleRad / DEG).toBeCloseTo(45, 4);
    expect(res.limitWarning).toMatch(/max limit/i);
  });

  it('does not advance stopped or unconfigured joints', () => {
    const j = makeJoint({ motorAngleRad: 10 * DEG });
    expect(stepJointMotor(j, transmissions, false, 1.0).motorAngleRad).toBeCloseTo(10 * DEG, 6);

    const uncfg = makeJoint({ status: 'unconfigured', motorAngleRad: 10 * DEG });
    const res = stepJointMotor(uncfg, transmissions, true, 1.0);
    expect(res.isRunning).toBe(false);
    expect(res.motorAngleRad).toBeCloseTo(10 * DEG, 6);
  });
});
