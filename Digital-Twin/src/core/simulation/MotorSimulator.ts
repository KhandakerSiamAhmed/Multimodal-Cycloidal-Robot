import {
  computeJointOutput,
  isJointConfigured,
} from '../kinematics/KinematicsEngine';
import {
  defaultTransmissionModel,
  type ITransmissionModel,
} from '../transmission/TransmissionModel';
import type { JointDef, TransmissionDef } from '../types';

export interface MotorStepResult {
  motorAngleRad: number;
  isRunning: boolean;
  limitWarning: string | null;
  outputAngleRad: number;
  outputVelocityRadPerSec: number;
}

export function stepJointMotor(
  joint: JointDef,
  transmissions: Record<string, TransmissionDef>,
  isRunning: boolean,
  dtSec: number,
  model: ITransmissionModel = defaultTransmissionModel,
): MotorStepResult {
  const current = computeJointOutput(joint, transmissions, model);
  if (!isRunning || dtSec <= 0 || !isJointConfigured(joint, transmissions)) {
    return {
      motorAngleRad: joint.motorAngleRad,
      isRunning: false,
      limitWarning: null,
      outputAngleRad: current.outputAngleRad,
      outputVelocityRadPerSec: current.outputVelocityRadPerSec,
    };
  }

  const tx = joint.transmissionId ? transmissions[joint.transmissionId] : undefined;
  if (!tx) {
    return {
      motorAngleRad: joint.motorAngleRad,
      isRunning: false,
      limitWarning: null,
      outputAngleRad: 0,
      outputVelocityRadPerSec: 0,
    };
  }

  let nextMotorAngle = joint.motorAngleRad + joint.motorVelocityRadPerSec * dtSec;
  const rawOut = model.apply({
    motorAngleRad: nextMotorAngle,
    motorVelocityRadPerSec: joint.motorVelocityRadPerSec,
    ratio: tx.ratio,
    direction: joint.direction,
    zeroOffsetRad: joint.zeroOffset,
  });

  if (joint.limits != null) {
    if (rawOut.outputAngleRad < joint.limits.min) {
      nextMotorAngle = model.invertOutputAngle(joint.limits.min, {
        ratio: tx.ratio,
        direction: joint.direction,
        zeroOffsetRad: joint.zeroOffset,
      });
      return {
        motorAngleRad: nextMotorAngle,
        isRunning: false,
        limitWarning: `Stopped at min limit (${((joint.limits.min * 180) / Math.PI).toFixed(1)}°)`,
        outputAngleRad: joint.limits.min,
        outputVelocityRadPerSec: 0,
      };
    }
    if (rawOut.outputAngleRad > joint.limits.max) {
      nextMotorAngle = model.invertOutputAngle(joint.limits.max, {
        ratio: tx.ratio,
        direction: joint.direction,
        zeroOffsetRad: joint.zeroOffset,
      });
      return {
        motorAngleRad: nextMotorAngle,
        isRunning: false,
        limitWarning: `Stopped at max limit (${((joint.limits.max * 180) / Math.PI).toFixed(1)}°)`,
        outputAngleRad: joint.limits.max,
        outputVelocityRadPerSec: 0,
      };
    }
  }

  return {
    motorAngleRad: nextMotorAngle,
    isRunning: true,
    limitWarning: null,
    outputAngleRad: rawOut.outputAngleRad,
    outputVelocityRadPerSec: rawOut.outputVelocityRadPerSec,
  };
}
