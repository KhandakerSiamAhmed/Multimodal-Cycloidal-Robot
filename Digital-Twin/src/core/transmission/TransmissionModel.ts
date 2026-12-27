export interface TransmissionInput {
  motorAngleRad: number;
  motorVelocityRadPerSec: number;
  ratio: number; // positive reduction ratio R
  direction: 1 | -1;
  zeroOffsetRad: number;
}

export interface TransmissionOutput {
  outputAngleRad: number;
  outputVelocityRadPerSec: number;
}

/**
 * Extension point for transmission models. Future models (backlash, compliance,
 * friction) can implement this interface without changing FK or UI code.
 */
export interface ITransmissionModel {
  readonly kind: string;
  apply(input: TransmissionInput): TransmissionOutput;
  invertOutputAngle(
    outputAngleRad: number,
    params: { ratio: number; direction: 1 | -1; zeroOffsetRad: number },
  ): number;
}

function assertValidRatio(ratio: number): void {
  if (!Number.isFinite(ratio) || ratio <= 0) {
    throw new Error(`Transmission ratio must be a positive finite number (got ${ratio}).`);
  }
}

export class BlackBoxTransmissionModel implements ITransmissionModel {
  readonly kind = 'black_box';

  apply(input: TransmissionInput): TransmissionOutput {
    assertValidRatio(input.ratio);
    return {
      outputAngleRad: input.direction * (input.motorAngleRad / input.ratio) + input.zeroOffsetRad,
      outputVelocityRadPerSec: input.direction * (input.motorVelocityRadPerSec / input.ratio),
    };
  }

  invertOutputAngle(
    outputAngleRad: number,
    params: { ratio: number; direction: 1 | -1; zeroOffsetRad: number },
  ): number {
    assertValidRatio(params.ratio);
    return params.direction * params.ratio * (outputAngleRad - params.zeroOffsetRad);
  }
}

export const defaultTransmissionModel: ITransmissionModel = new BlackBoxTransmissionModel();

/** Wraps an angle in degrees to [-180, 180) for display only. */
export function wrapAngleDeg(deg: number): number {
  const mod = ((deg + 180) % 360 + 360) % 360;
  return mod - 180;
}

/** Converts angular velocity from rad/s to RPM. */
export function radPerSecToRpm(radPerSec: number): number {
  return (radPerSec * 30) / Math.PI;
}

/** Converts angular velocity from RPM to rad/s. */
export function rpmToRadPerSec(rpm: number): number {
  return (rpm * Math.PI) / 30;
}
