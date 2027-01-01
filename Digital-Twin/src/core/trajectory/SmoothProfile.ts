import type { JointId, PickPlaceMotionLimits } from '../types';

/** Peak first derivative ds/du of the septic profile at u = 0.5 (140 / 64). */
export const SEPTIC_MAX_DS = 2.1875;

/** Peak magnitude of second derivative d²s/du² of the septic profile at u = 0.5 ± 1/(2√5). */
export const SEPTIC_MAX_D2S = 7.513191962727894;

/** Peak magnitude of third derivative d³s/du³ of the septic profile at u = 0.5 (105 / 2). */
export const SEPTIC_MAX_D3S = 52.5;

export interface SepticProfileSample {
  s: number;
  ds: number;
  d2s: number;
  d3s: number;
}

/**
 * Evaluates the 7th-order (septic) C³ minimum-jerk time-scaling polynomial:
 *   s(u) = 35u⁴ - 84u⁵ + 70u⁶ - 20u⁷,  u ∈ [0, 1]
 *
 * Properties:
 *   s(0) = 0, s(1) = 1
 *   ds(0) = ds(1) = 0     (zero endpoint velocity)
 *   d²s(0) = d²s(1) = 0   (zero endpoint acceleration)
 *   d³s(0) = d³s(1) = 0   (zero endpoint jerk)
 */
export function evaluateSepticProfile(uRaw: number): SepticProfileSample {
  const u = Math.max(0, Math.min(1, uRaw));
  const u2 = u * u;
  const u3 = u2 * u;
  const u4 = u3 * u;
  const om = 1 - u;
  const om2 = om * om;
  const om3 = om2 * om;

  const s = u4 * (35 - 84 * u + 70 * u2 - 20 * u3);
  const ds = 140 * u3 * om3;
  const d2s = 420 * u2 * om2 * (1 - 2 * u);
  const d3s = 840 * u * om * (1 - 5 * u + 5 * u2);

  return { s, ds, d2s, d3s };
}

/**
 * Computes the shortest segment duration T that keeps a septic S-curve profile
 * within output-space velocity, acceleration, and jerk limits for the largest
 * single-joint displacement (in output radians).
 */
export function computeMinimumJerkDuration(
  maxDisplacementRad: number,
  limits: PickPlaceMotionLimits,
  minDurationSec = 0.18,
): number {
  if (!Number.isFinite(maxDisplacementRad) || maxDisplacementRad <= 1e-6) {
    return 0;
  }

  const maxVel = Math.max(limits.maxOutputSpeedRadPerSec, 1e-4);
  const maxAcc = Math.max(limits.maxOutputAccelRadPerSec2, 1e-4);
  const maxJerk = Math.max(limits.maxOutputJerkRadPerSec3, 1e-4);

  const tVel = (SEPTIC_MAX_DS * maxDisplacementRad) / maxVel;
  const tAcc = Math.sqrt((SEPTIC_MAX_D2S * maxDisplacementRad) / maxAcc);
  const tJerk = Math.cbrt((SEPTIC_MAX_D3S * maxDisplacementRad) / maxJerk);

  return Math.max(minDurationSec, tVel, tAcc, tJerk);
}

export interface TrapezoidalProfileSample {
  s: number;
  ds: number;
  d2s: number;
}

export interface TrapezoidalTimingResult {
  durationSec: number;
  accelFraction: number;
  peakVelNorm: number;
  peakAccelNorm: number;
}

/**
 * Computes exact trapezoidal (or triangular, when displacement is too short to reach
 * cruise speed) timing parameters within velocity and acceleration limits.
 */
export function computeTrapezoidalTiming(
  maxDisplacementRad: number,
  limits: PickPlaceMotionLimits,
  minDurationSec = 0.18,
): TrapezoidalTimingResult {
  if (!Number.isFinite(maxDisplacementRad) || maxDisplacementRad <= 1e-6) {
    return { durationSec: 0, accelFraction: 0.5, peakVelNorm: 0, peakAccelNorm: 0 };
  }

  const maxVel = Math.max(limits.maxOutputSpeedRadPerSec, 1e-4);
  const maxAcc = Math.max(limits.maxOutputAccelRadPerSec2, 1e-4);

  const tAccelNominal = maxVel / maxAcc;
  const dRamp = maxVel * tAccelNominal;

  let durationSec: number;
  let accelFraction: number;

  if (maxDisplacementRad > dRamp) {
    const tCruise = (maxDisplacementRad - dRamp) / maxVel;
    durationSec = 2 * tAccelNominal + tCruise;
    accelFraction = tAccelNominal / durationSec;
  } else {
    // Triangular profile (no cruise plateau)
    durationSec = 2 * Math.sqrt(maxDisplacementRad / maxAcc);
    accelFraction = 0.5;
  }

  if (durationSec < minDurationSec) {
    durationSec = minDurationSec;
    accelFraction = Math.max(0.15, Math.min(0.5, accelFraction));
  } else {
    accelFraction = Math.max(1e-4, Math.min(0.5, accelFraction));
  }

  const peakVelNorm = 1 / (1 - accelFraction);
  const peakAccelNorm = 1 / (accelFraction * (1 - accelFraction));

  return { durationSec, accelFraction, peakVelNorm, peakAccelNorm };
}

/**
 * Evaluates a normalized trapezoidal (or triangular when alpha = 0.5) time-scaling
 * profile for u ∈ [0, 1] and ramp fraction alpha ∈ (0, 0.5].
 *
 * Properties:
 *   s(0) = 0, s(1) = 1
 *   ds(0) = ds(1) = 0     (zero endpoint velocity)
 *   ds(u) = 1/(1-alpha)   (constant cruise speed for u ∈ [alpha, 1 - alpha])
 *   d²s(u) = ±aNorm / 0   (piecewise constant accel / cruise / decel)
 */
export function evaluateTrapezoidalProfile(
  uRaw: number,
  alphaRaw: number,
): TrapezoidalProfileSample {
  const u = Math.max(0, Math.min(1, uRaw));
  const alpha = Math.max(1e-4, Math.min(0.5, alphaRaw));
  const vNorm = 1 / (1 - alpha);
  const aNorm = vNorm / alpha;

  if (u <= 0) return { s: 0, ds: 0, d2s: aNorm };
  if (u >= 1) return { s: 1, ds: 0, d2s: -aNorm };

  if (u < alpha) {
    return {
      s: 0.5 * aNorm * u * u,
      ds: aNorm * u,
      d2s: aNorm,
    };
  }

  if (u <= 1 - alpha) {
    return {
      s: 0.5 * alpha * vNorm + vNorm * (u - alpha),
      ds: vNorm,
      d2s: 0,
    };
  }

  const r = 1 - u;
  return {
    s: 1 - 0.5 * aNorm * r * r,
    ds: aNorm * r,
    d2s: -aNorm,
  };
}

/**
 * Computes Fritsch-Carlson monotone cubic Hermite slopes for (xs, ys).
 * Assumes xs is strictly increasing and xs.length === ys.length.
 * Guarantees C¹ continuity with zero overshoot between validated waypoints.
 */
export function computeMonotoneSlopes(xs: number[], ys: number[]): number[] {
  const n = xs.length;
  if (n === 0) return [];
  if (n === 1) return [0];

  const dx: number[] = new Array(n - 1);
  const m: number[] = new Array(n - 1);
  for (let i = 0; i < n - 1; i++) {
    dx[i] = xs[i + 1] - xs[i];
    m[i] = dx[i] > 1e-12 ? (ys[i + 1] - ys[i]) / dx[i] : 0;
  }

  if (n === 2) {
    return [m[0], m[0]];
  }

  const d: number[] = new Array(n).fill(0);
  d[0] = m[0];
  d[n - 1] = m[n - 2];

  for (let i = 1; i < n - 1; i++) {
    const mPrev = m[i - 1];
    const mNext = m[i];
    if (mPrev * mNext <= 0) {
      d[i] = 0;
    } else {
      const w1 = 2 * dx[i] + dx[i - 1];
      const w2 = dx[i] + 2 * dx[i - 1];
      d[i] = (w1 + w2) / (w1 / mPrev + w2 / mNext);
    }
  }

  // Enforce monotonicity constraint per interval
  for (let i = 0; i < n - 1; i++) {
    if (Math.abs(m[i]) < 1e-12) {
      d[i] = 0;
      d[i + 1] = 0;
    } else {
      const a = d[i] / m[i];
      const b = d[i + 1] / m[i];
      const normSq = a * a + b * b;
      if (normSq > 9) {
        const tau = 3 / Math.sqrt(normSq);
        d[i] = tau * a * m[i];
        d[i + 1] = tau * b * m[i];
      }
    }
  }

  return d;
}

/**
 * Evaluates a Fritsch-Carlson monotone cubic Hermite spline AND its exact
 * analytical first derivative dy/dx at x. Clamps x to [xs[0], xs[n - 1]]
 * (with derivative = 0 outside the domain).
 */
export function evaluateMonotoneHermiteWithDerivative(
  xs: number[],
  ys: number[],
  slopes: number[],
  x: number,
): { value: number; derivative: number } {
  const n = xs.length;
  if (n === 0) return { value: 0, derivative: 0 };
  if (n === 1) return { value: ys[0], derivative: 0 };
  if (x <= xs[0]) return { value: ys[0], derivative: 0 };
  if (x >= xs[n - 1]) return { value: ys[n - 1], derivative: 0 };

  // Binary search for segment [lo, lo + 1]
  let lo = 0;
  let hi = n - 1;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (xs[mid] <= x) lo = mid;
    else hi = mid;
  }

  const h = xs[lo + 1] - xs[lo];
  if (h <= 1e-12) return { value: ys[lo], derivative: 0 };

  const t = (x - xs[lo]) / h;
  const t2 = t * t;
  const t3 = t2 * t;

  const h00 = 2 * t3 - 3 * t2 + 1;
  const h10 = t3 - 2 * t2 + t;
  const h01 = -2 * t3 + 3 * t2;
  const h11 = t3 - t2;

  const value =
    h00 * ys[lo] + h10 * h * slopes[lo] + h01 * ys[lo + 1] + h11 * h * slopes[lo + 1];

  const dh00 = 6 * t2 - 6 * t;
  const dh10 = 3 * t2 - 4 * t + 1;
  const dh01 = -6 * t2 + 6 * t;
  const dh11 = 3 * t2 - 2 * t;

  const derivative =
    (dh00 * ys[lo] + dh01 * ys[lo + 1]) / h + dh10 * slopes[lo] + dh11 * slopes[lo + 1];

  return { value, derivative };
}

/**
 * Evaluates a Fritsch-Carlson monotone cubic Hermite spline at x.
 * Clamps x to [xs[0], xs[xs.length - 1]].
 */
export function evaluateMonotoneHermite(
  xs: number[],
  ys: number[],
  slopes: number[],
  x: number,
): number {
  return evaluateMonotoneHermiteWithDerivative(xs, ys, slopes, x).value;
}

export interface CumulativeArcResult {
  cumulativeArc: number[];
  totalArcRad: number;
  maxSingleJointPathRad: number;
}

/**
 * Computes cumulative output-space Euclidean arc length across motor-angle waypoints,
 * dividing each motor delta by its transmission reduction ratio so scaling reflects
 * physical joint output motion rather than motor shaft revolutions.
 */
export function computeCumulativeArcLength(
  waypoints: Array<Partial<Record<JointId, number>>>,
  activeJointIds: JointId[],
  ratios: Partial<Record<JointId, number>>,
): CumulativeArcResult {
  if (waypoints.length === 0) {
    return { cumulativeArc: [], totalArcRad: 0, maxSingleJointPathRad: 0 };
  }

  const cumulativeArc: number[] = [0];
  const perJointTotal = new Map<JointId, number>();
  for (const jid of activeJointIds) perJointTotal.set(jid, 0);

  let total = 0;
  for (let i = 1; i < waypoints.length; i++) {
    const prev = waypoints[i - 1];
    const curr = waypoints[i];
    let stepSq = 0;
    for (const jid of activeJointIds) {
      const ratio = Math.max(ratios[jid] ?? 1, 1e-6);
      const mA = prev[jid] ?? 0;
      const mB = curr[jid] ?? mA;
      const dOut = (mB - mA) / ratio;
      stepSq += dOut * dOut;
      perJointTotal.set(jid, (perJointTotal.get(jid) ?? 0) + Math.abs(dOut));
    }
    const stepLen = Math.sqrt(stepSq);
    total += stepLen;
    cumulativeArc.push(total);
  }

  let maxSingleJointPathRad = 0;
  for (const v of perJointTotal.values()) {
    if (v > maxSingleJointPathRad) maxSingleJointPathRad = v;
  }

  return { cumulativeArc, totalArcRad: total, maxSingleJointPathRad };
}
