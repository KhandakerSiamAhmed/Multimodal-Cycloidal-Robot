import { describe, expect, it } from 'vitest';
import {
  computeCumulativeArcLength,
  computeMinimumJerkDuration,
  computeMonotoneSlopes,
  computeTrapezoidalTiming,
  evaluateMonotoneHermite,
  evaluateMonotoneHermiteWithDerivative,
  evaluateSepticProfile,
  evaluateTrapezoidalProfile,
  SEPTIC_MAX_D2S,
  SEPTIC_MAX_D3S,
  SEPTIC_MAX_DS,
} from './SmoothProfile';
import type { PickPlaceMotionLimits } from '../core/types';

describe('SmoothProfile', () => {
  it('satisfies exact C³ septic boundary conditions (zero velocity, accel, and jerk at endpoints)', () => {
    const p0 = evaluateSepticProfile(0);
    expect(p0.s).toBeCloseTo(0, 12);
    expect(p0.ds).toBeCloseTo(0, 12);
    expect(p0.d2s).toBeCloseTo(0, 12);
    expect(p0.d3s).toBeCloseTo(0, 12);

    const p1 = evaluateSepticProfile(1);
    expect(p1.s).toBeCloseTo(1, 12);
    expect(p1.ds).toBeCloseTo(0, 12);
    expect(p1.d2s).toBeCloseTo(0, 12);
    expect(p1.d3s).toBeCloseTo(0, 12);

    const pMid = evaluateSepticProfile(0.5);
    expect(pMid.s).toBeCloseTo(0.5, 12);
    expect(pMid.ds).toBeCloseTo(SEPTIC_MAX_DS, 8);
    expect(pMid.d2s).toBeCloseTo(0, 10);
    expect(Math.abs(pMid.d3s)).toBeCloseTo(SEPTIC_MAX_D3S, 8);

    // Strictly monotonic across [0, 1] and clamped outside
    let prev = -1;
    let maxD2s = 0;
    for (let i = 0; i <= 200; i++) {
      const u = i / 200;
      const p = evaluateSepticProfile(u);
      expect(p.s).toBeGreaterThanOrEqual(prev);
      prev = p.s;
      maxD2s = Math.max(maxD2s, Math.abs(p.d2s));
    }
    expect(maxD2s).toBeLessThanOrEqual(SEPTIC_MAX_D2S + 1e-6);
    expect(evaluateSepticProfile(-0.5).s).toBe(0);
    expect(evaluateSepticProfile(1.5).s).toBe(1);
  });

  it('sizes duration so finite-difference velocity, accel, and jerk respect physical limits', () => {
    const limits: PickPlaceMotionLimits = {
      maxOutputSpeedRadPerSec: 1.1,
      maxOutputAccelRadPerSec2: 2.2,
      maxOutputJerkRadPerSec3: 8.5,
    };
    const displacement = 1.35; // rad
    const T = computeMinimumJerkDuration(displacement, limits);
    expect(T).toBeGreaterThan(0.5);

    const N = 400;
    const dt = T / N;
    const q: number[] = [];
    for (let i = 0; i <= N; i++) {
      q.push(displacement * evaluateSepticProfile(i / N).s);
    }
    let maxVel = 0;
    let maxAcc = 0;
    let maxJerk = 0;
    for (let i = 1; i < N; i++) {
      const v = (q[i + 1] - q[i - 1]) / (2 * dt);
      maxVel = Math.max(maxVel, Math.abs(v));
    }
    for (let i = 1; i < N; i++) {
      const a = (q[i + 1] - 2 * q[i] + q[i - 1]) / (dt * dt);
      maxAcc = Math.max(maxAcc, Math.abs(a));
    }
    for (let i = 2; i < N - 1; i++) {
      const j = (q[i + 2] - 2 * q[i + 1] + 2 * q[i - 1] - q[i - 2]) / (2 * dt * dt * dt);
      maxJerk = Math.max(maxJerk, Math.abs(j));
    }

    expect(maxVel).toBeLessThanOrEqual(limits.maxOutputSpeedRadPerSec * 1.01);
    expect(maxAcc).toBeLessThanOrEqual(limits.maxOutputAccelRadPerSec2 * 1.01);
    expect(maxJerk).toBeLessThanOrEqual(limits.maxOutputJerkRadPerSec3 * 1.02);

    expect(computeMinimumJerkDuration(0, limits)).toBe(0);
  });

  it('interpolates waypoints cleanly with zero overshoot using Fritsch-Carlson monotone Hermite', () => {
    // Monotonic step-like data that would normally overshoot with unconstrained cubic splines
    const xs = [0, 1, 2, 3, 4];
    const ys = [0, 0.05, 1.0, 1.0, 1.0];
    const slopes = computeMonotoneSlopes(xs, ys);

    for (let i = 0; i < xs.length; i++) {
      expect(evaluateMonotoneHermite(xs, ys, slopes, xs[i])).toBeCloseTo(ys[i], 10);
    }

    let prev = -Infinity;
    for (let i = 0; i <= 200; i++) {
      const x = (4 * i) / 200;
      const y = evaluateMonotoneHermite(xs, ys, slopes, x);
      expect(y).toBeGreaterThanOrEqual(-1e-9);
      expect(y).toBeLessThanOrEqual(1 + 1e-9);
      expect(y).toBeGreaterThanOrEqual(prev - 1e-9);
      prev = y;
    }
  });

  it('computes cumulative arc length in output-shaft radians rather than motor shaft radians', () => {
    const waypoints = [
      { J1: 0, J2: 0 },
      { J1: 11 * 0.5, J2: 22 * 0.25 },
      { J1: 11 * 1.0, J2: 22 * 0.25 },
    ];
    const res = computeCumulativeArcLength(waypoints, ['J1', 'J2'], { J1: 11, J2: 22 });
    const step1 = Math.hypot(0.5, 0.25);
    const step2 = 0.5;
    expect(res.cumulativeArc[0]).toBe(0);
    expect(res.cumulativeArc[1]).toBeCloseTo(step1, 8);
    expect(res.cumulativeArc[2]).toBeCloseTo(step1 + step2, 8);
    expect(res.totalArcRad).toBeCloseTo(step1 + step2, 8);
    expect(res.maxSingleJointPathRad).toBeCloseTo(1.0, 8);
  });

  it('computes trapezoidal and triangular profiles with bounded velocity/accel and cruise plateau', () => {
    const limits: PickPlaceMotionLimits = {
      maxOutputSpeedRadPerSec: 1.2,
      maxOutputAccelRadPerSec2: 2.4,
      maxOutputJerkRadPerSec3: 10.0,
    };

    // Long move -> trapezoidal with constant cruise plateau
    const trap = computeTrapezoidalTiming(2.0, limits);
    expect(trap.accelFraction).toBeGreaterThan(0);
    expect(trap.accelFraction).toBeLessThan(0.5);
    expect(evaluateTrapezoidalProfile(0, trap.accelFraction).s).toBeCloseTo(0, 12);
    expect(evaluateTrapezoidalProfile(0, trap.accelFraction).ds).toBeCloseTo(0, 12);
    expect(evaluateTrapezoidalProfile(1, trap.accelFraction).s).toBeCloseTo(1, 12);
    expect(evaluateTrapezoidalProfile(1, trap.accelFraction).ds).toBeCloseTo(0, 12);

    const cruiseA = evaluateTrapezoidalProfile(0.4, trap.accelFraction);
    const cruiseB = evaluateTrapezoidalProfile(0.6, trap.accelFraction);
    expect(cruiseA.ds).toBeCloseTo(cruiseB.ds, 10);
    expect(cruiseA.d2s).toBeCloseTo(0, 10);
    expect((cruiseA.ds * 2.0) / trap.durationSec).toBeLessThanOrEqual(
      limits.maxOutputSpeedRadPerSec * 1.001,
    );
    expect((trap.peakAccelNorm * 2.0) / (trap.durationSec * trap.durationSec)).toBeLessThanOrEqual(
      limits.maxOutputAccelRadPerSec2 * 1.001,
    );

    // Short move -> triangular (no cruise plateau, alpha = 0.5)
    const tri = computeTrapezoidalTiming(0.2, limits);
    expect(tri.accelFraction).toBeCloseTo(0.5, 6);
    expect(tri.durationSec).toBeGreaterThan(0.18);
    expect(computeTrapezoidalTiming(0, limits).durationSec).toBe(0);
  });

  it('matches finite-difference derivative in evaluateMonotoneHermiteWithDerivative', () => {
    const xs = [0, 0.5, 1.4, 2.2, 3.0];
    const ys = [0, 0.4, 1.1, 1.8, 2.5];
    const slopes = computeMonotoneSlopes(xs, ys);
    const eps = 1e-5;
    for (const x of [0.25, 0.9, 1.7, 2.6]) {
      const { value, derivative } = evaluateMonotoneHermiteWithDerivative(xs, ys, slopes, x);
      const yPlus = evaluateMonotoneHermite(xs, ys, slopes, x + eps);
      const yMinus = evaluateMonotoneHermite(xs, ys, slopes, x - eps);
      expect(value).toBeCloseTo(evaluateMonotoneHermite(xs, ys, slopes, x), 10);
      expect(derivative).toBeCloseTo((yPlus - yMinus) / (2 * eps), 4);
    }
    expect(evaluateMonotoneHermiteWithDerivative(xs, ys, slopes, -0.5).derivative).toBe(0);
    expect(evaluateMonotoneHermiteWithDerivative(xs, ys, slopes, 5.0).derivative).toBe(0);
  });
});
