import { afterEach, describe, expect, it } from 'vitest';
import { createDefaultPathJointAngleLimits } from '../trajectory/PickPlacePlanner';
import {
  ANGLE_LIMIT_SLOTS_SCHEMA_VERSION,
  ANGLE_LIMIT_SLOTS_STORAGE_KEY,
  buildSlotDownloadFilename,
  createAngleLimitSlot,
  formatSlotLimitsSummary,
  listAngleLimitSlotsLocal,
  nextSlotName,
  parseAngleLimitSlotsPayload,
  sanitizeLimitsRecord,
  saveAngleLimitSlotsLocal,
  serializeAngleLimitSlot,
  serializeAngleLimitSlotsFile,
} from './AngleLimitSlotsManager';

describe('AngleLimitSlotsManager', () => {
  afterEach(() => {
    if (typeof localStorage !== 'undefined') {
      localStorage.removeItem(ANGLE_LIMIT_SLOTS_STORAGE_KEY);
    }
  });

  it('sanitizes limits (clamping [-360, 360], enforcing min < max, filling missing joints)', () => {
    const sanitized = sanitizeLimitsRecord({
      J1: { enabled: true, minDeg: -500, maxDeg: 500 },
      J2: { enabled: true, minDeg: 100, maxDeg: 50 },
      J3: { enabled: true, minDeg: 360, maxDeg: 360 },
    });

    expect(sanitized.J1).toEqual({ enabled: true, minDeg: -360, maxDeg: 360 });
    expect(sanitized.J2).toEqual({ enabled: true, minDeg: 100, maxDeg: 101 });
    expect(sanitized.J3).toEqual({ enabled: true, minDeg: 359, maxDeg: 360 });
    expect(sanitized.J4).toEqual({ enabled: false, minDeg: -180, maxDeg: 180 });
  });

  it('auto-numbers slots using the lowest unused Slot N name', () => {
    const lims = createDefaultPathJointAngleLimits();
    const s1 = createAngleLimitSlot(lims, []);
    expect(s1.name).toBe('Slot 1');

    const s2 = createAngleLimitSlot(lims, [s1]);
    expect(s2.name).toBe('Slot 2');

    const s3 = createAngleLimitSlot(lims, [s1, s2]);
    expect(s3.name).toBe('Slot 3');

    // Removing Slot 2 reuses "Slot 2"
    expect(nextSlotName([s1, s3])).toBe('Slot 2');

    const custom = createAngleLimitSlot(lims, [s1], '  Safe Table Zone  ');
    expect(custom.name).toBe('Safe Table Zone');
  });

  it('serializes and parses single-slot downloads and multi-slot files accurately', () => {
    const lims = createDefaultPathJointAngleLimits();
    lims.J1 = { enabled: true, minDeg: -90, maxDeg: 90 };
    lims.J3 = { enabled: true, minDeg: -120, maxDeg: 0 };

    const slot = createAngleLimitSlot(lims, [], 'Bench Safe!');
    expect(buildSlotDownloadFilename(slot)).toBe('bench_safe_angle_limits.json');
    expect(formatSlotLimitsSummary(slot)).toBe(
      'J1: [-90°, 90°] · J2: Free · J3: [-120°, 0°] · J4: Free',
    );

    const single = JSON.parse(serializeAngleLimitSlot(slot));
    expect(single.schemaVersion).toBe(ANGLE_LIMIT_SLOTS_SCHEMA_VERSION);
    expect(single.kind).toBe('joint_angle_limits_slot');
    expect(single.name).toBe('Bench Safe!');
    expect(single.limits.J1).toEqual({ enabled: true, minDeg: -90, maxDeg: 90 });

    const fileJson = serializeAngleLimitSlotsFile([slot]);
    const parsed = parseAngleLimitSlotsPayload(JSON.parse(fileJson));
    expect(parsed).toHaveLength(1);
    expect(parsed[0].name).toBe('Bench Safe!');
    expect(parsed[0].limits.J3).toEqual({ enabled: true, minDeg: -120, maxDeg: 0 });

    // Malformed payloads return empty safely
    expect(parseAngleLimitSlotsPayload(null)).toEqual([]);
    expect(parseAngleLimitSlotsPayload({ slots: 'bad' })).toEqual([]);
  });

  it('round-trips saved slots cleanly through localStorage when available', () => {
    if (typeof localStorage === 'undefined') {
      expect(listAngleLimitSlotsLocal()).toEqual([]);
      return;
    }
    const lims = createDefaultPathJointAngleLimits();
    lims.J2 = { enabled: true, minDeg: -150, maxDeg: 20 };
    const slot = createAngleLimitSlot(lims, []);
    saveAngleLimitSlotsLocal([slot]);
    const loaded = listAngleLimitSlotsLocal();
    expect(loaded).toHaveLength(1);
    expect(loaded[0].id).toBe(slot.id);
    expect(loaded[0].limits.J2).toEqual({ enabled: true, minDeg: -150, maxDeg: 20 });
  });
});
