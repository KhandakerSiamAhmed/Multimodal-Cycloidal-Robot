import {
  DEFAULT_PATH_JOINT_ANGLE_LIMIT,
  PATH_JOINT_ANGLE_SLIDER_MAX_DEG,
  PATH_JOINT_ANGLE_SLIDER_MIN_DEG,
} from '../trajectory/PickPlacePlanner';
import type {
  JointAngleLimitSlot,
  JointAngleLimitSlotsFile,
  JointId,
  PathJointAngleLimit,
} from '../types';

export const ANGLE_LIMIT_SLOTS_SCHEMA_VERSION = 1;
export const ANGLE_LIMIT_SLOTS_STORAGE_KEY = 'digital_twin.path_angle_limit_slots.v1';
export const ANGLE_LIMIT_SLOTS_API_URL = '/api/config/angle-limit-slots';
export const ANGLE_LIMIT_SLOTS_REL_PATH = '03_CONFIGURATIONS/joints/path_angle_limit_slots.json';

const JOINT_IDS: JointId[] = ['J1', 'J2', 'J3', 'J4'];

function makeSlotId(): string {
  if (typeof crypto !== 'undefined' && typeof crypto.randomUUID === 'function') {
    return `slot_${crypto.randomUUID().slice(0, 8)}`;
  }
  return `slot_${Date.now().toString(36)}_${Math.random().toString(36).slice(2, 6)}`;
}

function clampDeg(value: number): number {
  return Math.max(
    PATH_JOINT_ANGLE_SLIDER_MIN_DEG,
    Math.min(PATH_JOINT_ANGLE_SLIDER_MAX_DEG, Math.round(value)),
  );
}

/**
 * Ensures all 4 joint entries exist, clamps bounds to [-360, 360], and guarantees
 * lower bound < upper bound (at least 1° span).
 */
export function sanitizeLimitsRecord(
  raw: unknown,
): Record<JointId, PathJointAngleLimit> {
  const src = raw && typeof raw === 'object' ? (raw as Record<string, unknown>) : {};
  const out = {} as Record<JointId, PathJointAngleLimit>;

  for (const jid of JOINT_IDS) {
    const entry = src[jid];
    if (!entry || typeof entry !== 'object') {
      out[jid] = { ...DEFAULT_PATH_JOINT_ANGLE_LIMIT };
      continue;
    }
    const obj = entry as Record<string, unknown>;
    const enabled = Boolean(obj.enabled);
    let minDeg =
      typeof obj.minDeg === 'number' && Number.isFinite(obj.minDeg)
        ? clampDeg(obj.minDeg)
        : DEFAULT_PATH_JOINT_ANGLE_LIMIT.minDeg;
    let maxDeg =
      typeof obj.maxDeg === 'number' && Number.isFinite(obj.maxDeg)
        ? clampDeg(obj.maxDeg)
        : DEFAULT_PATH_JOINT_ANGLE_LIMIT.maxDeg;

    if (minDeg >= maxDeg) {
      if (minDeg <= PATH_JOINT_ANGLE_SLIDER_MAX_DEG - 1) {
        maxDeg = minDeg + 1;
      } else {
        minDeg = maxDeg - 1;
      }
    }

    out[jid] = { enabled, minDeg, maxDeg };
  }

  return out;
}

/** Returns the lowest unused default slot label ("Slot 1", "Slot 2", ...). */
export function nextSlotName(existingSlots: JointAngleLimitSlot[]): string {
  const used = new Set(existingSlots.map((s) => s.name.trim().toLowerCase()));
  let idx = 1;
  while (used.has(`slot ${idx}`)) {
    idx++;
  }
  return `Slot ${idx}`;
}

export function createAngleLimitSlot(
  limits: Record<JointId, PathJointAngleLimit>,
  existingSlots: JointAngleLimitSlot[],
  name?: string,
): JointAngleLimitSlot {
  const trimmed = name?.trim();
  return {
    id: makeSlotId(),
    name: trimmed && trimmed.length > 0 ? trimmed : nextSlotName(existingSlots),
    updatedAt: new Date().toISOString(),
    limits: sanitizeLimitsRecord(limits),
  };
}

export function serializeAngleLimitSlot(slot: JointAngleLimitSlot): string {
  return JSON.stringify(
    {
      schemaVersion: ANGLE_LIMIT_SLOTS_SCHEMA_VERSION,
      kind: 'joint_angle_limits_slot',
      id: slot.id,
      name: slot.name,
      updatedAt: slot.updatedAt,
      limits: sanitizeLimitsRecord(slot.limits),
    },
    null,
    2,
  );
}

export function serializeAngleLimitSlotsFile(slots: JointAngleLimitSlot[]): string {
  const file: JointAngleLimitSlotsFile = {
    schemaVersion: ANGLE_LIMIT_SLOTS_SCHEMA_VERSION,
    updatedAt: new Date().toISOString(),
    slots: slots.map((s) => ({
      id: s.id,
      name: s.name,
      updatedAt: s.updatedAt,
      limits: sanitizeLimitsRecord(s.limits),
    })),
  };
  return JSON.stringify(file, null, 2);
}

export function parseAngleLimitSlotsPayload(raw: unknown): JointAngleLimitSlot[] {
  if (!raw || typeof raw !== 'object') return [];
  const obj = raw as Record<string, unknown>;
  if (!Array.isArray(obj.slots)) return [];

  const result: JointAngleLimitSlot[] = [];
  const seenIds = new Set<string>();

  for (const item of obj.slots) {
    if (!item || typeof item !== 'object') continue;
    const s = item as Record<string, unknown>;
    const rawId = typeof s.id === 'string' && s.id.trim() ? s.id.trim() : makeSlotId();
    const id = seenIds.has(rawId) ? makeSlotId() : rawId;
    seenIds.add(id);

    const name =
      typeof s.name === 'string' && s.name.trim() ? s.name.trim() : nextSlotName(result);
    const updatedAt =
      typeof s.updatedAt === 'string' && s.updatedAt.trim()
        ? s.updatedAt
        : new Date().toISOString();

    result.push({
      id,
      name,
      updatedAt,
      limits: sanitizeLimitsRecord(s.limits),
    });
  }

  return result;
}

export function buildSlotDownloadFilename(slot: JointAngleLimitSlot): string {
  const slug =
    slot.name
      .toLowerCase()
      .replace(/[^a-z0-9]+/g, '_')
      .replace(/^_+|_+$/g, '') || 'slot';
  return `${slug}_angle_limits.json`;
}

export function formatSlotLimitsSummary(slot: JointAngleLimitSlot): string {
  return JOINT_IDS.map((jid) => {
    const lim = slot.limits[jid];
    if (!lim || !lim.enabled) return `${jid}: Free`;
    return `${jid}: [${lim.minDeg}°, ${lim.maxDeg}°]`;
  }).join(' · ');
}

export function listAngleLimitSlotsLocal(): JointAngleLimitSlot[] {
  if (typeof localStorage === 'undefined') return [];
  try {
    const text = localStorage.getItem(ANGLE_LIMIT_SLOTS_STORAGE_KEY);
    if (!text) return [];
    return parseAngleLimitSlotsPayload(JSON.parse(text));
  } catch {
    return [];
  }
}

export function saveAngleLimitSlotsLocal(slots: JointAngleLimitSlot[]): void {
  if (typeof localStorage === 'undefined') return;
  try {
    localStorage.setItem(ANGLE_LIMIT_SLOTS_STORAGE_KEY, serializeAngleLimitSlotsFile(slots));
  } catch {
    // Ignore storage quota or private-mode errors
  }
}

export async function syncAngleLimitSlotsToDisk(
  slots: JointAngleLimitSlot[],
): Promise<{ ok: boolean; filePath?: string }> {
  if (typeof fetch !== 'function') return { ok: false };
  try {
    const res = await fetch(ANGLE_LIMIT_SLOTS_API_URL, {
      method: 'PUT',
      headers: { 'Content-Type': 'application/json' },
      body: serializeAngleLimitSlotsFile(slots),
    });
    if (!res.ok) return { ok: false };
    const data = (await res.json()) as { ok?: boolean; filePath?: string };
    return {
      ok: Boolean(data?.ok),
      filePath: data?.filePath ?? ANGLE_LIMIT_SLOTS_REL_PATH,
    };
  } catch {
    return { ok: false };
  }
}

export async function loadAngleLimitSlotsFromDisk(): Promise<{
  ok: boolean;
  exists: boolean;
  slots: JointAngleLimitSlot[];
  filePath?: string;
}> {
  if (typeof fetch !== 'function') {
    return { ok: false, exists: false, slots: [] };
  }
  try {
    const res = await fetch(ANGLE_LIMIT_SLOTS_API_URL, {
      method: 'GET',
      cache: 'no-store',
    });
    if (!res.ok) return { ok: false, exists: false, slots: [] };
    const data = (await res.json()) as {
      exists?: boolean;
      slots?: unknown;
      filePath?: string;
    };
    return {
      ok: true,
      exists: Boolean(data?.exists),
      slots: parseAngleLimitSlotsPayload(data),
      filePath: data?.filePath ?? ANGLE_LIMIT_SLOTS_REL_PATH,
    };
  } catch {
    return { ok: false, exists: false, slots: [] };
  }
}
