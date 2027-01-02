import { useEffect, useMemo, useRef, useState } from 'react';
import {
  buildSlotDownloadFilename,
  formatSlotLimitsSummary,
  serializeAngleLimitSlot,
} from '../core/config/AngleLimitSlotsManager';
import {
  computeEndEffectorWorldPose,
  computeForwardKinematics,
  JOINT_ORDER,
} from '../core/kinematics/KinematicsEngine';
import {
  computeSafeWorkspaceSphere,
  evaluatePointInSafeWorkspace,
} from '../core/kinematics/SafeWorkspace';
import {
  evaluatePickPlacePlan,
  PATH_JOINT_ANGLE_SLIDER_MAX_DEG,
  PATH_JOINT_ANGLE_SLIDER_MIN_DEG,
} from '../core/trajectory/PickPlacePlanner';
import {
  MAX_LINK_CYLINDER_RADIUS_M,
  MIN_LINK_CYLINDER_RADIUS_M,
  OBSTACLE_MAX_SAFETY_RADIUS_M,
  OBSTACLE_MAX_SIZE_M,
  OBSTACLE_MIN_SAFETY_RADIUS_M,
  OBSTACLE_MIN_SIZE_M,
} from '../core/trajectory/ObstacleAvoidance';
import { useAppStore } from '../state/useAppStore';
import type {
  JointAngleLimitSlot,
  JointId,
  MotionProfileType,
  ObstacleDetourStrategy,
  Vec3,
} from '../core/types';
import {
  IconClose,
  IconDownload,
  IconPlay,
  IconPlus,
  IconSave,
  IconStop,
  IconSwap,
  IconTrash,
} from './Icons';

function downloadAngleLimitSlot(slot: JointAngleLimitSlot): string {
  const filename = buildSlotDownloadFilename(slot);
  const blob = new Blob([serializeAngleLimitSlot(slot)], { type: 'application/json' });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = filename;
  document.body.appendChild(a);
  a.click();
  document.body.removeChild(a);
  URL.revokeObjectURL(url);
  return filename;
}

function fmtRpm(rpm: number): string {
  return (Math.abs(rpm) < 0.05 ? 0 : rpm).toFixed(1);
}

const M_TO_MM = 1000;
const MM_TO_M = 0.001;

function fmtMm(m: number): string {
  const mm = m * M_TO_MM;
  return (Math.abs(mm) < 0.005 ? 0 : mm).toFixed(1);
}

interface PointInputsProps {
  valuesM: Vec3;
  disabled?: boolean;
  ariaPrefix: string;
  minZMm?: number;
  onCommitM: (nextM: Vec3) => boolean | void;
}

function PointInputs({
  valuesM,
  disabled = false,
  ariaPrefix,
  minZMm,
  onCommitM,
}: PointInputsProps) {
  const [drafts, setDrafts] = useState<[string, string, string]>([
    fmtMm(valuesM[0]),
    fmtMm(valuesM[1]),
    fmtMm(valuesM[2]),
  ]);
  const [editing, setEditing] = useState<number | null>(null);

  useEffect(() => {
    if (editing !== null) return;
    setDrafts([fmtMm(valuesM[0]), fmtMm(valuesM[1]), fmtMm(valuesM[2])]);
  }, [valuesM[0], valuesM[1], valuesM[2], editing]);

  const commitIdx = (idx: number, raw: string) => {
    const parsedMm = Number(raw);
    if (!Number.isFinite(parsedMm)) {
      setDrafts((d) => {
        const next: [string, string, string] = [...d] as [string, string, string];
        next[idx] = fmtMm(valuesM[idx]);
        return next;
      });
      return;
    }
    const nextM: Vec3 = [valuesM[0], valuesM[1], valuesM[2]];
    nextM[idx] = parsedMm * MM_TO_M;
    const accepted = onCommitM(nextM);
    if (accepted === false) {
      setDrafts([fmtMm(valuesM[0]), fmtMm(valuesM[1]), fmtMm(valuesM[2])]);
    }
  };

  const axes = ['X', 'Y', 'Z'] as const;
  const classes = ['axis-x', 'axis-y', 'axis-z'] as const;

  return (
    <div className="ik-vec-row">
      {axes.map((axis, idx) => (
        <label key={axis} className="ik-vec-cell">
          <span className={`axis-tag ${classes[idx]}`}>{axis}</span>
          <input
            type="number"
            step={5}
            min={idx === 2 && minZMm !== undefined ? minZMm : undefined}
            disabled={disabled}
            aria-label={`${ariaPrefix} ${axis} mm`}
            value={drafts[idx]}
            onFocus={() => setEditing(idx)}
            onChange={(e) => {
              const val = e.target.value;
              setDrafts((d) => {
                const next: [string, string, string] = [...d] as [string, string, string];
                next[idx] = val;
                return next;
              });
            }}
            onBlur={() => {
              setEditing(null);
              commitIdx(idx, drafts[idx]);
            }}
            onKeyDown={(e) => {
              if (e.key === 'Enter') {
                setEditing(null);
                commitIdx(idx, drafts[idx]);
                (e.target as HTMLInputElement).blur();
              } else if (e.key === 'Escape') {
                setEditing(null);
                setDrafts([fmtMm(valuesM[0]), fmtMm(valuesM[1]), fmtMm(valuesM[2])]);
                (e.target as HTMLInputElement).blur();
              }
            }}
          />
        </label>
      ))}
    </div>
  );
}

interface RpmLimitInputProps {
  jointId: string;
  limitRpm: number;
  disabled?: boolean;
  onCommit: (nextRpm: number) => void;
}

function RpmLimitInput({ jointId, limitRpm, disabled = false, onCommit }: RpmLimitInputProps) {
  const [draft, setDraft] = useState(Math.round(limitRpm).toString());
  const [editing, setEditing] = useState(false);

  useEffect(() => {
    if (!editing) {
      setDraft(Math.round(limitRpm).toString());
    }
  }, [limitRpm, editing]);

  const commit = (raw: string) => {
    const parsed = Number(raw);
    if (!Number.isFinite(parsed)) {
      setDraft(Math.round(limitRpm).toString());
      return;
    }
    const clamped = Math.max(5, Math.min(600, parsed));
    setDraft(Math.round(clamped).toString());
    onCommit(clamped);
  };

  return (
    <input
      type="number"
      className="pp-rpm-limit-input"
      min={5}
      max={600}
      step={5}
      disabled={disabled}
      aria-label={`${jointId} max RPM limit`}
      value={draft}
      onFocus={() => setEditing(true)}
      onChange={(e) => setDraft(e.target.value)}
      onBlur={() => {
        setEditing(false);
        commit(draft);
      }}
      onKeyDown={(e) => {
        if (e.key === 'Enter') {
          setEditing(false);
          commit(draft);
          (e.target as HTMLInputElement).blur();
        } else if (e.key === 'Escape') {
          setEditing(false);
          setDraft(Math.round(limitRpm).toString());
          (e.target as HTMLInputElement).blur();
        }
      }}
    />
  );
}

interface AngleLimitInputProps {
  jointId: string;
  bound: 'Min' | 'Max';
  valueDeg: number;
  disabled?: boolean;
  minAllowedDeg?: number;
  maxAllowedDeg?: number;
  onPreviewStart?: () => void;
  onPreviewChange?: (deg: number) => void;
  onPreviewEnd?: () => void;
  onCommit: (nextDeg: number) => void;
}

function AngleLimitInput({
  jointId,
  bound,
  valueDeg,
  disabled = false,
  minAllowedDeg = PATH_JOINT_ANGLE_SLIDER_MIN_DEG,
  maxAllowedDeg = PATH_JOINT_ANGLE_SLIDER_MAX_DEG,
  onPreviewStart,
  onPreviewChange,
  onPreviewEnd,
  onCommit,
}: AngleLimitInputProps) {
  const [draft, setDraft] = useState(Math.round(valueDeg).toString());
  const [editing, setEditing] = useState(false);

  useEffect(() => {
    if (!editing) {
      setDraft(Math.round(valueDeg).toString());
    }
  }, [valueDeg, editing]);

  const clampDeg = (v: number) =>
    Math.max(minAllowedDeg, Math.min(maxAllowedDeg, Math.round(v)));

  const commit = (raw: string) => {
    const parsed = Number(raw);
    if (!Number.isFinite(parsed)) {
      setDraft(Math.round(valueDeg).toString());
      return;
    }
    const clamped = clampDeg(parsed);
    setDraft(clamped.toString());
    onCommit(clamped);
  };

  return (
    <div className="compact-num-wrap pp-limit-num-wrap">
      <input
        type="number"
        className="compact-num-input pp-limit-num-input"
        min={minAllowedDeg}
        max={maxAllowedDeg}
        step={1}
        disabled={disabled}
        aria-label={`${jointId} ${bound.toLowerCase()} angle limit degrees`}
        value={draft}
        onFocus={() => {
          setEditing(true);
          onPreviewStart?.();
        }}
        onChange={(e) => {
          const val = e.target.value;
          setDraft(val);
          if (val.trim() !== '') {
            const parsed = Number(val);
            if (Number.isFinite(parsed)) {
              onPreviewChange?.(clampDeg(parsed));
            }
          }
        }}
        onBlur={() => {
          setEditing(false);
          commit(draft);
          onPreviewEnd?.();
        }}
        onKeyDown={(e) => {
          if (e.key === 'Enter') {
            setEditing(false);
            commit(draft);
            (e.target as HTMLInputElement).blur();
          } else if (e.key === 'Escape') {
            setEditing(false);
            setDraft(Math.round(valueDeg).toString());
            (e.target as HTMLInputElement).blur();
          }
        }}
      />
      <span className="compact-unit">°</span>
    </div>
  );
}

const SPEED_PRESETS = [0.5, 1, 1.5, 2] as const;

const STRATEGY_LABELS: Record<ObstacleDetourStrategy, string> = {
  none: 'Disabled',
  clear: 'Clear',
  overtake_outer: 'Road Overtake',
  overtake_side: 'Inner Overtake',
  overtake_over: 'Over Overtake',
  overtake_diag: 'Diag Overtake',
  slalom_overtake: 'Slalom',
  astar_3d: '3D A* Path',
  arch_over: 'Arch Over',
  detour_outer: 'Outer Detour',
  detour_side: 'Side Detour',
  potential_push: 'Smooth Push',
  rrt_connect: 'Bi-RRT Path',
  joint_via: 'Joint Via',
};

interface BoundedMmInputProps {
  valueMm: number;
  minMm: number;
  maxMm: number;
  ariaLabel: string;
  disabled?: boolean;
  onCommitMm: (nextMm: number) => void;
}

function BoundedMmInput({
  valueMm,
  minMm,
  maxMm,
  ariaLabel,
  disabled = false,
  onCommitMm,
}: BoundedMmInputProps) {
  const [draft, setDraft] = useState(Math.round(valueMm).toString());
  const [editing, setEditing] = useState(false);

  useEffect(() => {
    if (!editing) setDraft(Math.round(valueMm).toString());
  }, [valueMm, editing]);

  const commit = (raw: string) => {
    const parsed = Number(raw);
    if (!Number.isFinite(parsed)) {
      setDraft(Math.round(valueMm).toString());
      return;
    }
    const clamped = Math.max(minMm, Math.min(maxMm, Math.round(parsed)));
    setDraft(clamped.toString());
    onCommitMm(clamped);
  };

  return (
    <div className="compact-num-wrap pp-limit-num-wrap">
      <input
        type="number"
        className="compact-num-input pp-limit-num-input"
        min={minMm}
        max={maxMm}
        step={1}
        disabled={disabled}
        aria-label={ariaLabel}
        value={draft}
        onFocus={() => setEditing(true)}
        onChange={(e) => setDraft(e.target.value)}
        onBlur={() => {
          setEditing(false);
          commit(draft);
        }}
        onKeyDown={(e) => {
          if (e.key === 'Enter') {
            setEditing(false);
            commit(draft);
            (e.target as HTMLInputElement).blur();
          } else if (e.key === 'Escape') {
            setEditing(false);
            setDraft(Math.round(valueMm).toString());
            (e.target as HTMLInputElement).blur();
          }
        }}
      />
      <span className="compact-unit">mm</span>
    </div>
  );
}

export function PickPlaceView() {
  const cadStatus = useAppStore((s) => s.cadStatus);
  const components = useAppStore((s) => s.components);
  const joints = useAppStore((s) => s.joints);
  const transmissions = useAppStore((s) => s.transmissions);
  const ikEndEffector = useAppStore((s) => s.ikEndEffector);
  const ikTargetWorld = useAppStore((s) => s.ikTargetWorld);
  const ikWarning = useAppStore((s) => s.ikWarning);
  const ikLastResult = useAppStore((s) => s.ikLastResult);
  const pickPointWorld = useAppStore((s) => s.pickPointWorld);
  const placePointWorld = useAppStore((s) => s.placePointWorld);
  const pickPlaceLiftHeightM = useAppStore((s) => s.pickPlaceLiftHeightM);
  const pickPlaceDwellSec = useAppStore((s) => s.pickPlaceDwellSec);
  const pickPlaceSpeedScale = useAppStore((s) => s.pickPlaceSpeedScale);
  const pickPlaceReturnToApproach = useAppStore((s) => s.pickPlaceReturnToApproach);
  const pickPlaceLoop = useAppStore((s) => s.pickPlaceLoop);
  const pickPlaceGizmoTarget = useAppStore((s) => s.pickPlaceGizmoTarget);
  const pickPlacePlan = useAppStore((s) => s.pickPlacePlan);
  const pickPlaceDirty = useAppStore((s) => s.pickPlaceDirty);
  const pickPlacePlaying = useAppStore((s) => s.pickPlacePlaying);
  const pickPlaceTimeSec = useAppStore((s) => s.pickPlaceTimeSec);
  const pickPlaceProfileType = useAppStore((s) => s.pickPlaceProfileType);
  const motorMaxRpmLimits = useAppStore((s) => s.motorMaxRpmLimits);
  const pickPlaceJointAngleLimits = useAppStore((s) => s.pickPlaceJointAngleLimits);
  const pickPlaceLimitPreview = useAppStore((s) => s.pickPlaceLimitPreview);
  const pickPlaceAngleLimitSlots = useAppStore((s) => s.pickPlaceAngleLimitSlots);
  const activeAngleLimitSlotId = useAppStore((s) => s.activeAngleLimitSlotId);
  const pickPlaceObstacles = useAppStore((s) => s.pickPlaceObstacles);
  const selectedObstacleId = useAppStore((s) => s.selectedObstacleId);
  const linkCylinderRadiusM = useAppStore((s) => s.linkCylinderRadiusM);
  const showLinkCylinders = useAppStore((s) => s.showLinkCylinders);
  const floorSurfaceZM = useAppStore((s) => s.floorSurfaceZM);
  const pickPlaceSafeZoneWarning = useAppStore((s) => s.pickPlaceSafeZoneWarning);
  const j4OrientationLockEnabled = useAppStore((s) => s.j4OrientationLockEnabled);
  const j4LockedAngleDeg = useAppStore((s) => s.j4LockedAngleDeg);
  const safePostureEnabled = useAppStore((s) => s.safePostureEnabled);
  const ikPitchMode = useAppStore((s) => s.ikPitchMode);
  const ikTargetPitchDeg = useAppStore((s) => s.ikTargetPitchDeg);

  const setPickPointWorld = useAppStore((s) => s.setPickPointWorld);
  const setPlacePointWorld = useAppStore((s) => s.setPlacePointWorld);
  const clearPickPlaceSafeZoneWarning = useAppStore((s) => s.clearPickPlaceSafeZoneWarning);
  const setIkTargetWorld = useAppStore((s) => s.setIkTargetWorld);
  const snapIkTargetToCurrentTcp = useAppStore((s) => s.snapIkTargetToCurrentTcp);
  const swapPickPlacePoints = useAppStore((s) => s.swapPickPlacePoints);
  const setPickFromCurrentTcp = useAppStore((s) => s.setPickFromCurrentTcp);
  const setPlaceFromCurrentTcp = useAppStore((s) => s.setPlaceFromCurrentTcp);
  const setPickPlaceOptions = useAppStore((s) => s.setPickPlaceOptions);
  const setPickPlaceGizmoTarget = useAppStore((s) => s.setPickPlaceGizmoTarget);
  const generatePickPlacePath = useAppStore((s) => s.generatePickPlacePath);
  const playPickPlacePath = useAppStore((s) => s.playPickPlacePath);
  const pausePickPlacePath = useAppStore((s) => s.pausePickPlacePath);
  const stopPickPlacePath = useAppStore((s) => s.stopPickPlacePath);
  const scrubPickPlacePath = useAppStore((s) => s.scrubPickPlacePath);
  const setMotorMaxRpmLimit = useAppStore((s) => s.setMotorMaxRpmLimit);
  const setPickPlaceJointAngleLimit = useAppStore((s) => s.setPickPlaceJointAngleLimit);
  const resetPickPlaceJointAngleLimits = useAppStore((s) => s.resetPickPlaceJointAngleLimits);
  const setPickPlaceLimitPreview = useAppStore((s) => s.setPickPlaceLimitPreview);
  const addAngleLimitSlot = useAppStore((s) => s.addAngleLimitSlot);
  const saveCurrentAngleLimitsToSlot = useAppStore((s) => s.saveCurrentAngleLimitsToSlot);
  const loadAngleLimitSlot = useAppStore((s) => s.loadAngleLimitSlot);
  const renameAngleLimitSlot = useAppStore((s) => s.renameAngleLimitSlot);
  const deleteAngleLimitSlot = useAppStore((s) => s.deleteAngleLimitSlot);
  const resetPickPlaceObstacle = useAppStore((s) => s.resetPickPlaceObstacle);
  const selectObstacle = useAppStore((s) => s.selectObstacle);
  const addObstacleCube = useAppStore((s) => s.addObstacleCube);
  const generateObstaclePreset = useAppStore((s) => s.generateObstaclePreset);
  const updateObstacleCube = useAppStore((s) => s.updateObstacleCube);
  const removeObstacleCube = useAppStore((s) => s.removeObstacleCube);
  const clearAllObstacles = useAppStore((s) => s.clearAllObstacles);
  const setLinkCylinderRadiusM = useAppStore((s) => s.setLinkCylinderRadiusM);
  const toggleShowLinkCylinders = useAppStore((s) => s.toggleShowLinkCylinders);
  const setStatusMessage = useAppStore((s) => s.setStatusMessage);

  const obstacleDragRegenRef = useRef<number | null>(null);
  const obstacleScaleDragCleanupRef = useRef<(() => void) | null>(null);
  const obstacleRadiusDragCleanupRef = useRef<(() => void) | null>(null);

  useEffect(() => {
    return () => {
      if (obstacleDragRegenRef.current !== null) {
        window.clearTimeout(obstacleDragRegenRef.current);
        obstacleDragRegenRef.current = null;
      }
      obstacleScaleDragCleanupRef.current?.();
      obstacleRadiusDragCleanupRef.current?.();
    };
  }, []);

  const scheduleObstacleRegen = () => {
    if (obstacleDragRegenRef.current !== null) return;
    obstacleDragRegenRef.current = window.setTimeout(() => {
      obstacleDragRegenRef.current = null;
      const latest = useAppStore.getState();
      if (latest.motionTab === 'path' && latest.pickPlacePlan !== null) {
        latest.generatePickPlacePath();
      }
    }, 100);
  };

  const flushObstacleRegen = () => {
    if (obstacleDragRegenRef.current !== null) {
      window.clearTimeout(obstacleDragRegenRef.current);
      obstacleDragRegenRef.current = null;
    }
    const latest = useAppStore.getState();
    if (latest.motionTab === 'path' && latest.pickPlacePlan !== null) {
      latest.generatePickPlacePath();
    }
  };

  const [renamingSlotId, setRenamingSlotId] = useState<string | null>(null);
  const [slotNameDraft, setSlotNameDraft] = useState('');

  const activeSlot = activeAngleLimitSlotId
    ? pickPlaceAngleLimitSlots.find((sl) => sl.id === activeAngleLimitSlotId) ?? null
    : null;

  const dragCleanupRef = useRef<(() => void) | null>(null);

  useEffect(() => {
    return () => {
      dragCleanupRef.current?.();
      dragCleanupRef.current = null;
      useAppStore.getState().setPickPlaceLimitPreview(null);
    };
  }, []);

  const activeLimitCount = JOINT_ORDER.filter(
    (jid) => pickPlaceJointAngleLimits[jid].enabled,
  ).length;

  const commitSliderRegenerate = () => {
    const st = useAppStore.getState();
    if (st.pickPlaceDirty && st.pickPlacePlan !== null) {
      st.generatePickPlacePath();
    }
  };

  const beginSliderDragPreview = (jid: JointId, bound: 'min' | 'max', angleDeg: number) => {
    dragCleanupRef.current?.();
    setPickPlaceLimitPreview({ jointId: jid, bound, angleDeg });
    const endDrag = () => {
      window.removeEventListener('pointerup', endDrag);
      window.removeEventListener('pointercancel', endDrag);
      dragCleanupRef.current = null;
      useAppStore.getState().setPickPlaceLimitPreview(null);
      commitSliderRegenerate();
    };
    window.addEventListener('pointerup', endDrag, { once: true });
    window.addEventListener('pointercancel', endDrag, { once: true });
    dragCleanupRef.current = () => {
      window.removeEventListener('pointerup', endDrag);
      window.removeEventListener('pointercancel', endDrag);
    };
  };

  const [liftDraft, setLiftDraft] = useState((pickPlaceLiftHeightM * M_TO_MM).toFixed(0));
  const [dwellDraft, setDwellDraft] = useState(pickPlaceDwellSec.toFixed(2));
  const [editingField, setEditingField] = useState<'lift' | 'dwell' | null>(null);

  useEffect(() => {
    if (editingField !== 'lift') {
      setLiftDraft((pickPlaceLiftHeightM * M_TO_MM).toFixed(0));
    }
  }, [pickPlaceLiftHeightM, editingField]);

  useEffect(() => {
    if (editingField !== 'dwell') {
      setDwellDraft(pickPlaceDwellSec.toFixed(2));
    }
  }, [pickPlaceDwellSec, editingField]);

  const disabled = cadStatus !== 'loaded';

  const fk = useMemo(
    () => computeForwardKinematics(components, joints, transmissions),
    [components, joints, transmissions],
  );
  const tcpPose = useMemo(
    () => computeEndEffectorWorldPose(components, fk.effectiveLocalTransforms, ikEndEffector),
    [components, fk, ikEndEffector],
  );
  const tcpDisplayPos: Vec3 = tcpPose?.position ?? ikTargetWorld ?? [0, 0, 0];

  // Pure mathematical 3D safe workspace sphere (strictly ignores obstacles; never rendered as mesh)
  const safeSphere = useMemo(
    () =>
      cadStatus === 'loaded' && ikEndEffector
        ? computeSafeWorkspaceSphere({
            placements: components,
            joints,
            transmissions,
            endEffector: ikEndEffector,
            floorSurfaceZM,
            linkRadiusM: linkCylinderRadiusM,
          })
        : null,
    [cadStatus, components, joints, transmissions, ikEndEffector, floorSurfaceZM, linkCylinderRadiusM],
  );

  const pickSafeEval = useMemo(() => {
    if (!safeSphere || !ikEndEffector) return null;
    return evaluatePointInSafeWorkspace(pickPointWorld, safeSphere, {
      placements: components,
      joints,
      transmissions,
      endEffector: ikEndEffector,
      pitchMode: j4OrientationLockEnabled ? 'fixed' : ikPitchMode,
      targetPitchRad:
        ((j4OrientationLockEnabled ? j4LockedAngleDeg : ikTargetPitchDeg) * Math.PI) / 180,
      enforceSafePosture: safePostureEnabled,
      j4LockEnabled: j4OrientationLockEnabled,
      j4LockedAngleDeg,
      linkRadiusM: linkCylinderRadiusM,
    });
  }, [
    safeSphere,
    ikEndEffector,
    pickPointWorld,
    components,
    joints,
    transmissions,
    j4OrientationLockEnabled,
    ikPitchMode,
    j4LockedAngleDeg,
    ikTargetPitchDeg,
    safePostureEnabled,
    linkCylinderRadiusM,
  ]);

  const placeSafeEval = useMemo(() => {
    if (!safeSphere || !ikEndEffector) return null;
    return evaluatePointInSafeWorkspace(placePointWorld, safeSphere, {
      placements: components,
      joints,
      transmissions,
      endEffector: ikEndEffector,
      pitchMode: j4OrientationLockEnabled ? 'fixed' : ikPitchMode,
      targetPitchRad:
        ((j4OrientationLockEnabled ? j4LockedAngleDeg : ikTargetPitchDeg) * Math.PI) / 180,
      enforceSafePosture: safePostureEnabled,
      j4LockEnabled: j4OrientationLockEnabled,
      j4LockedAngleDeg,
      linkRadiusM: linkCylinderRadiusM,
    });
  }, [
    safeSphere,
    ikEndEffector,
    placePointWorld,
    components,
    joints,
    transmissions,
    j4OrientationLockEnabled,
    ikPitchMode,
    j4LockedAngleDeg,
    ikTargetPitchDeg,
    safePostureEnabled,
    linkCylinderRadiusM,
  ]);

  const minSafeZMm = safeSphere ? Math.ceil(safeSphere.minSafeTcpZM * 1000) : undefined;

  const activePose = useMemo(() => {
    if (!pickPlacePlan || !pickPlacePlan.valid) return null;
    return evaluatePickPlacePlan(pickPlacePlan, pickPlaceTimeSec);
  }, [pickPlacePlan, pickPlaceTimeSec]);

  let statusDotClass = 'status-dot';
  let statusText = 'Ready';
  if (pickPlacePlan) {
    if (pickPlacePlan.blocked || !pickPlacePlan.valid) {
      statusDotClass = 'status-dot dot-error';
      statusText = 'Blocked';
    } else if (pickPlacePlaying) {
      statusDotClass = 'status-dot dot-ok';
      statusText = activePose ? `Playing · ${activePose.phaseLabel}` : 'Playing';
    } else if (pickPlaceDirty) {
      statusDotClass = 'status-dot dot-warn';
      statusText = 'Outdated';
    } else {
      statusDotClass = 'status-dot dot-ok';
      statusText = `Valid · ${pickPlacePlan.totalDurationSec.toFixed(2)}s`;
    }
  }

  const totalDuration = pickPlacePlan?.valid ? pickPlacePlan.totalDurationSec : 0;

  return (
    <div className="ik-grid pp-grid">
      {/* Col 1: Pick & Place Points (mm) */}
      <div className="ik-card">
        <div className="ik-card-head">
          <span className="ik-card-title">Pick &amp; Place Points (mm)</span>
          <button
            type="button"
            className="btn-secondary btn-xxs btn-icon-label"
            disabled={disabled}
            onClick={swapPickPlacePoints}
            title="Swap Pick (P1) and Place (P2)"
          >
            <IconSwap size={10} />
            <span>Swap</span>
          </button>
        </div>

        <div className="pp-point-block">
          <div className="pp-point-head">
            <span className="pp-point-label">
              <span className="pp-dot pp-dot-tcp" />
              <span>Arm TCP (IK)</span>
            </span>
            <div className="pp-point-actions">
              <button
                type="button"
                className="ik-branch-btn"
                disabled={disabled || !tcpPose}
                onClick={snapIkTargetToCurrentTcp}
                title="Sync IK target marker to current arm TCP position"
              >
                Sync
              </button>
              <button
                type="button"
                className={`ik-branch-btn${pickPlaceGizmoTarget === 'tcp' ? ' active' : ''}`}
                disabled={disabled || !ikEndEffector}
                onClick={() =>
                  setPickPlaceGizmoTarget(pickPlaceGizmoTarget === 'tcp' ? 'none' : 'tcp')
                }
                title="Toggle 3D IK gizmo to move arm TCP before starting path"
              >
                Gizmo
              </button>
            </div>
          </div>
          <PointInputs
            valuesM={tcpDisplayPos}
            disabled={disabled || !ikEndEffector}
            ariaPrefix="Arm TCP"
            onCommitM={(nextM) =>
              setIkTargetWorld(nextM, {
                solve: true,
                multiStart: false,
                animate: true,
                isLiveDrag: false,
              })
            }
          />
          {ikWarning && (
            <div
              className={`ik-note ik-warn-banner${
                ikLastResult?.status === 'singularity_blocked' ||
                ikLastResult?.status === 'jump_blocked'
                  ? ' ik-warn-critical'
                  : ''
              }`}
              role="alert"
              title={ikWarning}
            >
              {ikWarning}
            </div>
          )}
        </div>

        {safeSphere && (
          <div
            className="pp-safe-range-box"
            title="Mathematical 3D safe sphere computed from live CAD links (obstacles ignored; sphere is never rendered in 3D)."
          >
            <div className="pp-safe-range-row">
              <span className="meta-label">Safe 3D Range</span>
              <span className="pp-safe-range-val">
                R {Math.round(safeSphere.innerRadiusM * 1000)}–
                {Math.round(safeSphere.outerRadiusM * 1000)} mm
              </span>
            </div>
            <div className="pp-safe-range-row">
              <span className="pp-safe-range-sub">
                Floor Z {Math.round(safeSphere.floorSurfaceZM * 1000)} mm · TCP Z ≥{' '}
                {Math.round(safeSphere.minSafeTcpZM * 1000)} mm
              </span>
              <span className="pp-safe-range-sub">
                XY ≥ {Math.round(safeSphere.baseCylinderRadiusM * 1000)} mm
              </span>
            </div>
          </div>
        )}

        {pickPlaceSafeZoneWarning && (
          <div className="ik-note ik-warn-banner ik-warn-critical pp-safe-warn-row" role="alert">
            <span>{pickPlaceSafeZoneWarning}</span>
            <button
              type="button"
              className="pp-safe-warn-close"
              onClick={clearPickPlaceSafeZoneWarning}
              title="Dismiss safe range warning"
              aria-label="Dismiss safe range warning"
            >
              <IconClose size={10} />
            </button>
          </div>
        )}

        <div className="pp-point-block">
          <div className="pp-point-head">
            <span className="pp-point-label">
              <span className="pp-dot pp-dot-pick" />
              <span>Pick (P1)</span>
              {pickSafeEval && (
                <span
                  className="pp-point-radius"
                  title={`Distance from shoulder center: ${(pickSafeEval.distFromCenterM * 1000).toFixed(1)} mm. Max XY at Z=${fmtMm(pickPointWorld[2])} mm: ${(pickSafeEval.maxHorizontalRadiusAtZM * 1000).toFixed(1)} mm`}
                >
                  r {Math.round(pickSafeEval.distFromCenterM * 1000)}
                </span>
              )}
            </span>
            <div className="pp-point-actions">
              <button
                type="button"
                className="ik-branch-btn"
                disabled={disabled}
                onClick={setPickFromCurrentTcp}
                title="Capture current TCP position as Pick point"
              >
                Use TCP
              </button>
              <button
                type="button"
                className={`ik-branch-btn${pickPlaceGizmoTarget === 'pick' ? ' active' : ''}`}
                disabled={disabled}
                onClick={() =>
                  setPickPlaceGizmoTarget(pickPlaceGizmoTarget === 'pick' ? 'none' : 'pick')
                }
                title="Toggle 3D drag gizmo on Pick marker"
              >
                Gizmo
              </button>
            </div>
          </div>
          <PointInputs
            valuesM={pickPointWorld}
            disabled={disabled}
            minZMm={minSafeZMm}
            ariaPrefix="Pick point"
            onCommitM={(nextM) => setPickPointWorld(nextM).accepted}
          />
        </div>

        <div className="pp-point-block">
          <div className="pp-point-head">
            <span className="pp-point-label">
              <span className="pp-dot pp-dot-place" />
              <span>Place (P2)</span>
              {placeSafeEval && (
                <span
                  className="pp-point-radius"
                  title={`Distance from shoulder center: ${(placeSafeEval.distFromCenterM * 1000).toFixed(1)} mm. Max XY at Z=${fmtMm(placePointWorld[2])} mm: ${(placeSafeEval.maxHorizontalRadiusAtZM * 1000).toFixed(1)} mm`}
                >
                  r {Math.round(placeSafeEval.distFromCenterM * 1000)}
                </span>
              )}
            </span>
            <div className="pp-point-actions">
              <button
                type="button"
                className="ik-branch-btn"
                disabled={disabled}
                onClick={setPlaceFromCurrentTcp}
                title="Capture current TCP position as Place point"
              >
                Use TCP
              </button>
              <button
                type="button"
                className={`ik-branch-btn${pickPlaceGizmoTarget === 'place' ? ' active' : ''}`}
                disabled={disabled}
                onClick={() =>
                  setPickPlaceGizmoTarget(pickPlaceGizmoTarget === 'place' ? 'none' : 'place')
                }
                title="Toggle 3D drag gizmo on Place marker"
              >
                Gizmo
              </button>
            </div>
          </div>
          <PointInputs
            valuesM={placePointWorld}
            disabled={disabled}
            minZMm={minSafeZMm}
            ariaPrefix="Place point"
            onCommitM={(nextM) => setPlacePointWorld(nextM).accepted}
          />
        </div>
      </div>

      {/* Col 2: Path Parameters & Playback */}
      <div className="ik-card">
        <div className="ik-card-head">
          <span className="ik-card-title">Smooth Motion &amp; Playback</span>
          {j4OrientationLockEnabled ? (
            <span className="j4-lock-badge" title="Pick & Place enforces this J4 ground angle">
              J4 Lock {j4LockedAngleDeg.toFixed(0)}°
            </span>
          ) : (
            <span className="ik-meta-tag">
              {pickPlaceProfileType === 'trapezoidal' ? 'Trapezoidal' : 'C³ S-Curve'}
            </span>
          )}
        </div>

        <div className="pp-param-row">
          <label className="pp-num-field" title="Vertical clearance above Pick and Place (10–250 mm)">
            <span className="meta-label">Lift</span>
            <input
              type="number"
              className="compact-num-input"
              min={10}
              max={250}
              step={10}
              disabled={disabled}
              aria-label="Lift height mm"
              value={liftDraft}
              onFocus={() => setEditingField('lift')}
              onChange={(e) => setLiftDraft(e.target.value)}
              onBlur={() => {
                setEditingField(null);
                const parsed = Number(liftDraft);
                if (Number.isFinite(parsed)) {
                  setPickPlaceOptions({ liftHeightM: parsed * MM_TO_M });
                }
              }}
              onKeyDown={(e) => {
                if (e.key === 'Enter') {
                  (e.target as HTMLInputElement).blur();
                }
              }}
            />
            <span className="compact-unit">mm</span>
          </label>

          <label className="pp-num-field" title="Hold time at Pick and Place (0–3 s)">
            <span className="meta-label">Dwell</span>
            <input
              type="number"
              className="compact-num-input"
              min={0}
              max={3}
              step={0.05}
              disabled={disabled}
              aria-label="Dwell seconds"
              value={dwellDraft}
              onFocus={() => setEditingField('dwell')}
              onChange={(e) => setDwellDraft(e.target.value)}
              onBlur={() => {
                setEditingField(null);
                const parsed = Number(dwellDraft);
                if (Number.isFinite(parsed)) {
                  setPickPlaceOptions({ dwellSec: parsed });
                }
              }}
              onKeyDown={(e) => {
                if (e.key === 'Enter') {
                  (e.target as HTMLInputElement).blur();
                }
              }}
            />
            <span className="compact-unit">s</span>
          </label>

          <label className="pp-check-label" title="Lift vertically after placing">
            <input
              type="checkbox"
              checked={pickPlaceReturnToApproach}
              onChange={(e) => setPickPlaceOptions({ returnToApproach: e.target.checked })}
            />
            <span>Retreat</span>
          </label>

          <label className="pp-check-label" title="Repeat animation continuously">
            <input
              type="checkbox"
              checked={pickPlaceLoop}
              onChange={(e) => setPickPlaceOptions({ loop: e.target.checked })}
            />
            <span>Loop</span>
          </label>
        </div>

        <div className="pp-speed-row" role="group" aria-label="Motion profile and playback speed">
          <span className="meta-label">Profile</span>
          {(
            [
              { id: 'scurve', label: 'S-Curve' },
              { id: 'trapezoidal', label: 'Trapezoidal' },
            ] as Array<{ id: MotionProfileType; label: string }>
          ).map((p) => (
            <button
              key={p.id}
              type="button"
              className={`ik-branch-btn${pickPlaceProfileType === p.id ? ' active' : ''}`}
              onClick={() => setPickPlaceOptions({ profileType: p.id })}
            >
              {p.label}
            </button>
          ))}
        </div>

        <div className="pp-speed-row" role="group" aria-label="Playback speed">
          <span className="meta-label">Speed</span>
          {SPEED_PRESETS.map((s) => (
            <button
              key={s}
              type="button"
              className={`ik-branch-btn${Math.abs(pickPlaceSpeedScale - s) < 0.01 ? ' active' : ''}`}
              onClick={() => setPickPlaceOptions({ speedScale: s })}
            >
              {s}×
            </button>
          ))}
        </div>

        <div className="ik-actions-row pp-playback-row">
          <button
            type="button"
            className="btn-secondary btn-xs"
            disabled={disabled}
            onClick={() => generatePickPlacePath()}
          >
            Generate Path
          </button>
          <button
            type="button"
            className="btn-primary btn-xs btn-icon-label"
            disabled={disabled}
            onClick={() => (pickPlacePlaying ? pausePickPlacePath() : playPickPlacePath())}
          >
            {pickPlacePlaying ? <IconStop size={9} /> : <IconPlay size={9} />}
            <span>{pickPlacePlaying ? 'Pause' : 'Play'}</span>
          </button>
          <button
            type="button"
            className="btn-secondary btn-xs"
            disabled={disabled || (!pickPlacePlaying && pickPlaceTimeSec <= 1e-4)}
            onClick={() => stopPickPlacePath(false)}
            title="Stop playback and hold arm at current position"
          >
            Stop
          </button>
        </div>
      </div>

      {/* Col 3: Trajectory & Timeline */}
      <div className="ik-card">
        <div className="ik-card-head">
          <span className="ik-card-title">Trajectory &amp; Timeline</span>
          <span className="ik-status-inline">
            <span className={statusDotClass} />
            <span>{statusText}</span>
          </span>
        </div>

        <div className="pp-scrub-row">
          <input
            type="range"
            className="precision-slider"
            min={0}
            max={totalDuration > 0 ? totalDuration : 1}
            step={0.01}
            disabled={!pickPlacePlan?.valid || totalDuration <= 0}
            value={totalDuration > 0 ? Math.min(pickPlaceTimeSec, totalDuration) : 0}
            onChange={(e) => scrubPickPlacePath(Number(e.target.value))}
            aria-label="Pick and place trajectory timeline"
          />
          <span className="pp-time-readout">
            {pickPlaceTimeSec.toFixed(2)} / {totalDuration.toFixed(2)}s
          </span>
        </div>

        {pickPlacePlan?.valid ? (
          <div className="pp-meta-block">
            <div className="pp-meta-line pp-meta-single">
              <span className="meta-label">
                {activePose?.phaseLabel ?? 'Ready'} · {fmtMm(pickPlacePlan.totalTcpDistanceM)} mm
              </span>
              <span className="ik-reach-meta">
                {pickPlacePlan.profileType === 'trapezoidal' ? 'Trapezoidal' : 'C³ S-Curve'}
              </span>
            </div>
            <div className="pp-rpm-table" role="table" aria-label="Motor RPM telemetry and limits">
              <div className="pp-rpm-head" role="row">
                <span>Motor</span>
                <span>Cur</span>
                <span>Min</span>
                <span>Max</span>
                <span>Lim</span>
              </div>
              {JOINT_ORDER.map((jid) => {
                const isActive = pickPlacePlan.activeJointIds.includes(jid);
                const curRpm = (activePose?.motorRpm[jid] ?? 0) * pickPlaceSpeedScale;
                const stats = pickPlacePlan.motorRpmStats[jid];
                const minRpm = (stats?.minRpm ?? 0) * pickPlaceSpeedScale;
                const maxRpm = (stats?.maxRpm ?? 0) * pickPlaceSpeedScale;
                return (
                  <div
                    key={jid}
                    className={`pp-rpm-row${isActive ? ' pp-rpm-active' : ''}`}
                    role="row"
                  >
                    <span className="pp-rpm-id">{jid}</span>
                    <span>{isActive ? fmtRpm(curRpm) : '—'}</span>
                    <span>{isActive ? fmtRpm(minRpm) : '—'}</span>
                    <span>{isActive ? fmtRpm(maxRpm) : '—'}</span>
                    <RpmLimitInput
                      jointId={jid}
                      limitRpm={motorMaxRpmLimits[jid]}
                      disabled={disabled}
                      onCommit={(nextRpm) => setMotorMaxRpmLimit(jid, nextRpm)}
                    />
                  </div>
                );
              })}
            </div>
          </div>
        ) : pickPlacePlan?.warning ? (
          <div className="ik-note ik-warn-banner ik-warn-critical" role="alert" title={pickPlacePlan.warning}>
            {pickPlacePlan.warning}
          </div>
        ) : (
          <div className="ik-note">
            Set Pick &amp; Place points, then click Generate Path or Play to animate smoothly.
          </div>
        )}
      </div>

      {/* Full-width row: Multi-Cube Obstacle Generator */}
      {(() => {
        const enabledObstaclesCount = pickPlaceObstacles.filter((o) => o.enabled).length;
        const selectedObstacle =
          (selectedObstacleId
            ? pickPlaceObstacles.find((o) => o.id === selectedObstacleId)
            : null) ??
          pickPlaceObstacles[0] ??
          null;
        const selectedEnabled = Boolean(selectedObstacle?.enabled);
        const radMm = selectedObstacle ? Math.round(selectedObstacle.safetyRadiusM * 1000) : 0;
        const cylMm = Math.round(linkCylinderRadiusM * 1000);

        return (
          <div
            className={`ik-card pp-obstacle-card${
              enabledObstaclesCount > 0 ? '' : ' pp-obstacle-disabled'
            }`}
          >
            <div className="ik-card-head pp-obs-head">
              <span className="pp-limit-toggle">
                <span className="pp-dot pp-dot-obstacle" />
                <span className="ik-card-title">
                  Obstacles ({enabledObstaclesCount}/{pickPlaceObstacles.length})
                </span>
              </span>
              <div className="pp-limits-head-right pp-obs-actions">
                {(() => {
                  if (enabledObstaclesCount === 0) {
                    return <span className="ik-meta-tag">None active</span>;
                  }
                  if (pickPlacePlan?.blocked) {
                    return (
                      <span
                        className="pp-obstacle-badge pp-obs-err"
                        title={pickPlacePlan.warning ?? 'Path blocked'}
                      >
                        Blocked
                      </span>
                    );
                  }
                  if (pickPlacePlan?.valid && pickPlacePlan.obstacleActive) {
                    const strat = STRATEGY_LABELS[pickPlacePlan.obstacleDetourStrategy];
                    const clrMm =
                      pickPlacePlan.minObstacleClearanceM !== null
                        ? `${pickPlacePlan.minObstacleClearanceM >= 0 ? '+' : ''}${(
                            pickPlacePlan.minObstacleClearanceM * 1000
                          ).toFixed(1)} mm`
                        : '';
                    const isDetour = pickPlacePlan.obstacleDetourStrategy !== 'clear';
                    return (
                      <span
                        className={`pp-obstacle-badge${isDetour ? ' pp-obs-accent' : ' pp-obs-ok'}`}
                        title={`Strategy: ${strat}. Minimum full-arm clearance beyond safety radius: ${clrMm}`}
                      >
                        {strat}
                        {clrMm ? ` · ${clrMm}` : ''}
                      </span>
                    );
                  }
                  return <span className="ik-meta-tag">Ready</span>;
                })()}
                <button
                  type="button"
                  className="btn-primary btn-xxs btn-icon-label"
                  disabled={disabled}
                  onClick={() => addObstacleCube()}
                  title="Spawn a new obstacle cube at a smart non-overlapping location"
                >
                  <IconPlus size={10} />
                  <span>Cube</span>
                </button>
                <button
                  type="button"
                  className="btn-secondary btn-xxs"
                  disabled={disabled}
                  onClick={() => generateObstaclePreset('slalom')}
                  title="Generate staggered slalom cubes between Pick and Place"
                >
                  Slalom
                </button>
                <button
                  type="button"
                  className="btn-secondary btn-xxs"
                  disabled={disabled}
                  onClick={() => generateObstaclePreset('gate')}
                  title="Generate a two-pillar gate between Pick and Place"
                >
                  Gate
                </button>
                <button
                  type="button"
                  className="btn-secondary btn-xxs"
                  disabled={disabled}
                  onClick={() => generateObstaclePreset('random_3')}
                  title="Generate 3 random non-overlapping obstacle cubes"
                >
                  Random 3
                </button>
                <button
                  type="button"
                  className="btn-secondary btn-xxs"
                  disabled={disabled || pickPlaceObstacles.length === 0}
                  onClick={() => clearAllObstacles()}
                  title="Remove all obstacle cubes"
                >
                  Clear
                </button>
                <button
                  type="button"
                  className="btn-secondary btn-xxs"
                  disabled={disabled}
                  onClick={() => resetPickPlaceObstacle()}
                  title="Reset obstacles back to default single cube"
                >
                  Reset
                </button>
                <button
                  type="button"
                  className={`ik-branch-btn${showLinkCylinders ? ' active' : ''}`}
                  disabled={disabled || enabledObstaclesCount === 0}
                  onClick={toggleShowLinkCylinders}
                  title="Toggle 3D safety cylinders wrapping each arm link"
                >
                  Cylinders
                </button>
                <button
                  type="button"
                  className={`ik-branch-btn${
                    pickPlaceGizmoTarget === 'obstacle_move' ? ' active' : ''
                  }`}
                  disabled={disabled || !selectedObstacle || !selectedEnabled}
                  onClick={() =>
                    setPickPlaceGizmoTarget(
                      pickPlaceGizmoTarget === 'obstacle_move' ? 'none' : 'obstacle_move',
                    )
                  }
                  title="Toggle 3D move gizmo on selected obstacle cube"
                >
                  Move
                </button>
                <button
                  type="button"
                  className={`ik-branch-btn${
                    pickPlaceGizmoTarget === 'obstacle_scale' ? ' active' : ''
                  }`}
                  disabled={disabled || !selectedObstacle || !selectedEnabled}
                  onClick={() =>
                    setPickPlaceGizmoTarget(
                      pickPlaceGizmoTarget === 'obstacle_scale' ? 'none' : 'obstacle_scale',
                    )
                  }
                  title="Toggle 3D scale gizmo on selected obstacle cube"
                >
                  Scale
                </button>
              </div>
            </div>

            {pickPlaceObstacles.length > 0 && (
              <div className="pp-slots-bar pp-obs-chips-bar" role="region" aria-label="Obstacle cubes">
                <span className="pp-slots-label">Cubes</span>
                <div className="pp-slots-list">
                  {pickPlaceObstacles.map((obs) => {
                    const isSelected = selectedObstacle?.id === obs.id;
                    return (
                      <div
                        key={obs.id}
                        className={`pp-slot-chip pp-obs-chip${
                          isSelected ? ' pp-slot-active' : ''
                        }${obs.enabled ? '' : ' pp-obs-chip-off'}`}
                      >
                        <input
                          type="checkbox"
                          className="pp-obs-chip-check"
                          disabled={disabled}
                          checked={obs.enabled}
                          aria-label={`Enable ${obs.name}`}
                          onChange={(e) =>
                            updateObstacleCube(obs.id, { enabled: e.target.checked })
                          }
                        />
                        <button
                          type="button"
                          className="pp-slot-name-btn"
                          disabled={disabled}
                          onClick={() => selectObstacle(obs.id)}
                          title={`Select ${obs.name} (${Math.round(obs.centerWorld[0] * 1000)}, ${Math.round(obs.centerWorld[1] * 1000)}, ${Math.round(obs.centerWorld[2] * 1000)} mm)`}
                        >
                          {obs.name}
                        </button>
                        <button
                          type="button"
                          className="pp-slot-icon-btn pp-slot-delete"
                          disabled={disabled}
                          aria-label={`Delete ${obs.name}`}
                          title={`Delete ${obs.name}`}
                          onClick={() => removeObstacleCube(obs.id)}
                        >
                          <IconTrash size={10} />
                        </button>
                      </div>
                    );
                  })}
                </div>
              </div>
            )}

            <div className="pp-obstacle-grid">
              {selectedObstacle ? (
                <>
                  <div className="pp-obstacle-field">
                    <div className="pp-point-head">
                      <span className="meta-label">{selectedObstacle.name} Position (mm)</span>
                    </div>
                    <PointInputs
                      valuesM={selectedObstacle.centerWorld}
                      disabled={disabled || !selectedEnabled}
                      ariaPrefix="Obstacle position"
                      onCommitM={(nextM) =>
                        updateObstacleCube(selectedObstacle.id, { centerWorld: nextM })
                      }
                    />
                  </div>

                  <div className="pp-obstacle-field">
                    <div className="pp-point-head">
                      <span className="meta-label">{selectedObstacle.name} Size (mm)</span>
                      <span className="ik-reach-meta">
                        {Math.round(selectedObstacle.sizeM[0] * 1000)}×
                        {Math.round(selectedObstacle.sizeM[1] * 1000)}×
                        {Math.round(selectedObstacle.sizeM[2] * 1000)}
                      </span>
                    </div>
                    <PointInputs
                      valuesM={selectedObstacle.sizeM}
                      disabled={disabled || !selectedEnabled}
                      ariaPrefix="Obstacle size"
                      onCommitM={(nextM) =>
                        updateObstacleCube(selectedObstacle.id, { sizeM: nextM })
                      }
                    />
                    <div className="pp-obstacle-radius-row">
                      <span className="pp-limit-tag">All</span>
                      <input
                        type="range"
                        className="precision-slider"
                        min={OBSTACLE_MIN_SIZE_M * 1000}
                        max={250}
                        step={2}
                        disabled={disabled || !selectedEnabled}
                        aria-label="Obstacle uniform scale slider"
                        value={Math.min(
                          250,
                          Math.round(
                            ((selectedObstacle.sizeM[0] +
                              selectedObstacle.sizeM[1] +
                              selectedObstacle.sizeM[2]) /
                              3) *
                              1000,
                          ),
                        )}
                        onPointerDown={() => {
                          obstacleScaleDragCleanupRef.current?.();
                          const end = () => {
                            window.removeEventListener('pointerup', end);
                            window.removeEventListener('pointercancel', end);
                            obstacleScaleDragCleanupRef.current = null;
                            flushObstacleRegen();
                          };
                          window.addEventListener('pointerup', end, { once: true });
                          window.addEventListener('pointercancel', end, { once: true });
                          obstacleScaleDragCleanupRef.current = () => {
                            window.removeEventListener('pointerup', end);
                            window.removeEventListener('pointercancel', end);
                          };
                        }}
                        onChange={(e) => {
                          const targetAvgM = Number(e.target.value) * MM_TO_M;
                          const cur = selectedObstacle.sizeM;
                          const avg = (cur[0] + cur[1] + cur[2]) / 3;
                          const nextSize: Vec3 =
                            avg > 1e-4
                              ? [
                                  Math.max(
                                    OBSTACLE_MIN_SIZE_M,
                                    Math.min(OBSTACLE_MAX_SIZE_M, (cur[0] / avg) * targetAvgM),
                                  ),
                                  Math.max(
                                    OBSTACLE_MIN_SIZE_M,
                                    Math.min(OBSTACLE_MAX_SIZE_M, (cur[1] / avg) * targetAvgM),
                                  ),
                                  Math.max(
                                    OBSTACLE_MIN_SIZE_M,
                                    Math.min(OBSTACLE_MAX_SIZE_M, (cur[2] / avg) * targetAvgM),
                                  ),
                                ]
                              : [targetAvgM, targetAvgM, targetAvgM];
                          updateObstacleCube(
                            selectedObstacle.id,
                            { sizeM: nextSize },
                            { regenerate: false },
                          );
                          scheduleObstacleRegen();
                        }}
                        onKeyUp={flushObstacleRegen}
                        onBlur={flushObstacleRegen}
                      />
                    </div>
                  </div>
                </>
              ) : (
                <div className="pp-obs-empty-state">
                  No obstacles in scene. Click <strong>+ Cube</strong> or choose{' '}
                  <strong>Slalom</strong>, <strong>Gate</strong>, or <strong>Random 3</strong>.
                </div>
              )}

              <div className="pp-obstacle-field">
                <span className="meta-label">Safety Radius &amp; Link Cylinder (mm)</span>
                {selectedObstacle && (
                  <div className="pp-obstacle-radius-row">
                    <span className="pp-limit-tag">Rad</span>
                    <input
                      type="range"
                      className="precision-slider"
                      min={OBSTACLE_MIN_SAFETY_RADIUS_M * 1000}
                      max={OBSTACLE_MAX_SAFETY_RADIUS_M * 1000}
                      step={1}
                      disabled={disabled || !selectedEnabled}
                      aria-label="Obstacle safety radius slider"
                      value={Math.round(selectedObstacle.safetyRadiusM * 1000)}
                      onPointerDown={() => {
                        obstacleRadiusDragCleanupRef.current?.();
                        const end = () => {
                          window.removeEventListener('pointerup', end);
                          window.removeEventListener('pointercancel', end);
                          obstacleRadiusDragCleanupRef.current = null;
                          flushObstacleRegen();
                        };
                        window.addEventListener('pointerup', end, { once: true });
                        window.addEventListener('pointercancel', end, { once: true });
                        obstacleRadiusDragCleanupRef.current = () => {
                          window.removeEventListener('pointerup', end);
                          window.removeEventListener('pointercancel', end);
                        };
                      }}
                      onChange={(e) => {
                        updateObstacleCube(
                          selectedObstacle.id,
                          { safetyRadiusM: Number(e.target.value) * MM_TO_M },
                          { regenerate: false },
                        );
                        scheduleObstacleRegen();
                      }}
                      onKeyUp={flushObstacleRegen}
                      onBlur={flushObstacleRegen}
                    />
                    <BoundedMmInput
                      valueMm={selectedObstacle.safetyRadiusM * 1000}
                      minMm={OBSTACLE_MIN_SAFETY_RADIUS_M * 1000}
                      maxMm={OBSTACLE_MAX_SAFETY_RADIUS_M * 1000}
                      ariaLabel="Obstacle safety radius mm"
                      disabled={disabled || !selectedEnabled}
                      onCommitMm={(mm) =>
                        updateObstacleCube(selectedObstacle.id, { safetyRadiusM: mm * MM_TO_M })
                      }
                    />
                  </div>
                )}
                <div className="pp-obstacle-radius-row">
                  <span className="pp-limit-tag">Cyl</span>
                  <input
                    type="range"
                    className="precision-slider"
                    min={MIN_LINK_CYLINDER_RADIUS_M * 1000}
                    max={MAX_LINK_CYLINDER_RADIUS_M * 1000}
                    step={1}
                    disabled={disabled}
                    aria-label="Arm link cylinder radius slider"
                    value={Math.round(linkCylinderRadiusM * 1000)}
                    onPointerDown={() => {
                      obstacleRadiusDragCleanupRef.current?.();
                      const end = () => {
                        window.removeEventListener('pointerup', end);
                        window.removeEventListener('pointercancel', end);
                        obstacleRadiusDragCleanupRef.current = null;
                        flushObstacleRegen();
                      };
                      window.addEventListener('pointerup', end, { once: true });
                      window.addEventListener('pointercancel', end, { once: true });
                      obstacleRadiusDragCleanupRef.current = () => {
                        window.removeEventListener('pointerup', end);
                        window.removeEventListener('pointercancel', end);
                      };
                    }}
                    onChange={(e) => {
                      setLinkCylinderRadiusM(Number(e.target.value) * MM_TO_M, {
                        regenerate: false,
                      });
                      scheduleObstacleRegen();
                    }}
                    onKeyUp={flushObstacleRegen}
                    onBlur={flushObstacleRegen}
                  />
                  <BoundedMmInput
                    valueMm={linkCylinderRadiusM * 1000}
                    minMm={MIN_LINK_CYLINDER_RADIUS_M * 1000}
                    maxMm={MAX_LINK_CYLINDER_RADIUS_M * 1000}
                    ariaLabel="Arm link cylinder radius mm"
                    disabled={disabled}
                    onCommitMm={(mm) => setLinkCylinderRadiusM(mm * MM_TO_M)}
                  />
                </div>
                <span className="ik-reach-meta">
                  {selectedObstacle
                    ? `Total clearance: ${radMm + cylMm} mm (${radMm} rad + ${cylMm} cyl)`
                    : `Shared link cylinder radius: ${cylMm} mm`}
                </span>
              </div>
            </div>
          </div>
        );
      })()}

      {/* Full-width row: Per-Joint Angle Limits (Lower & Upper, Slider + Textbox) */}
      <div className="ik-card pp-limits-card">
        <div className="ik-card-head">
          <span className="ik-card-title">Joint Angle Limits (°)</span>
          <div className="pp-limits-head-right">
            <span className="ik-meta-tag">
              {activeLimitCount > 0 ? `${activeLimitCount} active` : 'Continuous'}
            </span>
            <button
              type="button"
              className="btn-primary btn-xxs btn-icon-label"
              disabled={disabled}
              onClick={() => saveCurrentAngleLimitsToSlot()}
              title={
                activeSlot
                  ? `Save current limits to "${activeSlot.name}" (03_CONFIGURATIONS/joints/)`
                  : 'Save current limits into a new slot (03_CONFIGURATIONS/joints/)'
              }
            >
              <IconSave size={10} />
              <span>Save</span>
            </button>
            <button
              type="button"
              className="btn-secondary btn-xxs btn-icon-label"
              disabled={disabled}
              onClick={() => addAngleLimitSlot()}
              title="Add a new slot with current joint angle limits"
            >
              <IconPlus size={10} />
              <span>Slot</span>
            </button>
            <button
              type="button"
              className="btn-secondary btn-xxs"
              disabled={disabled || activeLimitCount === 0}
              onClick={() => resetPickPlaceJointAngleLimits()}
              title="Disable all path joint angle limits and reset bounds to -180° / 180°"
            >
              Reset
            </button>
          </div>
        </div>

        <div className="pp-limits-grid">
          {JOINT_ORDER.map((jid) => {
            const lim = pickPlaceJointAngleLimits[jid];
            const joint = joints[jid];
            const hasSwept = Boolean(
              pickPlacePlan?.valid && pickPlacePlan.activeJointIds.includes(jid),
            );
            const swept = hasSwept ? pickPlacePlan!.jointAngleStats[jid] : null;
            const rangeText = swept
              ? `${swept.minDeg.toFixed(0)}..${swept.maxDeg.toFixed(0)}°`
              : joint.limits != null
                ? 'Mech'
                : 'Free';
            const rangeTitle = swept
              ? `Swept range across generated path: ${swept.minDeg.toFixed(1)}° to ${swept.maxDeg.toFixed(1)}°`
              : joint.limits != null
                ? `Mechanical limit active in Joint Editor (${((joint.limits.min * 180) / Math.PI).toFixed(0)}° to ${((joint.limits.max * 180) / Math.PI).toFixed(0)}°)`
                : 'No path angle limit active (continuous)';

            return (
              <div
                key={jid}
                className={`pp-limit-cell${lim.enabled ? ' pp-limit-enabled' : ''}`}
              >
                <div className="pp-limit-cell-head">
                  <label className="pp-limit-toggle" title={`Enable ${jid} angle limit for path generation`}>
                    <input
                      type="checkbox"
                      disabled={disabled}
                      checked={lim.enabled}
                      aria-label={`Enable ${jid} angle limit`}
                      onChange={(e) =>
                        setPickPlaceJointAngleLimit(jid, { enabled: e.target.checked })
                      }
                    />
                    <strong className="joint-id-mono">{jid}</strong>
                    <span className="pp-limit-name">{joint.name}</span>
                  </label>
                  <span className="pp-limit-range" title={rangeTitle}>
                    {rangeText}
                  </span>
                </div>

                <div
                  className={`pp-limit-row${
                    pickPlaceLimitPreview?.jointId === jid &&
                    pickPlaceLimitPreview?.bound === 'min'
                      ? ' pp-limit-previewing'
                      : ''
                  }`}
                >
                  <span className="pp-limit-tag">Min</span>
                  <input
                    type="range"
                    className="precision-slider"
                    min={PATH_JOINT_ANGLE_SLIDER_MIN_DEG}
                    max={PATH_JOINT_ANGLE_SLIDER_MAX_DEG}
                    step={1}
                    disabled={disabled}
                    aria-label={`${jid} min angle limit slider`}
                    value={lim.minDeg}
                    onPointerDown={() => beginSliderDragPreview(jid, 'min', lim.minDeg)}
                    onFocus={() =>
                      setPickPlaceLimitPreview({ jointId: jid, bound: 'min', angleDeg: lim.minDeg })
                    }
                    onChange={(e) => {
                      setPickPlaceJointAngleLimit(
                        jid,
                        { minDeg: Number(e.target.value) },
                        { regenerate: false },
                      );
                      const enforced =
                        useAppStore.getState().pickPlaceJointAngleLimits[jid].minDeg;
                      setPickPlaceLimitPreview({ jointId: jid, bound: 'min', angleDeg: enforced });
                    }}
                    onKeyUp={commitSliderRegenerate}
                    onBlur={() => {
                      dragCleanupRef.current?.();
                      dragCleanupRef.current = null;
                      setPickPlaceLimitPreview(null);
                      commitSliderRegenerate();
                    }}
                  />
                  <AngleLimitInput
                    jointId={jid}
                    bound="Min"
                    valueDeg={lim.minDeg}
                    disabled={disabled}
                    onPreviewStart={() =>
                      setPickPlaceLimitPreview({ jointId: jid, bound: 'min', angleDeg: lim.minDeg })
                    }
                    onPreviewChange={(deg) =>
                      setPickPlaceLimitPreview({ jointId: jid, bound: 'min', angleDeg: deg })
                    }
                    onPreviewEnd={() => setPickPlaceLimitPreview(null)}
                    onCommit={(nextDeg) =>
                      setPickPlaceJointAngleLimit(jid, { minDeg: nextDeg }, { regenerate: true })
                    }
                  />
                </div>

                <div
                  className={`pp-limit-row${
                    pickPlaceLimitPreview?.jointId === jid &&
                    pickPlaceLimitPreview?.bound === 'max'
                      ? ' pp-limit-previewing'
                      : ''
                  }`}
                >
                  <span className="pp-limit-tag">Max</span>
                  <input
                    type="range"
                    className="precision-slider"
                    min={PATH_JOINT_ANGLE_SLIDER_MIN_DEG}
                    max={PATH_JOINT_ANGLE_SLIDER_MAX_DEG}
                    step={1}
                    disabled={disabled}
                    aria-label={`${jid} max angle limit slider`}
                    value={lim.maxDeg}
                    onPointerDown={() => beginSliderDragPreview(jid, 'max', lim.maxDeg)}
                    onFocus={() =>
                      setPickPlaceLimitPreview({ jointId: jid, bound: 'max', angleDeg: lim.maxDeg })
                    }
                    onChange={(e) => {
                      setPickPlaceJointAngleLimit(
                        jid,
                        { maxDeg: Number(e.target.value) },
                        { regenerate: false },
                      );
                      const enforced =
                        useAppStore.getState().pickPlaceJointAngleLimits[jid].maxDeg;
                      setPickPlaceLimitPreview({ jointId: jid, bound: 'max', angleDeg: enforced });
                    }}
                    onKeyUp={commitSliderRegenerate}
                    onBlur={() => {
                      dragCleanupRef.current?.();
                      dragCleanupRef.current = null;
                      setPickPlaceLimitPreview(null);
                      commitSliderRegenerate();
                    }}
                  />
                  <AngleLimitInput
                    jointId={jid}
                    bound="Max"
                    valueDeg={lim.maxDeg}
                    disabled={disabled}
                    onPreviewStart={() =>
                      setPickPlaceLimitPreview({ jointId: jid, bound: 'max', angleDeg: lim.maxDeg })
                    }
                    onPreviewChange={(deg) =>
                      setPickPlaceLimitPreview({ jointId: jid, bound: 'max', angleDeg: deg })
                    }
                    onPreviewEnd={() => setPickPlaceLimitPreview(null)}
                    onCommit={(nextDeg) =>
                      setPickPlaceJointAngleLimit(jid, { maxDeg: nextDeg }, { regenerate: true })
                    }
                  />
                </div>
              </div>
            );
          })}
        </div>

        <div className="pp-slots-bar" role="region" aria-label="Saved angle limit slots">
          <span className="pp-slots-label">Slots</span>
          <div className="pp-slots-list">
            {pickPlaceAngleLimitSlots.length === 0 ? (
              <span className="pp-slots-empty">
                No saved slots — click Save or + Slot to store J1–J4 limits (saved to 03_CONFIGURATIONS/joints/).
              </span>
            ) : (
              pickPlaceAngleLimitSlots.map((slot) => {
                const isActive = slot.id === activeAngleLimitSlotId;
                const isRenaming = slot.id === renamingSlotId;
                return (
                  <div
                    key={slot.id}
                    className={`pp-slot-chip${isActive ? ' pp-slot-active' : ''}`}
                  >
                    {isRenaming ? (
                      <input
                        type="text"
                        className="pp-slot-rename-input"
                        autoFocus
                        aria-label={`Rename ${slot.name}`}
                        value={slotNameDraft}
                        onChange={(e) => setSlotNameDraft(e.target.value)}
                        onBlur={() => {
                          renameAngleLimitSlot(slot.id, slotNameDraft);
                          setRenamingSlotId(null);
                        }}
                        onKeyDown={(e) => {
                          if (e.key === 'Enter') {
                            renameAngleLimitSlot(slot.id, slotNameDraft);
                            setRenamingSlotId(null);
                          } else if (e.key === 'Escape') {
                            setRenamingSlotId(null);
                          }
                        }}
                      />
                    ) : (
                      <button
                        type="button"
                        className="pp-slot-name-btn"
                        disabled={disabled}
                        onClick={() => loadAngleLimitSlot(slot.id)}
                        onDoubleClick={() => {
                          setRenamingSlotId(slot.id);
                          setSlotNameDraft(slot.name);
                        }}
                        title={`${formatSlotLimitsSummary(slot)} (click to load, double-click to rename)`}
                      >
                        {slot.name}
                      </button>
                    )}
                    <div className="pp-slot-actions">
                      <button
                        type="button"
                        className="pp-slot-icon-btn"
                        disabled={disabled}
                        aria-label={`Save current limits to ${slot.name}`}
                        title={`Overwrite "${slot.name}" with current limits`}
                        onClick={() => saveCurrentAngleLimitsToSlot(slot.id)}
                      >
                        <IconSave size={10} />
                      </button>
                      <button
                        type="button"
                        className="pp-slot-icon-btn"
                        aria-label={`Download ${slot.name}`}
                        title={`Download "${slot.name}" as JSON`}
                        onClick={() => {
                          const filename = downloadAngleLimitSlot(slot);
                          setStatusMessage(`Downloaded "${slot.name}" as ${filename}.`);
                        }}
                      >
                        <IconDownload size={10} />
                      </button>
                      <button
                        type="button"
                        className="pp-slot-icon-btn pp-slot-delete"
                        aria-label={`Delete ${slot.name}`}
                        title={`Delete "${slot.name}"`}
                        onClick={() => deleteAngleLimitSlot(slot.id)}
                      >
                        <IconTrash size={10} />
                      </button>
                    </div>
                  </div>
                );
              })
            )}
            <button
              type="button"
              className="pp-slot-add-btn"
              disabled={disabled}
              aria-label="Add new angle limit slot"
              title="Add a new slot with current joint angle limits"
              onClick={() => addAngleLimitSlot()}
            >
              <IconPlus size={10} />
              <span>Add Slot</span>
            </button>
          </div>
        </div>
      </div>
    </div>
  );
}
