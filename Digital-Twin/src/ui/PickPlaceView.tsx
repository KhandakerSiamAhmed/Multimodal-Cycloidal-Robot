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
  evaluatePickPlacePlan,
  PATH_JOINT_ANGLE_SLIDER_MAX_DEG,
  PATH_JOINT_ANGLE_SLIDER_MIN_DEG,
} from '../core/trajectory/PickPlacePlanner';
import { useAppStore } from '../state/useAppStore';
import type { JointAngleLimitSlot, JointId, MotionProfileType, Vec3 } from '../core/types';
import {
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
  onCommitM: (nextM: Vec3) => void;
}

function PointInputs({ valuesM, disabled = false, ariaPrefix, onCommitM }: PointInputsProps) {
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
    onCommitM(nextM);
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
  const j4OrientationLockEnabled = useAppStore((s) => s.j4OrientationLockEnabled);
  const j4LockedAngleDeg = useAppStore((s) => s.j4LockedAngleDeg);

  const setPickPointWorld = useAppStore((s) => s.setPickPointWorld);
  const setPlacePointWorld = useAppStore((s) => s.setPlacePointWorld);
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
  const setStatusMessage = useAppStore((s) => s.setStatusMessage);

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

        <div className="pp-point-block">
          <div className="pp-point-head">
            <span className="pp-point-label">
              <span className="pp-dot pp-dot-pick" />
              <span>Pick (P1)</span>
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
            ariaPrefix="Pick point"
            onCommitM={setPickPointWorld}
          />
        </div>

        <div className="pp-point-block">
          <div className="pp-point-head">
            <span className="pp-point-label">
              <span className="pp-dot pp-dot-place" />
              <span>Place (P2)</span>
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
            ariaPrefix="Place point"
            onCommitM={setPlacePointWorld}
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
