import { useEffect, useMemo, useState } from 'react';
import { extract2DofGeometry } from '../core/kinematics/AnalyticalIk2Dof';
import { extract3DofGeometry } from '../core/kinematics/AnalyticalIk3Dof';
import {
  computeCurrentToolPitchRad,
  extract4DofGeometry,
} from '../core/kinematics/AnalyticalIk4Dof';
import { getDrivingJointIds } from '../core/kinematics/InverseKinematicsSolver';
import {
  computeEndEffectorWorldPose,
  computeForwardKinematics,
  computeJointOutput,
  JOINT_ORDER,
} from '../core/kinematics/KinematicsEngine';
import { useAppStore } from '../state/useAppStore';
import type { IkSolverMode, Vec3 } from '../core/types';

const RAD_TO_DEG = 180 / Math.PI;
const M_TO_MM = 1000;
const MM_TO_M = 0.001;

function fmtMm(m: number): string {
  const mm = m * M_TO_MM;
  return (Math.abs(mm) < 0.005 ? 0 : mm).toFixed(1);
}

interface MmVecInputsProps {
  valuesM: Vec3;
  stepMm?: number;
  disabled?: boolean;
  onCommitM: (nextM: Vec3) => void;
  ariaPrefix: string;
}

function MmVecInputs({
  valuesM,
  stepMm = 5,
  disabled = false,
  onCommitM,
  ariaPrefix,
}: MmVecInputsProps) {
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
            step={stepMm}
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

export function IkControlView() {
  const components = useAppStore((s) => s.components);
  const joints = useAppStore((s) => s.joints);
  const transmissions = useAppStore((s) => s.transmissions);
  const ikLiveSolve = useAppStore((s) => s.ikLiveSolve);
  const ikSolverMode = useAppStore((s) => s.ikSolverMode);
  const ikPitchMode = useAppStore((s) => s.ikPitchMode);
  const ikTargetPitchDeg = useAppStore((s) => s.ikTargetPitchDeg);
  const j4OrientationLockEnabled = useAppStore((s) => s.j4OrientationLockEnabled);
  const ikBranchPreference = useAppStore((s) => s.ikBranchPreference);
  const ikEndEffector = useAppStore((s) => s.ikEndEffector);
  const ikTargetWorld = useAppStore((s) => s.ikTargetWorld);
  const ikLastResult = useAppStore((s) => s.ikLastResult);
  const ikWarning = useAppStore((s) => s.ikWarning);
  const hardwareState = useAppStore((s) => s.hardwareState);
  const hardwareTargetJoint = useAppStore((s) => s.hardwareTargetJoint);

  const setIkLiveSolve = useAppStore((s) => s.setIkLiveSolve);
  const setIkSolverMode = useAppStore((s) => s.setIkSolverMode);
  const setIkPitchMode = useAppStore((s) => s.setIkPitchMode);
  const setIkTargetPitchDeg = useAppStore((s) => s.setIkTargetPitchDeg);
  const setIkBranchPreference = useAppStore((s) => s.setIkBranchPreference);
  const setIkEndEffector = useAppStore((s) => s.setIkEndEffector);
  const setIkTargetWorld = useAppStore((s) => s.setIkTargetWorld);
  const snapIkTargetToCurrentTcp = useAppStore((s) => s.snapIkTargetToCurrentTcp);
  const solveIkToTarget = useAppStore((s) => s.solveIkToTarget);

  const fk = useMemo(
    () => computeForwardKinematics(components, joints, transmissions),
    [components, joints, transmissions],
  );

  const tcpPose = useMemo(
    () => computeEndEffectorWorldPose(components, fk.effectiveLocalTransforms, ikEndEffector),
    [components, fk, ikEndEffector],
  );

  const drivingJointIds = useMemo(
    () =>
      ikEndEffector
        ? getDrivingJointIds(ikEndEffector.componentId, components, joints, transmissions)
        : [],
    [ikEndEffector, components, joints, transmissions],
  );

  const geom4Dof = useMemo(
    () => extract4DofGeometry(components, joints, transmissions, ikEndEffector),
    [components, joints, transmissions, ikEndEffector],
  );

  const liveToolPitchDeg = useMemo(() => {
    if (!geom4Dof) return null;
    const rad = computeCurrentToolPitchRad(components, joints, transmissions, ikEndEffector);
    return rad !== null ? rad * RAD_TO_DEG : null;
  }, [geom4Dof, components, joints, transmissions, ikEndEffector]);

  const geom3Dof = useMemo(
    () =>
      geom4Dof
        ? null
        : extract3DofGeometry(components, joints, transmissions, ikEndEffector),
    [geom4Dof, components, joints, transmissions, ikEndEffector],
  );

  const geom2Dof = useMemo(
    () =>
      geom4Dof || geom3Dof
        ? null
        : extract2DofGeometry(components, joints, transmissions, ikEndEffector),
    [geom4Dof, geom3Dof, components, joints, transmissions, ikEndEffector],
  );

  const [pitchDraft, setPitchDraft] = useState<string>(ikTargetPitchDeg.toFixed(0));
  const [editingPitch, setEditingPitch] = useState(false);

  useEffect(() => {
    if (editingPitch) return;
    if (ikPitchMode === 'fixed') {
      setPitchDraft(ikTargetPitchDeg.toFixed(0));
    } else if (liveToolPitchDeg !== null) {
      setPitchDraft(liveToolPitchDeg.toFixed(0));
    }
  }, [ikPitchMode, ikTargetPitchDeg, liveToolPitchDeg, editingPitch]);

  const commitPitchDraft = (raw: string) => {
    const parsed = Number(raw);
    if (!Number.isFinite(parsed)) {
      setPitchDraft(
        (ikPitchMode === 'fixed' ? ikTargetPitchDeg : (liveToolPitchDeg ?? 0)).toFixed(0),
      );
      return;
    }
    setIkTargetPitchDeg(parsed, { animate: true });
  };

  const isJ1J2Chain =
    drivingJointIds.length === 2 && drivingJointIds[0] === 'J1' && drivingJointIds[1] === 'J2';

  const componentList = useMemo(
    () => Object.values(components).sort((a, b) => a.name.localeCompare(b.name)),
    [components],
  );

  const activeTarget: Vec3 = ikTargetWorld ?? tcpPose?.position ?? [0, 0, 0];
  const localOffset: Vec3 = ikEndEffector?.localOffset ?? [0, 0, 0];
  const hasComponents = componentList.length > 0;

  let statusDotClass = 'status-dot';
  let statusText = 'Ready';
  if (ikLastResult) {
    const errText = Number.isFinite(ikLastResult.positionErrorM)
      ? ` · ${(ikLastResult.positionErrorM * M_TO_MM).toFixed(2)} mm`
      : '';
    if (ikLastResult.status === 'reached') {
      statusDotClass = 'status-dot dot-ok';
      statusText = `Reached${errText}`;
    } else if (ikLastResult.status === 'singularity_blocked') {
      statusDotClass = 'status-dot dot-error';
      statusText = 'Singularity Blocked';
    } else if (ikLastResult.status === 'jump_blocked') {
      statusDotClass = 'status-dot dot-error';
      statusText = 'Jump Blocked';
    } else if (ikLastResult.status === 'limit_clamped') {
      statusDotClass = 'status-dot dot-warn';
      statusText = ikLastResult.blocked ? 'Limit Blocked · Held' : `Limit Clamped${errText}`;
    } else if (ikLastResult.status === 'unreachable') {
      statusDotClass = 'status-dot dot-warn';
      statusText = ikLastResult.blocked ? 'Unreachable · Held' : `Closest Pose${errText}`;
    } else {
      statusDotClass = 'status-dot dot-error';
      statusText =
        ikLastResult.status === 'no_driving_joints' ? 'No Driving Joints' : 'Invalid TCP';
    }
  }

  const dofSummary =
    drivingJointIds.length > 0
      ? `${drivingJointIds.length}-DOF (${drivingJointIds[0]}${drivingJointIds.length > 1 ? `–${drivingJointIds[drivingJointIds.length - 1]}` : ''})`
      : 'No joints';

  const solverTelemetry = ikLastResult
    ? ikLastResult.solverUsed === 'analytical_4dof'
      ? 'Analytical 4-DOF'
      : ikLastResult.solverUsed === 'analytical_3dof'
        ? 'Analytical 3-DOF'
        : ikLastResult.solverUsed === 'analytical_2dof'
          ? 'Analytical 2-DOF'
          : `DLS · ${ikLastResult.iterations} iter`
    : ikSolverMode === 'analytical'
      ? geom4Dof
        ? 'Analytical 4-DOF'
        : geom3Dof
          ? 'Analytical 3-DOF'
          : geom2Dof
            ? 'Analytical 2-DOF'
            : 'Analytical'
      : 'Numerical DLS';

  return (
    <div className="ik-grid">
      {/* Col 1: Target (mm) */}
      <div className="ik-card">
        <div className="ik-card-head">
          <span className="ik-card-title">Target (mm)</span>
          <span className="ik-status-inline">
            <span className={statusDotClass} />
            <span>{statusText}</span>
          </span>
        </div>

        <MmVecInputs
          valuesM={activeTarget}
          stepMm={5}
          disabled={!ikEndEffector || !hasComponents}
          ariaPrefix="IK target"
          onCommitM={(nextPos) =>
            setIkTargetWorld(nextPos, {
              solve: ikLiveSolve,
              multiStart: false,
              animate: true,
              isLiveDrag: false,
            })
          }
        />

        <div className="ik-actions-row">
          <button
            type="button"
            className="btn-primary btn-xs"
            disabled={!ikEndEffector || drivingJointIds.length === 0}
            onClick={() =>
              solveIkToTarget(undefined, {
                multiStart: false,
                animate: true,
                isLiveDrag: false,
              })
            }
          >
            Solve
          </button>
          <button
            type="button"
            className="btn-secondary btn-xs"
            disabled={!tcpPose}
            onClick={snapIkTargetToCurrentTcp}
          >
            Snap to TCP
          </button>
          <label
            className="ik-live-toggle"
            title="Solve automatically while dragging target gizmo or editing coordinates"
          >
            <input
              type="checkbox"
              checked={ikLiveSolve}
              onChange={(e) => setIkLiveSolve(e.target.checked)}
            />
            <span>Live</span>
          </label>
        </div>

        {ikWarning ? (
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
        ) : hardwareState === 'connected' ? (
          <div className="ik-note ik-hw-warn">
            Live ESP32 telemetry on {hardwareTargetJoint} may overwrite IK angles.
          </div>
        ) : j4OrientationLockEnabled && ikSolverMode === 'numerical_dls' ? (
          <div className="ik-note ik-hw-warn">
            Switch solver to Analytical for exact J4 ground-angle lock.
          </div>
        ) : ikLastResult?.message ? (
          <div className="ik-note" title={ikLastResult.message}>
            {ikLastResult.message}
          </div>
        ) : null}
      </div>

      {/* Col 2: End-Effector & Solver */}
      <div className="ik-card">
        <div className="ik-card-head">
          <span className="ik-card-title">End-Effector &amp; Solver</span>
          <span className="ik-meta-tag">{dofSummary}</span>
        </div>

        <div className="ik-pair-row">
          <select
            className="ik-select"
            aria-label="End-effector component"
            disabled={!hasComponents}
            value={ikEndEffector?.componentId ?? ''}
            onChange={(e) => {
              const cid = e.target.value;
              if (cid) {
                setIkEndEffector({ componentId: cid, localOffset: [0, 0, 0] });
              }
            }}
          >
            {!hasComponents && <option value="">No CAD loaded</option>}
            {componentList.map((c) => (
              <option key={c.id} value={c.id}>
                {c.name}
              </option>
            ))}
          </select>
          <select
            className="ik-select ik-select-solver"
            value={ikSolverMode}
            onChange={(e) => setIkSolverMode(e.target.value as IkSolverMode)}
            aria-label="IK solver mode"
          >
            <option value="analytical">Analytical</option>
            <option value="numerical_dls">Numerical DLS</option>
          </select>
        </div>

        <div className="ik-field-inline">
          <span className="meta-label">TCP offset (mm)</span>
          <MmVecInputs
            valuesM={localOffset}
            stepMm={5}
            disabled={!ikEndEffector}
            ariaPrefix="TCP offset"
            onCommitM={(nextOffset) => {
              if (!ikEndEffector) return;
              setIkEndEffector({ componentId: ikEndEffector.componentId, localOffset: nextOffset });
            }}
          />
        </div>

        {geom4Dof && ikSolverMode === 'analytical' && (
          <div className="ik-pitch-row" role="group" aria-label="Tool pitch control">
            <span className="meta-label">Pitch</span>
            <button
              type="button"
              className={`ik-branch-btn${ikPitchMode === 'auto' ? ' active' : ''}`}
              onClick={() => setIkPitchMode('auto')}
            >
              Auto
            </button>
            {[0, -90, 90].map((deg) => (
              <button
                key={deg}
                type="button"
                className={`ik-branch-btn${
                  ikPitchMode === 'fixed' && Math.abs(ikTargetPitchDeg - deg) < 0.5
                    ? ' active'
                    : ''
                }`}
                onClick={() => setIkTargetPitchDeg(deg, { animate: true })}
                title={`Fix tool pitch to ${deg > 0 ? `+${deg}` : deg}° (${
                  deg === 0 ? 'horizontal' : deg < 0 ? 'straight down' : 'straight up'
                })`}
              >
                {deg > 0 ? `+${deg}°` : `${deg}°`}
              </button>
            ))}
            <label className="ik-pitch-input-wrap" title="Custom tool pitch in degrees (-180 to 180)">
              <input
                type="number"
                className="ik-pitch-input"
                min={-180}
                max={180}
                step={5}
                aria-label="Tool pitch degrees"
                value={pitchDraft}
                onFocus={() => setEditingPitch(true)}
                onChange={(e) => setPitchDraft(e.target.value)}
                onBlur={() => {
                  setEditingPitch(false);
                  commitPitchDraft(pitchDraft);
                }}
                onKeyDown={(e) => {
                  if (e.key === 'Enter') {
                    setEditingPitch(false);
                    commitPitchDraft(pitchDraft);
                    (e.target as HTMLInputElement).blur();
                  } else if (e.key === 'Escape') {
                    setEditingPitch(false);
                    setPitchDraft(
                      (ikPitchMode === 'fixed' ? ikTargetPitchDeg : (liveToolPitchDeg ?? 0)).toFixed(
                        0,
                      ),
                    );
                    (e.target as HTMLInputElement).blur();
                  }
                }}
              />
              <span className="ik-pitch-unit">°</span>
            </label>
          </div>
        )}

        {ikLastResult?.branches && ikLastResult.branches.length > 1 && (
          <div className="ik-branch-row" role="group" aria-label="Analytical IK branch selection">
            <button
              type="button"
              className={`ik-branch-btn${ikBranchPreference === 'auto' ? ' active' : ''}`}
              onClick={() => setIkBranchPreference('auto')}
            >
              Auto
            </button>
            {ikLastResult.branches.map((b) => {
              const isSelected = ikLastResult.selectedBranchIndex === b.branchIndex;
              const isNamed =
                ikLastResult.solverUsed === 'analytical_4dof' ||
                ikLastResult.solverUsed === 'analytical_3dof';
              const angleParts = JOINT_ORDER.filter(
                (jid) => b.outputAnglesRad[jid] !== undefined,
              ).map((jid) => `${jid}=${((b.outputAnglesRad[jid] ?? 0) * RAD_TO_DEG).toFixed(0)}°`);
              const j1Deg = ((b.outputAnglesRad.J1 ?? 0) * RAD_TO_DEG).toFixed(0);
              const j2Deg = ((b.outputAnglesRad.J2 ?? 0) * RAD_TO_DEG).toFixed(0);
              const label = isNamed ? b.label : `B${b.branchIndex + 1} (${j1Deg}°, ${j2Deg}°)`;
              return (
                <button
                  key={b.branchIndex}
                  type="button"
                  className={`ik-branch-btn${isSelected ? ' active' : ''}`}
                  onClick={() => setIkBranchPreference(b.branchIndex as 0 | 1 | 2 | 3)}
                  title={`${b.label}: ${angleParts.join(', ')}, err=${(b.positionErrorM * M_TO_MM).toFixed(2)} mm`}
                >
                  {label}
                </button>
              );
            })}
          </div>
        )}
      </div>

      {/* Col 3: Live Pose */}
      <div className="ik-card">
        <div className="ik-card-head">
          <span className="ik-card-title">Live Pose</span>
          <span className="ik-meta-tag">{solverTelemetry}</span>
        </div>

        <div className="ik-tcp-readout">
          <span className="meta-label">TCP (mm)</span>
          <span className="ik-mono">
            {tcpPose
              ? `${fmtMm(tcpPose.position[0])}, ${fmtMm(tcpPose.position[1])}, ${fmtMm(tcpPose.position[2])}`
              : '—'}
          </span>
        </div>

        {geom4Dof ? (
          <div className="ik-reach-meta">
            <span>
              L₁ {fmtMm(geom4Dof.link1LengthM)} · L₂ {fmtMm(geom4Dof.link2LengthM)} · L₃{' '}
              {fmtMm(geom4Dof.link3LengthM)} mm
              {liveToolPitchDeg !== null ? ` · Pitch ${liveToolPitchDeg.toFixed(1)}°` : ''}
            </span>
          </div>
        ) : geom3Dof ? (
          <div className="ik-reach-meta">
            <span>
              L₁ {fmtMm(geom3Dof.link1LengthM)} · L₂ {fmtMm(geom3Dof.link2LengthM)} mm
            </span>
            {ikSolverMode === 'analytical' && drivingJointIds.includes('J4') && (
              <span className="ik-hw-warn"> · J4 held</span>
            )}
          </div>
        ) : geom2Dof ? (
          <div className="ik-reach-meta">
            R ≈ {fmtMm(geom2Dof.effectiveRadiusM)} mm · Z [{fmtMm(geom2Dof.zMinWorldM)},{' '}
            {fmtMm(geom2Dof.zMaxWorldM)}]
          </div>
        ) : (
          ikSolverMode === 'analytical' &&
          drivingJointIds.length > 0 &&
          !isJ1J2Chain && (
            <div className="ik-reach-meta ik-hw-warn">
              Auto-fallback to Numerical DLS ({drivingJointIds.length}-DOF)
            </div>
          )
        )}

        <div className="ik-joint-table" role="table" aria-label="IK joint solution">
          {JOINT_ORDER.map((jid) => {
            const j = joints[jid];
            const out = computeJointOutput(j, transmissions);
            const isActive = drivingJointIds.includes(jid);
            return (
              <div
                key={jid}
                className={`ik-joint-row${isActive ? ' ik-joint-active' : ''}`}
                role="row"
              >
                <span className="ik-j-id">{jid}</span>
                <span className="ik-j-val">
                  {out.configured ? `${(out.outputAngleRad * RAD_TO_DEG).toFixed(1)}°` : '—'}
                </span>
                <span className="ik-j-motor">
                  {out.configured ? `${(j.motorAngleRad * RAD_TO_DEG).toFixed(0)}°` : '—'}
                </span>
              </div>
            );
          })}
        </div>
      </div>
    </div>
  );
}
