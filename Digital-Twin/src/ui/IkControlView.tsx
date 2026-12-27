import { useEffect, useMemo, useState } from 'react';
import { extract2DofGeometry } from '../core/kinematics/AnalyticalIk2Dof';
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
  const ikEnabled = useAppStore((s) => s.ikEnabled);
  const ikLiveSolve = useAppStore((s) => s.ikLiveSolve);
  const ikSolverMode = useAppStore((s) => s.ikSolverMode);
  const ikBranchPreference = useAppStore((s) => s.ikBranchPreference);
  const ikEndEffector = useAppStore((s) => s.ikEndEffector);
  const ikTargetWorld = useAppStore((s) => s.ikTargetWorld);
  const ikLastResult = useAppStore((s) => s.ikLastResult);
  const hardwareState = useAppStore((s) => s.hardwareState);
  const hardwareTargetJoint = useAppStore((s) => s.hardwareTargetJoint);

  const setIkEnabled = useAppStore((s) => s.setIkEnabled);
  const setIkLiveSolve = useAppStore((s) => s.setIkLiveSolve);
  const setIkSolverMode = useAppStore((s) => s.setIkSolverMode);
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

  const geom2Dof = useMemo(
    () => extract2DofGeometry(components, joints, transmissions, ikEndEffector),
    [components, joints, transmissions, ikEndEffector],
  );

  const isJ1J2Chain =
    drivingJointIds.length === 2 && drivingJointIds[0] === 'J1' && drivingJointIds[1] === 'J2';

  const componentList = useMemo(
    () =>
      Object.values(components).sort((a, b) => a.name.localeCompare(b.name)),
    [components],
  );

  const activeTarget: Vec3 = ikTargetWorld ?? tcpPose?.position ?? [0, 0, 0];
  const localOffset: Vec3 = ikEndEffector?.localOffset ?? [0, 0, 0];
  const hasComponents = componentList.length > 0;

  let statusClass = 'ik-status-badge ik-status-idle';
  let statusLabel = 'Ready';
  if (ikLastResult) {
    if (ikLastResult.status === 'reached') {
      statusClass = 'ik-status-badge ik-status-reached';
      statusLabel = 'Reached';
    } else if (ikLastResult.status === 'limit_clamped') {
      statusClass = 'ik-status-badge ik-status-warn';
      statusLabel = 'Limit Clamped';
    } else if (ikLastResult.status === 'unreachable') {
      statusClass = 'ik-status-badge ik-status-warn';
      statusLabel = 'Closest Pose';
    } else {
      statusClass = 'ik-status-badge ik-status-err';
      statusLabel =
        ikLastResult.status === 'no_driving_joints' ? 'No Driving Joints' : 'Invalid TCP';
    }
  }

  return (
    <div className="ik-grid">
      {/* Column 1: End-Effector (TCP) */}
      <div className="ik-card">
        <div className="ik-card-head">
          <span className="ik-card-title">End-Effector (TCP)</span>
          <span className="ik-chain-badge">
            {drivingJointIds.length > 0
              ? `Active: ${drivingJointIds.length}-DOF (${drivingJointIds.join(', ')})`
              : 'No driving joints'}
          </span>
        </div>

        <label className="ik-field">
          <span className="meta-label">Component</span>
          <select
            className="ik-select"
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
        </label>

        <div className="ik-field">
          <span className="meta-label">Local TCP Offset (mm)</span>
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

        <div className="ik-solver-row">
          <span className="meta-label">Solver</span>
          <select
            className="ik-select"
            value={ikSolverMode}
            onChange={(e) => setIkSolverMode(e.target.value as IkSolverMode)}
            aria-label="IK solver mode"
          >
            <option value="analytical_2dof">Analytical (J1, J2)</option>
            <option value="numerical_dls">Numerical DLS (n-DOF)</option>
          </select>
        </div>

        <div className="ik-tcp-readout">
          <span className="meta-label">Current TCP (mm)</span>
          <span className="ik-mono">
            {tcpPose
              ? `${fmtMm(tcpPose.position[0])}, ${fmtMm(tcpPose.position[1])}, ${fmtMm(tcpPose.position[2])}`
              : '—'}
          </span>
        </div>

        {geom2Dof ? (
          <div className="ik-reach-meta">
            R ≈ {fmtMm(geom2Dof.effectiveRadiusM)} mm · Z [{fmtMm(geom2Dof.zMinWorldM)},{' '}
            {fmtMm(geom2Dof.zMaxWorldM)}] mm
          </div>
        ) : (
          ikSolverMode === 'analytical_2dof' &&
          drivingJointIds.length > 0 &&
          !isJ1J2Chain && (
            <div className="ik-reach-meta ik-hw-warn">
              Analytical supports J1–J2; auto-fallback to Numerical DLS for {drivingJointIds.length}-DOF.
            </div>
          )
        )}
      </div>

      {/* Column 2: Target World Position */}
      <div className="ik-card">
        <div className="ik-card-head">
          <span className="ik-card-title">Target World Position (mm)</span>
          <label className="ik-live-toggle" title="Solve automatically while dragging gizmo or editing coordinates">
            <input
              type="checkbox"
              checked={ikLiveSolve}
              onChange={(e) => setIkLiveSolve(e.target.checked)}
            />
            <span>Live</span>
          </label>
        </div>

        <MmVecInputs
          valuesM={activeTarget}
          stepMm={5}
          disabled={!ikEndEffector || !hasComponents}
          ariaPrefix="IK target"
          onCommitM={(nextPos) =>
            setIkTargetWorld(nextPos, { solve: ikLiveSolve, multiStart: true })
          }
        />

        <div className="ik-actions-row">
          <button
            type="button"
            className={`btn-secondary btn-xs${ikEnabled ? ' btn-accent-active' : ''}`}
            disabled={!hasComponents}
            onClick={() => setIkEnabled(!ikEnabled)}
          >
            {ikEnabled ? 'IK Gizmo: ON' : 'IK Gizmo: OFF'}
          </button>
          <button
            type="button"
            className="btn-primary btn-xs"
            disabled={!ikEndEffector || drivingJointIds.length === 0}
            onClick={() => solveIkToTarget(undefined, { multiStart: true })}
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
        </div>

        <div className="ik-hint">
          {hardwareState === 'connected' ? (
            <span className="ik-hw-warn">
              Live ESP32 telemetry on {hardwareTargetJoint} may overwrite IK angles.
            </span>
          ) : (
            <span>Drag the magenta sphere in the 3D viewport (World Z-up) when IK Gizmo is ON.</span>
          )}
        </div>
      </div>

      {/* Column 3: Solution & Diagnostics */}
      <div className="ik-card">
        <div className="ik-card-head">
          <span className="ik-card-title">Solution &amp; Joint Readout</span>
          <span className={statusClass}>{statusLabel}</span>
        </div>

        <div className="ik-diag-row">
          <span>
            Err:{' '}
            <strong className="ik-mono">
              {ikLastResult && Number.isFinite(ikLastResult.positionErrorM)
                ? `${(ikLastResult.positionErrorM * M_TO_MM).toFixed(2)} mm`
                : '—'}
            </strong>
          </span>
          <span className="ik-mono">
            {ikLastResult
              ? ikLastResult.solverUsed === 'analytical_2dof'
                ? 'Analytical · Closed-form'
                : `Numerical · ${ikLastResult.iterations} iter`
              : ikSolverMode === 'analytical_2dof'
                ? 'Analytical'
                : 'Numerical'}
          </span>
        </div>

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
              const j1Deg = ((b.outputAnglesRad.J1 ?? 0) * RAD_TO_DEG).toFixed(0);
              const j2Deg = ((b.outputAnglesRad.J2 ?? 0) * RAD_TO_DEG).toFixed(0);
              const isSelected = ikLastResult.selectedBranchIndex === b.branchIndex;
              return (
                <button
                  key={b.branchIndex}
                  type="button"
                  className={`ik-branch-btn${isSelected ? ' active' : ''}`}
                  onClick={() => setIkBranchPreference(b.branchIndex as 0 | 1)}
                  title={`${b.label}: J1=${j1Deg}°, J2=${j2Deg}°, err=${(b.positionErrorM * M_TO_MM).toFixed(2)} mm`}
                >
                  B{b.branchIndex + 1} ({j1Deg}°, {j2Deg}°)
                </button>
              );
            })}
          </div>
        )}

        <div className="ik-diag-msg">
          {ikLastResult
            ? ikLastResult.message
            : 'Move the IK target or enter coordinates to solve joint & motor angles.'}
        </div>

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
                  {out.configured ? `${(out.outputAngleRad * RAD_TO_DEG).toFixed(1)}°` : 'unconf.'}
                </span>
                <span className="ik-j-motor">
                  {out.configured ? `${(j.motorAngleRad * RAD_TO_DEG).toFixed(0)}° mot` : '—'}
                </span>
              </div>
            );
          })}
        </div>
      </div>
    </div>
  );
}
