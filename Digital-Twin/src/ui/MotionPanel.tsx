import { useEffect, useMemo, useState, type RefObject } from 'react';
import {
  computeJ4GroundPitchRad,
  detectJ4AzimuthSide,
  extractJ4OrientationFrame,
} from '../core/kinematics/J4OrientationLock';
import { computeJointOutput, JOINT_ORDER } from '../core/kinematics/KinematicsEngine';
import {
  radPerSecToRpm,
  rpmToRadPerSec,
  wrapAngleDeg,
} from '../core/transmission/TransmissionModel';
import { useAppStore } from '../state/useAppStore';
import {
  IconClose,
  IconLock,
  IconPlay,
  IconReset,
  IconSliders,
  IconStop,
  IconSwap,
  IconUnlock,
} from './Icons';
import { IkControlView } from './IkControlView';
import { PickPlaceView } from './PickPlaceView';

const RAD_TO_DEG = 180 / Math.PI;
const DEG_TO_RAD = Math.PI / 180;

interface MotionPanelProps {
  heightPx?: number | null;
  panelRef?: RefObject<HTMLElement>;
  onClose?: () => void;
}

export function MotionPanel({ heightPx = null, panelRef, onClose }: MotionPanelProps) {
  const components = useAppStore((s) => s.components);
  const joints = useAppStore((s) => s.joints);
  const transmissions = useAppStore((s) => s.transmissions);
  const runningJoints = useAppStore((s) => s.runningJoints);
  const pickPlacePlaying = useAppStore((s) => s.pickPlacePlaying);
  const jointWarnings = useAppStore((s) => s.jointWarnings);
  const liveMotorRpm = useAppStore((s) => s.liveMotorRpm);
  const motorRpmStats = useAppStore((s) => s.motorRpmStats);
  const motionTab = useAppStore((s) => s.motionTab);
  const j4OrientationLockEnabled = useAppStore((s) => s.j4OrientationLockEnabled);
  const j4LockedAngleDeg = useAppStore((s) => s.j4LockedAngleDeg);
  const safePostureEnabled = useAppStore((s) => s.safePostureEnabled);

  const setMotionTab = useAppStore((s) => s.setMotionTab);
  const setEditingJointId = useAppStore((s) => s.setEditingJointId);
  const setJointOutputAngleRad = useAppStore((s) => s.setJointOutputAngleRad);
  const setJointMotorVelocityRad = useAppStore((s) => s.setJointMotorVelocityRad);
  const setJointRunning = useAppStore((s) => s.setJointRunning);
  const flipJointVelocityDirection = useAppStore((s) => s.flipJointVelocityDirection);
  const stopAllJoints = useAppStore((s) => s.stopAllJoints);
  const homeAllJoints = useAppStore((s) => s.homeAllJoints);
  const resetRevADefaultJoints = useAppStore((s) => s.resetRevADefaultJoints);
  const setJ4OrientationLock = useAppStore((s) => s.setJ4OrientationLock);
  const setSafePostureEnabled = useAppStore((s) => s.setSafePostureEnabled);

  const hasJ4Frame = useMemo(
    () => extractJ4OrientationFrame(components, joints, transmissions) !== null,
    [components, joints, transmissions],
  );

  const liveJ4GroundDeg = useMemo(() => {
    if (!hasJ4Frame) return null;
    const side = detectJ4AzimuthSide(components, joints, transmissions);
    const rad = computeJ4GroundPitchRad(components, joints, transmissions, undefined, side);
    return rad !== null ? rad * RAD_TO_DEG : null;
  }, [hasJ4Frame, components, joints, transmissions]);

  const [lockAngleDraft, setLockAngleDraft] = useState<string>(j4LockedAngleDeg.toFixed(0));
  const [editingLockAngle, setEditingLockAngle] = useState(false);

  useEffect(() => {
    if (editingLockAngle) return;
    if (j4OrientationLockEnabled) {
      setLockAngleDraft(j4LockedAngleDeg.toFixed(0));
    } else if (liveJ4GroundDeg !== null) {
      setLockAngleDraft(liveJ4GroundDeg.toFixed(0));
    }
  }, [j4OrientationLockEnabled, j4LockedAngleDeg, liveJ4GroundDeg, editingLockAngle]);

  const commitLockAngle = (raw: string) => {
    const parsed = Number(raw);
    if (!Number.isFinite(parsed)) {
      setLockAngleDraft(
        (j4OrientationLockEnabled ? j4LockedAngleDeg : (liveJ4GroundDeg ?? 0)).toFixed(0),
      );
      return;
    }
    setJ4OrientationLock(true, parsed);
  };

  const anyRunning = JOINT_ORDER.some((id) => runningJoints[id]) || pickPlacePlaying;

  return (
    <section
      ref={panelRef}
      className={heightPx != null ? 'motion-panel motion-panel-resized' : 'motion-panel'}
      style={heightPx != null ? { height: `${heightPx}px` } : undefined}
      aria-label="Motion Control Panel"
    >
      <div className="motion-header">
        <div className="motion-header-left">
          <div className="motion-tabs" role="tablist" aria-label="Motion control mode">
            <button
              type="button"
              role="tab"
              aria-selected={motionTab === 'fk'}
              className={motionTab === 'fk' ? 'active' : ''}
              onClick={() => setMotionTab('fk')}
            >
              Joints (FK)
            </button>
            <button
              type="button"
              role="tab"
              aria-selected={motionTab === 'ik'}
              className={motionTab === 'ik' ? 'active' : ''}
              onClick={() => setMotionTab('ik')}
            >
              Inverse Kinematics (IK)
            </button>
            <button
              type="button"
              role="tab"
              aria-selected={motionTab === 'path'}
              className={motionTab === 'path' ? 'active' : ''}
              onClick={() => setMotionTab('path')}
            >
              Pick &amp; Place
            </button>
          </div>
        </div>

        {hasJ4Frame && (
          <div className="motion-j4-lock" role="group" aria-label="Posture and J4 ground angle lock">
            <button
              type="button"
              className={`j4-lock-toggle btn-xs btn-icon-label${
                safePostureEnabled ? ' active' : ''
              }`}
              onClick={() => setSafePostureEnabled(!safePostureEnabled)}
              aria-pressed={safePostureEnabled}
              title="Keep J3 elbow upside and J2 motor facing back so the gripper clears J3 and J3 clears the J2 motor"
            >
              <span>J3 Up · J2 Back</span>
            </button>
            <button
              type="button"
              className={`j4-lock-toggle btn-xs btn-icon-label${
                j4OrientationLockEnabled ? ' active' : ''
              }`}
              onClick={() => setJ4OrientationLock(!j4OrientationLockEnabled)}
              aria-pressed={j4OrientationLockEnabled}
              title={
                j4OrientationLockEnabled
                  ? 'Unlock J4 ground-angle orientation'
                  : 'Lock J4 gripper assembly relative to the ground'
              }
            >
              {j4OrientationLockEnabled ? <IconLock size={11} /> : <IconUnlock size={11} />}
              <span>J4 Lock</span>
            </button>
            {[
              { deg: 0, label: '0°', title: 'Parallel to ground (0°)' },
              { deg: -90, label: '-90°', title: 'Perpendicular down (-90°)' },
              { deg: 90, label: '+90°', title: 'Perpendicular up (+90°)' },
            ].map((p) => (
              <button
                key={p.deg}
                type="button"
                className={`ik-branch-btn${
                  j4OrientationLockEnabled && Math.abs(j4LockedAngleDeg - p.deg) < 0.5
                    ? ' active'
                    : ''
                }`}
                onClick={() => setJ4OrientationLock(true, p.deg)}
                title={p.title}
              >
                {p.label}
              </button>
            ))}
            <label
              className="ik-pitch-input-wrap j4-lock-angle-wrap"
              title="Custom J4 ground angle in degrees (-180 to 180)"
            >
              <input
                type="number"
                className="ik-pitch-input"
                min={-180}
                max={180}
                step={5}
                aria-label="J4 lock ground angle degrees"
                value={lockAngleDraft}
                onFocus={() => setEditingLockAngle(true)}
                onChange={(e) => setLockAngleDraft(e.target.value)}
                onBlur={() => {
                  setEditingLockAngle(false);
                  commitLockAngle(lockAngleDraft);
                }}
                onKeyDown={(e) => {
                  if (e.key === 'Enter') {
                    setEditingLockAngle(false);
                    commitLockAngle(lockAngleDraft);
                    (e.target as HTMLInputElement).blur();
                  } else if (e.key === 'Escape') {
                    setEditingLockAngle(false);
                    setLockAngleDraft(
                      (j4OrientationLockEnabled ? j4LockedAngleDeg : (liveJ4GroundDeg ?? 0)).toFixed(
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

        <div className="motion-header-actions">
          <button
            type="button"
            className="btn-secondary btn-xs btn-icon-label"
            onClick={() => resetRevADefaultJoints()}
            title="Snap configured joints to exact CAD centrelines and kinematic chain"
          >
            <IconReset size={11} />
            <span>Reset Axes</span>
          </button>
          <button
            type="button"
            className="btn-secondary btn-xs btn-icon-label"
            disabled={!anyRunning}
            onClick={stopAllJoints}
            title="Stop all running motors"
          >
            <IconStop size={10} />
            <span>Stop All</span>
          </button>
          <button
            type="button"
            className="btn-secondary btn-xs"
            onClick={homeAllJoints}
            title="Return all joints to 0°"
          >
            Home All
          </button>
          {onClose && (
            <button
              type="button"
              className="panel-close-btn"
              onClick={onClose}
              title="Collapse Motion Control (M)"
              aria-label="Collapse Motion Control"
            >
              <IconClose size={12} />
            </button>
          )}
        </div>
      </div>

      {motionTab === 'ik' ? (
        <IkControlView />
      ) : motionTab === 'path' ? (
        <PickPlaceView />
      ) : (
        <div className="joint-grid">
          {JOINT_ORDER.map((id) => {
            const joint = joints[id];
            const tx = joint.transmissionId ? transmissions[joint.transmissionId] : undefined;
            const computed = computeJointOutput(joint, transmissions);
            const isRunning = runningJoints[id];
            const warning = jointWarnings[id];

            const motorDeg = joint.motorAngleRad * RAD_TO_DEG;
            const motorWrappedDeg = wrapAngleDeg(motorDeg);
            const motorVelRpm = radPerSecToRpm(joint.motorVelocityRadPerSec);
            const outDeg = computed.outputAngleRad * RAD_TO_DEG;
            const outVelDeg = computed.outputVelocityRadPerSec * RAD_TO_DEG;

            const statusDotClass =
              joint.status === 'verified'
                ? 'status-dot dot-ok'
                : joint.status === 'provisional'
                  ? 'status-dot dot-warn'
                  : 'status-dot';

            const statusTitle =
              joint.status === 'verified'
                ? 'Verified'
                : joint.status === 'provisional'
                  ? 'Provisional (pending confirmation)'
                  : 'Unconfigured';

            // Slider range: bounded by output limits when enabled, otherwise 0° to 360° gearbox output
            const sliderMin =
              joint.limits != null ? joint.limits.min * RAD_TO_DEG : 0;
            const sliderMax =
              joint.limits != null ? joint.limits.max * RAD_TO_DEG : 360;

            const isJ4Locked = id === 'J4' && j4OrientationLockEnabled && hasJ4Frame;
            const lockedTitle = 'J4 ground-angle lock is active — unlock to jog J4 manually';

            return (
              <div
                key={id}
                className={`joint-card${isRunning ? ' joint-running' : ''}${
                  isJ4Locked ? ' joint-locked' : ''
                }`}
              >
                <div className="joint-card-header">
                  <span className="joint-title" title={`${joint.id} ${joint.name}`}>
                    <strong className="joint-id-mono">{joint.id}</strong>
                    <span className="joint-name-text">{joint.name}</span>
                  </span>
                  <div className="joint-head-right">
                    {id === 'J4' && hasJ4Frame && (
                      <button
                        type="button"
                        className={`icon-btn-sm${j4OrientationLockEnabled ? ' j4-icon-locked' : ''}`}
                        onClick={() => setJ4OrientationLock(!j4OrientationLockEnabled)}
                        aria-pressed={j4OrientationLockEnabled}
                        title={
                          j4OrientationLockEnabled
                            ? `Unlock J4 (locked at ${j4LockedAngleDeg.toFixed(1)}°)`
                            : 'Lock J4 ground angle'
                        }
                        aria-label={
                          j4OrientationLockEnabled
                            ? 'Unlock J4 ground angle'
                            : 'Lock J4 ground angle'
                        }
                      >
                        {j4OrientationLockEnabled ? (
                          <IconLock size={12} />
                        ) : (
                          <IconUnlock size={12} />
                        )}
                      </button>
                    )}
                    <span
                      className={statusDotClass}
                      title={statusTitle}
                      aria-label={statusTitle}
                    />
                    <button
                      type="button"
                      className="icon-btn-sm"
                      onClick={() => setEditingJointId(id)}
                      title={computed.configured ? `Edit ${joint.id}` : `Configure ${joint.id}`}
                      aria-label={computed.configured ? `Edit ${joint.id}` : `Configure ${joint.id}`}
                    >
                      <IconSliders size={12} />
                    </button>
                  </div>
                </div>

                {computed.configured && tx ? (
                  <>
                    <div className="joint-meta-line">
                      <span className="joint-meta-muted">
                        {tx.ratio}:1 · {joint.direction > 0 ? '+1' : '-1'}
                      </span>
                      {id === 'J4' && hasJ4Frame && liveJ4GroundDeg !== null ? (
                        <span
                          className={isJ4Locked ? 'j4-lock-badge' : 'joint-meta-val'}
                          title={`Motor: ${motorDeg.toFixed(1)}° · Output velocity: ${outVelDeg.toFixed(1)}°/s`}
                        >
                          {isJ4Locked
                            ? `Lock ${j4LockedAngleDeg.toFixed(1)}°`
                            : `Gnd ${liveJ4GroundDeg.toFixed(1)}°`}
                        </span>
                      ) : (
                        <span
                          className="joint-meta-val"
                          title={`Wrapped motor: ${motorWrappedDeg.toFixed(0)}° · Output velocity: ${outVelDeg.toFixed(1)}°/s`}
                        >
                          Mot {motorDeg.toFixed(1)}°
                        </span>
                      )}
                    </div>

                    <div className="joint-pos-row">
                      <input
                        type="range"
                        className="precision-slider"
                        min={sliderMin}
                        max={sliderMax}
                        step={0.5}
                        disabled={isJ4Locked}
                        value={Math.max(sliderMin, Math.min(sliderMax, outDeg))}
                        onChange={(e) =>
                          setJointOutputAngleRad(id, Number(e.target.value) * DEG_TO_RAD)
                        }
                        title={isJ4Locked ? lockedTitle : undefined}
                        aria-label={`${joint.id} gearbox output angle`}
                      />
                      <div className="compact-num-wrap">
                        <input
                          type="number"
                          className="compact-num-input"
                          step={1}
                          disabled={isJ4Locked}
                          value={Number(outDeg.toFixed(1))}
                          onChange={(e) => {
                            const v = Number(e.target.value);
                            if (Number.isFinite(v)) setJointOutputAngleRad(id, v * DEG_TO_RAD);
                          }}
                          title={isJ4Locked ? lockedTitle : 'Gearbox output angle (deg)'}
                          aria-label={`${joint.id} gearbox output angle degrees`}
                        />
                        <span className="compact-unit">°</span>
                      </div>
                      <button
                        type="button"
                        className="btn-secondary btn-xxs"
                        disabled={isJ4Locked}
                        onClick={() => setJointOutputAngleRad(id, 0)}
                        title={isJ4Locked ? lockedTitle : 'Zero output angle'}
                      >
                        0°
                      </button>
                    </div>

                    <div className="joint-vel-row">
                      <label className="joint-vel-label" title="Motor angular velocity (RPM)">
                        <span className="meta-label">ω</span>
                        <input
                          type="number"
                          className="compact-num-input"
                          step={1}
                          disabled={isJ4Locked}
                          aria-label={`${joint.id} motor speed RPM`}
                          value={Number(motorVelRpm.toFixed(1))}
                          onChange={(e) => {
                            const v = Number(e.target.value);
                            if (Number.isFinite(v)) {
                              setJointMotorVelocityRad(id, rpmToRadPerSec(v));
                            }
                          }}
                        />
                        <span className="compact-unit">RPM</span>
                      </label>
                      <button
                        type="button"
                        className="btn-secondary btn-xxs btn-icon-only"
                        disabled={isJ4Locked}
                        onClick={() => flipJointVelocityDirection(id)}
                        title={isJ4Locked ? lockedTitle : 'Reverse direction'}
                        aria-label={`Reverse ${joint.id} direction`}
                      >
                        <IconSwap size={11} />
                      </button>
                      <button
                        type="button"
                        className={`btn-xxs btn-icon-label ${isRunning ? 'btn-danger' : 'btn-primary'}`}
                        disabled={isJ4Locked}
                        onClick={() => setJointRunning(id, !isRunning)}
                        title={isJ4Locked ? lockedTitle : undefined}
                      >
                        {isRunning ? <IconStop size={9} /> : <IconPlay size={9} />}
                        <span>{isRunning ? 'Stop' : 'Play'}</span>
                      </button>
                    </div>

                    <div className="joint-rpm-stats" title="Current / Min / Max motor RPM">
                      <span>RPM</span>
                      <span className="joint-rpm-val">
                        {liveMotorRpm[id].toFixed(1)}
                      </span>
                      <span className="joint-rpm-minmax">
                        min {motorRpmStats[id].minRpm.toFixed(1)} · max{' '}
                        {motorRpmStats[id].maxRpm.toFixed(1)}
                      </span>
                    </div>

                    {warning && <div className="joint-warning">{warning}</div>}
                  </>
                ) : (
                  <>
                    <div className="joint-meta-line">
                      <span className="joint-meta-muted">
                        Ratio {tx ? `${tx.ratio}:1` : '—'}
                      </span>
                      <span className="joint-meta-val">—</span>
                    </div>
                    <div className="joint-unconf-footer">
                      <span className="joint-unconfigured-note">Not configured</span>
                      <button
                        type="button"
                        className="btn-secondary btn-xs"
                        onClick={() => setEditingJointId(id)}
                      >
                        Configure
                      </button>
                    </div>
                  </>
                )}
              </div>
            );
          })}
        </div>
      )}
    </section>
  );
}
