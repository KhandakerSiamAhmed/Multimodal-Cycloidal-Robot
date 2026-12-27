import { computeJointOutput, JOINT_ORDER } from '../core/kinematics/KinematicsEngine';
import {
  radPerSecToRpm,
  rpmToRadPerSec,
  wrapAngleDeg,
} from '../core/transmission/TransmissionModel';
import { useAppStore } from '../state/useAppStore';
import { IkControlView } from './IkControlView';

const RAD_TO_DEG = 180 / Math.PI;
const DEG_TO_RAD = Math.PI / 180;

export function MotionPanel() {
  const joints = useAppStore((s) => s.joints);
  const transmissions = useAppStore((s) => s.transmissions);
  const runningJoints = useAppStore((s) => s.runningJoints);
  const jointWarnings = useAppStore((s) => s.jointWarnings);
  const showJointAxes = useAppStore((s) => s.showJointAxes);
  const motionTab = useAppStore((s) => s.motionTab);
  const ikEnabled = useAppStore((s) => s.ikEnabled);
  const cadStatus = useAppStore((s) => s.cadStatus);
  const collisionEnabled = useAppStore((s) => s.collisionEnabled);
  const collisionBehavior = useAppStore((s) => s.collisionBehavior);
  const collisionCheckGround = useAppStore((s) => s.collisionCheckGround);

  const toggleJointAxes = useAppStore((s) => s.toggleJointAxes);
  const setCollisionBehavior = useAppStore((s) => s.setCollisionBehavior);
  const setCollisionCheckGround = useAppStore((s) => s.setCollisionCheckGround);
  const setMotionTab = useAppStore((s) => s.setMotionTab);
  const setIkEnabled = useAppStore((s) => s.setIkEnabled);
  const setEditingJointId = useAppStore((s) => s.setEditingJointId);
  const setJointOutputAngleRad = useAppStore((s) => s.setJointOutputAngleRad);
  const setJointMotorVelocityRad = useAppStore((s) => s.setJointMotorVelocityRad);
  const setJointRunning = useAppStore((s) => s.setJointRunning);
  const flipJointVelocityDirection = useAppStore((s) => s.flipJointVelocityDirection);
  const stopAllJoints = useAppStore((s) => s.stopAllJoints);
  const homeAllJoints = useAppStore((s) => s.homeAllJoints);
  const resetRevADefaultJoints = useAppStore((s) => s.resetRevADefaultJoints);

  const anyRunning = JOINT_ORDER.some((id) => runningJoints[id]);

  return (
    <section className="motion-panel" aria-label="Motion Control Panel">
      <div className="motion-header">
        <div className="motion-header-left">
          <span className="motion-header-title">Motion Control</span>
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
          </div>
        </div>
        <div className="motion-header-actions">
          {motionTab === 'ik' && (
            <button
              type="button"
              className={`btn-secondary btn-xs${ikEnabled ? ' btn-accent-active' : ''}`}
              disabled={cadStatus !== 'loaded'}
              onClick={() => setIkEnabled(!ikEnabled)}
            >
              {ikEnabled ? 'IK Gizmo: ON' : 'IK Gizmo: OFF'}
            </button>
          )}
          {collisionEnabled && (
            <>
              <button
                type="button"
                className={`btn-secondary btn-xs${collisionBehavior === 'stop' ? ' btn-accent-active' : ' btn-warn-active'}`}
                onClick={() =>
                  setCollisionBehavior(collisionBehavior === 'stop' ? 'warn' : 'stop')
                }
                title="Stop blocks penetrating motion; Warn allows motion and highlights colliding parts"
              >
                {collisionBehavior === 'stop' ? 'Col: Stop' : 'Col: Warn'}
              </button>
              <button
                type="button"
                className={`btn-secondary btn-xs${collisionCheckGround ? ' btn-accent-active' : ''}`}
                onClick={() => setCollisionCheckGround(!collisionCheckGround)}
                title="Check moving links against ground plane (Z = 0)"
              >
                Ground
              </button>
            </>
          )}
          <button
            type="button"
            className={`btn-secondary btn-xs${showJointAxes ? ' btn-accent-active' : ''}`}
            onClick={toggleJointAxes}
          >
            Joint Axes
          </button>
          <button
            type="button"
            className="btn-secondary btn-xs"
            onClick={() => resetRevADefaultJoints()}
            title="Snap J1 and J2 to exact rev A CAD gearbox output carrier centrelines"
          >
            Reset J1/J2 Axes
          </button>
          <button
            type="button"
            className="btn-secondary btn-xs"
            disabled={!anyRunning}
            onClick={stopAllJoints}
          >
            Stop All
          </button>
          <button type="button" className="btn-secondary btn-xs" onClick={homeAllJoints}>
            Home All (0°)
          </button>
        </div>
      </div>

      {motionTab === 'ik' ? (
        <IkControlView />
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

          const badgeClass =
            joint.status === 'verified'
              ? 'badge-verified'
              : joint.status === 'provisional'
                ? 'badge-provisional'
                : 'badge-unconfigured';

          const badgeLabel =
            joint.status === 'verified'
              ? 'Verified'
              : joint.status === 'provisional'
                ? 'Provisional'
                : 'Unconfigured';

          // Slider range: bounded by output limits when enabled, otherwise 0° to 360° gearbox output
          const sliderMin =
            joint.limits != null ? joint.limits.min * RAD_TO_DEG : 0;
          const sliderMax =
            joint.limits != null ? joint.limits.max * RAD_TO_DEG : 360;

          return (
            <div key={id} className={`joint-card${isRunning ? ' joint-running' : ''}`}>
              <div className="joint-card-header">
                <span className="joint-title">
                  <strong>{joint.id}</strong> {joint.name}
                </span>
                <div className="joint-head-right">
                  <span className={`joint-badge ${badgeClass}`}>{badgeLabel}</span>
                  <button
                    type="button"
                    className="btn-secondary btn-xxs"
                    onClick={() => setEditingJointId(id)}
                  >
                    {computed.configured ? 'Edit' : 'Configure'}
                  </button>
                </div>
              </div>

              {computed.configured && tx ? (
                <>
                  <div className="joint-readouts">
                    <div className="readout-row">
                      <span className="meta-label">Motor</span>
                      <span>
                        {motorDeg.toFixed(1)}° ({motorWrappedDeg.toFixed(0)}°)
                      </span>
                    </div>
                    <div className="readout-row">
                      <span className="meta-label">
                        Out ({tx.ratio}:1, s={joint.direction > 0 ? '+1' : '-1'})
                      </span>
                      <span className="readout-accent">
                        {outDeg.toFixed(2)}° · {outVelDeg.toFixed(1)}°/s
                      </span>
                    </div>
                  </div>

                  <div className="joint-pos-row">
                    <input
                      type="range"
                      min={sliderMin}
                      max={sliderMax}
                      step={0.5}
                      value={Math.max(sliderMin, Math.min(sliderMax, outDeg))}
                      onChange={(e) =>
                        setJointOutputAngleRad(id, Number(e.target.value) * DEG_TO_RAD)
                      }
                      aria-label={`${joint.id} gearbox output angle`}
                    />
                    <input
                      type="number"
                      className="joint-num-input"
                      step={1}
                      value={Number(outDeg.toFixed(1))}
                      onChange={(e) => {
                        const v = Number(e.target.value);
                        if (Number.isFinite(v)) setJointOutputAngleRad(id, v * DEG_TO_RAD);
                      }}
                      title="Gearbox output angle (deg)"
                      aria-label={`${joint.id} gearbox output angle degrees`}
                    />
                    <button
                      type="button"
                      className="btn-secondary btn-xxs"
                      onClick={() => setJointOutputAngleRad(id, 0)}
                      title="Zero output angle"
                    >
                      0°
                    </button>
                  </div>

                  <div className="joint-vel-row">
                    <label className="joint-vel-label" title="Motor angular velocity (RPM)">
                      <span className="meta-label">ω</span>
                      <input
                        type="number"
                        className="joint-num-input"
                        step={1}
                        aria-label={`${joint.id} motor speed RPM`}
                        value={Number(motorVelRpm.toFixed(1))}
                        onChange={(e) => {
                          const v = Number(e.target.value);
                          if (Number.isFinite(v)) setJointMotorVelocityRad(id, rpmToRadPerSec(v));
                        }}
                      />
                      <span className="meta-label">RPM</span>
                    </label>
                    <button
                      type="button"
                      className="btn-secondary btn-xxs"
                      onClick={() => flipJointVelocityDirection(id)}
                      title="Reverse direction"
                    >
                      ±
                    </button>
                    <button
                      type="button"
                      className={`btn-xxs ${isRunning ? 'btn-danger' : 'btn-primary'}`}
                      onClick={() => setJointRunning(id, !isRunning)}
                    >
                      {isRunning ? 'Stop' : 'Start'}
                    </button>
                  </div>

                  {warning && <div className="joint-warning">{warning}</div>}
                </>
              ) : (
                <>
                  <div className="joint-readouts">
                    <div className="readout-row">
                      <span className="meta-label">Ratio</span>
                      <span>{tx ? `${tx.ratio}:1` : 'Unknown'}</span>
                    </div>
                    <div className="readout-row">
                      <span className="meta-label">Output</span>
                      <span>— deg</span>
                    </div>
                  </div>
                  <div className="joint-unconfigured-note">
                    Not yet mechanically defined. Click <strong>Configure</strong> once CAD is ready.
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
