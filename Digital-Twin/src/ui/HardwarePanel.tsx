import { useState } from 'react';
import {
  esp32Bridge,
  isWebSerialSupported,
} from '../hardware/Esp32HardwareBridge';
import { JOINT_ORDER } from '../core/kinematics/KinematicsEngine';
import { useAppStore } from '../state/useAppStore';
import type { JointId } from '../core/types';
import type { HardwareEncoderSide } from '../hardware/HardwareInterface';
import { IconClose, IconReset, IconTarget } from './Icons';

export function HardwarePanel() {
  const open = useAppStore((s) => s.hardwarePanelOpen);
  const setOpen = useAppStore((s) => s.setHardwarePanelOpen);
  const hwState = useAppStore((s) => s.hardwareState);
  const transport = useAppStore((s) => s.hardwareTransport);
  const host = useAppStore((s) => s.hardwareHost);
  const targetJoint = useAppStore((s) => s.hardwareTargetJoint);
  const encoderSide = useAppStore((s) => s.hardwareEncoderSide);
  const motorMode = useAppStore((s) => s.hardwareMotorMode);
  const softZeroDeg = useAppStore((s) => s.hardwareSoftZeroDeg);
  const telemetry = useAppStore((s) => s.hardwareTelemetry);
  const hz = useAppStore((s) => s.hardwareHz);
  const error = useAppStore((s) => s.hardwareError);
  const joints = useAppStore((s) => s.joints);

  const setTransport = useAppStore((s) => s.setHardwareTransport);
  const setHost = useAppStore((s) => s.setHardwareHost);
  const setTargetJoint = useAppStore((s) => s.setHardwareTargetJoint);
  const setEncoderSide = useAppStore((s) => s.setHardwareEncoderSide);
  const setMotorMode = useAppStore((s) => s.setHardwareMotorMode);
  const setSoftZero = useAppStore((s) => s.setHardwareSoftZero);
  const clearSoftZero = useAppStore((s) => s.clearHardwareSoftZero);

  const [rpm, setRpm] = useState(0);
  const [targetDeg, setTargetDeg] = useState(0);
  const [kp, setKp] = useState(1.0);
  const [ki, setKi] = useState(0.1);
  const [kd, setKd] = useState(0.05);

  if (!open) return null;

  const isConnected = hwState === 'connected' || hwState === 'connecting';
  const serialSupported = isWebSerialSupported();
  const activeTransport = esp32Bridge.getActiveTransport();

  const rawAngle = telemetry?.cumulative ?? telemetry?.joint1 ?? 0;
  const effectiveAngle = softZeroDeg !== null ? rawAngle - softZeroDeg : rawAngle;
  const displayMod = (((effectiveAngle % 360) + 360) % 360).toFixed(2);

  const magOk = telemetry && !telemetry.magnetWeak && !telemetry.magnetStrong && telemetry.magnetDetected !== false;
  const magLabel = !telemetry
    ? '—'
    : telemetry.magnetDetected === false
      ? 'No Magnet'
      : telemetry.magnetWeak
        ? 'Too Weak'
        : telemetry.magnetStrong
          ? 'Too Strong'
          : (telemetry.status ?? 'Optimal');

  const agcPct = telemetry?.agc != null ? Math.min(100, Math.max(0, (telemetry.agc / 255) * 100)) : 0;

  return (
    <div
      className="modal-backdrop"
      role="dialog"
      aria-modal="true"
      aria-label="ESP32-C6 Hardware Telemetry"
    >
      <div className="modal-card modal-lg">
        <div className="modal-header">
          <span className="hw-modal-title">
            <span className={`hw-dot hw-dot-${hwState}`} />
            ESP32-C6 Hardware Link &amp; Telemetry
            <span className="modal-subtitle">
              {hwState === 'connected'
                ? `${activeTransport === 'serial' ? 'USB Serial' : 'Wi-Fi HTTP'} · Live (${hz} Hz)`
                : hwState}
            </span>
          </span>
          <button
            type="button"
            className="panel-close-btn"
            onClick={() => setOpen(false)}
            aria-label="Close Hardware Panel"
          >
            <IconClose size={13} />
          </button>
        </div>

        <div className="modal-body config-modal-body">
          {error && <div className="inline-error">{error}</div>}

          {/* Transport selector */}
          <div className="hw-tabs">
            <button
              type="button"
              className={`hw-tab${transport === 'serial' ? ' active' : ''}`}
              onClick={() => setTransport('serial')}
            >
              USB Serial (115200 baud)
            </button>
            <button
              type="button"
              className={`hw-tab${transport === 'wifi' ? ' active' : ''}`}
              onClick={() => setTransport('wifi')}
            >
              Wi-Fi HTTP (/status · /angle)
            </button>
          </div>

          {transport === 'serial' ? (
            <div className="hw-conn-row">
              {!serialSupported ? (
                <div className="inline-error" style={{ flex: 1 }}>
                  Web Serial API is unavailable in this browser. Open in Chrome or Edge, or use
                  Wi-Fi HTTP mode.
                </div>
              ) : (
                <span className="hw-port-label">
                  {esp32Bridge.getSerialPortLabel() ?? 'ESP32-C6 USB CDC (115200)'}
                </span>
              )}
              {activeTransport === 'serial' && isConnected ? (
                <button
                  type="button"
                  className="btn-danger"
                  onClick={() => void esp32Bridge.disconnect()}
                >
                  Disconnect
                </button>
              ) : (
                <button
                  type="button"
                  className="btn-primary"
                  disabled={!serialSupported}
                  onClick={() => void esp32Bridge.connectSerial()}
                >
                  Connect Serial
                </button>
              )}
            </div>
          ) : (
            <div className="hw-conn-row">
              <input
                type="text"
                className="prop-text-input"
                placeholder="joint1.local or 192.168.1.50"
                value={host}
                onChange={(e) => setHost(e.target.value)}
              />
              {activeTransport === 'wifi' && isConnected ? (
                <button
                  type="button"
                  className="btn-danger"
                  onClick={() => void esp32Bridge.disconnect()}
                >
                  Disconnect
                </button>
              ) : (
                <button
                  type="button"
                  className="btn-primary"
                  onClick={() => void esp32Bridge.connectWifi(host)}
                >
                  Connect Wi-Fi
                </button>
              )}
            </div>
          )}

          {/* Joint Mapping */}
          <div className="je-grid-2">
            <label className="je-field">
              <span>Target Joint</span>
              <select
                className="prop-select"
                value={targetJoint}
                onChange={(e) => setTargetJoint(e.target.value as JointId)}
              >
                {JOINT_ORDER.map((jid) => (
                  <option key={jid} value={jid}>
                    {jid} — {joints[jid].name} ({joints[jid].status})
                  </option>
                ))}
              </select>
            </label>
            <label className="je-field">
              <span>AS5600 Encoder Side</span>
              <select
                className="prop-select"
                value={encoderSide}
                onChange={(e) => setEncoderSide(e.target.value as HardwareEncoderSide)}
              >
                <option value="motor">Motor Shaft (divided by gearbox ratio)</option>
                <option value="output">Gearbox Output (1:1 direct)</option>
              </select>
            </label>
          </div>

          {/* Live Telemetry */}
          <div className="je-section">
            <div className="je-section-title">Live AS5600 Telemetry</div>
            <div className="hw-telemetry-grid">
              <div className="hw-stat">
                <span className="meta-label">Angle (0–360°)</span>
                <span className="hw-stat-val hw-accent">{telemetry ? `${displayMod}°` : '—'}</span>
              </div>
              <div className="hw-stat">
                <span className="meta-label">Cumulative</span>
                <span className="hw-stat-val">
                  {telemetry?.cumulative != null ? `${telemetry.cumulative.toFixed(2)}°` : '—'}
                </span>
              </div>
              <div className="hw-stat">
                <span className="meta-label">Speed / Cmd</span>
                <span className="hw-stat-val">
                  {telemetry?.speedRpm != null ? `${telemetry.speedRpm.toFixed(1)}` : '—'} /{' '}
                  {telemetry?.cmdRpm != null ? `${telemetry.cmdRpm.toFixed(1)}` : '—'} RPM
                </span>
              </div>
              <div className="hw-stat">
                <span className="meta-label">Raw / 4096</span>
                <span className="hw-stat-val">
                  {telemetry?.raw != null ? `${telemetry.raw} / 4096` : '—'}
                </span>
              </div>
              <div className="hw-stat">
                <span className="meta-label">Magnet</span>
                <span
                  className={`hw-stat-val ${!telemetry ? '' : magOk ? 'hw-ok' : 'hw-warn'}`}
                >
                  {magLabel}
                </span>
              </div>
              <div className="hw-stat">
                <span className="meta-label">Wi-Fi RSSI</span>
                <span className="hw-stat-val">
                  {telemetry?.rssi != null ? `${telemetry.rssi} dBm` : '—'}
                </span>
              </div>
            </div>

            <div className="hw-agc-row">
              <span className="meta-label">AGC ({telemetry?.agc ?? '—'} / 255)</span>
              <div className="hw-agc-track">
                <div className="hw-agc-fill" style={{ width: `${agcPct}%` }} />
              </div>
            </div>

            <div className="prop-btn-row">
              {softZeroDeg === null ? (
                <button
                  type="button"
                  className="btn-secondary btn-xs"
                  disabled={!telemetry}
                  onClick={() => setSoftZero(rawAngle)}
                >
                  Soft Zero (Tare)
                </button>
              ) : (
                <button
                  type="button"
                  className="btn-secondary btn-xs btn-warn-active"
                  onClick={clearSoftZero}
                >
                  Clear Soft Zero ({softZeroDeg.toFixed(1)}°)
                </button>
              )}
              <button
                type="button"
                className="btn-secondary btn-xs"
                disabled={hwState !== 'connected'}
                onClick={() => void esp32Bridge.sendHardwareZero()}
              >
                Hardware Zero ({activeTransport === 'wifi' ? 'POST /api/zero' : 'Serial z'})
              </button>
            </div>
          </div>

          {/* Motor Commands (USB Serial JSON protocol matching Joint1_ESP32C6_AS5600.ino) */}
          <div className="je-section">
            <div className="je-section-title">
              ESP32-C6 Motor Commands (USB Serial JSON)
            </div>
            {activeTransport !== 'serial' && (
              <div className="prop-hint">
                Wi-Fi firmware endpoints expose telemetry (<code>/status</code>, <code>/angle</code>)
                and zeroing (<code>/api/zero</code>). Connect over USB Serial to send RPM &amp; PID
                commands.
              </div>
            )}
            <div className="hw-tabs">
              <button
                type="button"
                className={`hw-tab btn-icon-label${motorMode === 'continuous' ? ' active' : ''}`}
                disabled={activeTransport !== 'serial'}
                onClick={() => {
                  setMotorMode('continuous');
                  void esp32Bridge.sendMotorMode('continuous');
                }}
              >
                <IconReset size={12} />
                <span>Continuous RPM</span>
              </button>
              <button
                type="button"
                className={`hw-tab btn-icon-label${motorMode === 'pid' ? ' active' : ''}`}
                disabled={activeTransport !== 'serial'}
                onClick={() => {
                  setMotorMode('pid');
                  void esp32Bridge.sendMotorMode('pid');
                }}
              >
                <IconTarget size={12} />
                <span>PID Target</span>
              </button>
            </div>

            {motorMode === 'continuous' ? (
              <div className="hw-cmd-row">
                <input
                  type="range"
                  className="precision-slider"
                  min={-200}
                  max={200}
                  step={5}
                  disabled={activeTransport !== 'serial'}
                  value={rpm}
                  onChange={(e) => {
                    const v = Number(e.target.value);
                    setRpm(v);
                    void esp32Bridge.sendContinuousRpm(v);
                  }}
                />
                <input
                  type="number"
                  className="joint-num-input"
                  min={-200}
                  max={200}
                  disabled={activeTransport !== 'serial'}
                  value={rpm}
                  onChange={(e) => setRpm(Number(e.target.value) || 0)}
                />
                <button
                  type="button"
                  className="btn-primary btn-xs"
                  disabled={activeTransport !== 'serial'}
                  onClick={() => void esp32Bridge.sendContinuousRpm(rpm)}
                >
                  Send RPM
                </button>
                <button
                  type="button"
                  className="btn-danger btn-xs"
                  disabled={activeTransport !== 'serial'}
                  onClick={() => {
                    setRpm(0);
                    void esp32Bridge.sendContinuousRpm(0);
                  }}
                >
                  Stop
                </button>
                <button
                  type="button"
                  className="btn-secondary btn-xs"
                  disabled={activeTransport !== 'serial'}
                  onClick={() => void esp32Bridge.toggleOpenLoopTest()}
                  title="Send 't' (3s high / 2s low open-loop driver test)"
                >
                  Test (t)
                </button>
              </div>
            ) : (
              <div className="config-modal-body" style={{ gap: '6px' }}>
                <div className="hw-cmd-row">
                  <span className="meta-label">Target (°)</span>
                  <input
                    type="number"
                    className="prop-text-input"
                    style={{ maxWidth: '110px' }}
                    disabled={activeTransport !== 'serial'}
                    value={targetDeg}
                    onChange={(e) => setTargetDeg(Number(e.target.value) || 0)}
                  />
                  <button
                    type="button"
                    className="btn-primary btn-xs"
                    disabled={activeTransport !== 'serial'}
                    onClick={() => void esp32Bridge.sendSetpointDeg(targetDeg)}
                  >
                    Send Target
                  </button>
                  <span className="meta-label" style={{ marginLeft: 'auto' }}>
                    Error:{' '}
                    {telemetry ? `${(targetDeg - rawAngle).toFixed(2)}°` : '—'}
                  </span>
                </div>
                <div className="je-grid-3">
                  <label className="je-field">
                    <span>Kp</span>
                    <input
                      type="number"
                      className="prop-text-input"
                      step={0.1}
                      disabled={activeTransport !== 'serial'}
                      value={kp}
                      onChange={(e) => setKp(Number(e.target.value) || 0)}
                    />
                  </label>
                  <label className="je-field">
                    <span>Ki</span>
                    <input
                      type="number"
                      className="prop-text-input"
                      step={0.01}
                      disabled={activeTransport !== 'serial'}
                      value={ki}
                      onChange={(e) => setKi(Number(e.target.value) || 0)}
                    />
                  </label>
                  <label className="je-field">
                    <span>Kd</span>
                    <input
                      type="number"
                      className="prop-text-input"
                      step={0.01}
                      disabled={activeTransport !== 'serial'}
                      value={kd}
                      onChange={(e) => setKd(Number(e.target.value) || 0)}
                    />
                  </label>
                </div>
                <div>
                  <button
                    type="button"
                    className="btn-secondary btn-xs"
                    disabled={activeTransport !== 'serial'}
                    onClick={() => void esp32Bridge.sendPidGains(kp, ki, kd)}
                  >
                    Send PID Gains
                  </button>
                </div>
              </div>
            )}
          </div>
        </div>

        <div className="modal-footer">
          <button type="button" className="btn-secondary" onClick={() => setOpen(false)}>
            Close
          </button>
        </div>
      </div>
    </div>
  );
}
