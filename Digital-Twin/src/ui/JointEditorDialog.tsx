import { useEffect, useState } from 'react';
import {
  computeAxisFromComponent,
  createCadDefaultTransmissions,
  createDefaultJointsForAssembly,
} from '../core/kinematics/KinematicsEngine';
import { useAppStore } from '../state/useAppStore';
import type { JointStatus, Vec3 } from '../core/types';
import { IconClose } from './Icons';

const RAD_TO_DEG = 180 / Math.PI;
const DEG_TO_RAD = Math.PI / 180;

export function JointEditorDialog() {
  const editingJointId = useAppStore((s) => s.editingJointId);
  const setEditingJointId = useAppStore((s) => s.setEditingJointId);
  const joints = useAppStore((s) => s.joints);
  const transmissions = useAppStore((s) => s.transmissions);
  const components = useAppStore((s) => s.components);
  const updateJointConfig = useAppStore((s) => s.updateJointConfig);
  const upsertTransmission = useAppStore((s) => s.upsertTransmission);

  const joint = editingJointId ? joints[editingJointId] : null;
  const compList = Object.values(components);

  const [name, setName] = useState('');
  const [status, setStatus] = useState<JointStatus>('unconfigured');
  const [parentId, setParentId] = useState('');
  const [childId, setChildId] = useState('');
  const [additionalIds, setAdditionalIds] = useState<string[]>([]);
  const [originMm, setOriginMm] = useState<Vec3>([0, 0, 0]);
  const [axis, setAxis] = useState<Vec3>([0, 0, 1]);
  const [transmissionId, setTransmissionId] = useState('');
  const [direction, setDirection] = useState<1 | -1>(1);
  const [zeroOffsetDeg, setZeroOffsetDeg] = useState(0);
  const [limitsEnabled, setLimitsEnabled] = useState(false);
  const [limitMinDeg, setLimitMinDeg] = useState(-180);
  const [limitMaxDeg, setLimitMaxDeg] = useState(180);
  const [pickNodeId, setPickNodeId] = useState('');
  const [showAddTx, setShowAddTx] = useState(false);
  const [newTxName, setNewTxName] = useState('');
  const [newTxRatio, setNewTxRatio] = useState('1');
  const [errorMsg, setErrorMsg] = useState<string | null>(null);

  useEffect(() => {
    if (!joint) return;
    setName(joint.name);
    setStatus(joint.status);
    setParentId(joint.parentComponentId ?? '');
    setChildId(joint.childComponentId ?? '');
    setAdditionalIds(joint.additionalDrivenIds ? [...joint.additionalDrivenIds] : []);
    setOriginMm(
      joint.origin
        ? [
            Number((joint.origin.position[0] * 1000).toFixed(3)),
            Number((joint.origin.position[1] * 1000).toFixed(3)),
            Number((joint.origin.position[2] * 1000).toFixed(3)),
          ]
        : [0, 0, 0],
    );
    setAxis(joint.axis ? [...joint.axis] : [0, 0, 1]);
    setTransmissionId(joint.transmissionId ?? '');
    setDirection(joint.direction);
    setZeroOffsetDeg(Number((joint.zeroOffset * RAD_TO_DEG).toFixed(2)));
    setLimitsEnabled(joint.limits != null);
    setLimitMinDeg(joint.limits ? Number((joint.limits.min * RAD_TO_DEG).toFixed(1)) : -180);
    setLimitMaxDeg(joint.limits ? Number((joint.limits.max * RAD_TO_DEG).toFixed(1)) : 180);
    setPickNodeId(joint.childComponentId ?? compList[0]?.id ?? '');
    setShowAddTx(false);
    setErrorMsg(null);
  }, [editingJointId]); // eslint-disable-line react-hooks/exhaustive-deps

  if (!joint) return null;

  const toggleAdditional = (id: string) => {
    setAdditionalIds((prev) =>
      prev.includes(id) ? prev.filter((x) => x !== id) : [...prev, id],
    );
  };

  const handlePickAxis = (localAxis: Vec3) => {
    if (!parentId || !pickNodeId) {
      setErrorMsg('Select both a Parent component and a reference component first.');
      return;
    }
    const picked = computeAxisFromComponent(parentId, pickNodeId, localAxis, components);
    if (!picked) {
      setErrorMsg('Could not derive axis from selected components.');
      return;
    }
    setErrorMsg(null);
    setOriginMm([
      Number((picked.origin.position[0] * 1000).toFixed(3)),
      Number((picked.origin.position[1] * 1000).toFixed(3)),
      Number((picked.origin.position[2] * 1000).toFixed(3)),
    ]);
    setAxis([
      Number(picked.axis[0].toFixed(6)),
      Number(picked.axis[1].toFixed(6)),
      Number(picked.axis[2].toFixed(6)),
    ]);
  };

  const cadDefaultForJoint = createDefaultJointsForAssembly(components)[joint.id];

  const handleLoadCadDefault = () => {
    if (!cadDefaultForJoint) return;
    if (cadDefaultForJoint.transmissionId && !transmissions[cadDefaultForJoint.transmissionId]) {
      const cadTx = createCadDefaultTransmissions(components)[cadDefaultForJoint.transmissionId];
      if (cadTx) upsertTransmission(cadTx);
    }
    setName(cadDefaultForJoint.name);
    setStatus(cadDefaultForJoint.status);
    setParentId(cadDefaultForJoint.parentComponentId ?? '');
    setChildId(cadDefaultForJoint.childComponentId ?? '');
    setAdditionalIds(
      cadDefaultForJoint.additionalDrivenIds ? [...cadDefaultForJoint.additionalDrivenIds] : [],
    );
    setOriginMm(
      cadDefaultForJoint.origin
        ? [
            Number((cadDefaultForJoint.origin.position[0] * 1000).toFixed(3)),
            Number((cadDefaultForJoint.origin.position[1] * 1000).toFixed(3)),
            Number((cadDefaultForJoint.origin.position[2] * 1000).toFixed(3)),
          ]
        : [0, 0, 0],
    );
    setAxis(cadDefaultForJoint.axis ? [...cadDefaultForJoint.axis] : [0, 0, 1]);
    setTransmissionId(cadDefaultForJoint.transmissionId ?? '');
    setDirection(cadDefaultForJoint.direction);
    setZeroOffsetDeg(Number((cadDefaultForJoint.zeroOffset * RAD_TO_DEG).toFixed(2)));
    setLimitsEnabled(cadDefaultForJoint.limits != null);
    setErrorMsg(null);
  };

  const handleAddTransmission = () => {
    const r = Number(newTxRatio);
    if (!Number.isFinite(r) || r <= 0) {
      setErrorMsg('Transmission ratio must be a positive number.');
      return;
    }
    const id = `TX_CUSTOM_${Date.now().toString(36).toUpperCase()}`;
    upsertTransmission({
      id,
      name: newTxName.trim() || `Custom (${r}:1)`,
      ratio: r,
      verified: false,
    });
    setTransmissionId(id);
    setNewTxName('');
    setNewTxRatio('1');
    setShowAddTx(false);
    setErrorMsg(null);
  };

  const handleSave = () => {
    setErrorMsg(null);
    const len = Math.hypot(axis[0], axis[1], axis[2]);
    if (status !== 'unconfigured') {
      if (!parentId || !childId) {
        setErrorMsg('Configured joints require both a Parent and Primary Child component.');
        return;
      }
      if (!transmissionId || !transmissions[transmissionId]) {
        setErrorMsg('Select a transmission (ratio) before activating this joint.');
        return;
      }
      if (len < 1e-6) {
        setErrorMsg('Rotation axis cannot be zero-length.');
        return;
      }
    }
    if (limitsEnabled && limitMinDeg >= limitMaxDeg) {
      setErrorMsg('Minimum angle limit must be less than maximum angle limit.');
      return;
    }

    const unitAxis: Vec3 =
      len >= 1e-6 ? [axis[0] / len, axis[1] / len, axis[2] / len] : [0, 0, 1];

    updateJointConfig(joint.id, {
      name: name.trim() || joint.id,
      status,
      parentComponentId: parentId || undefined,
      childComponentId: childId || undefined,
      additionalDrivenIds: additionalIds.filter((x) => x !== childId && x !== parentId),
      origin: {
        position: [originMm[0] / 1000, originMm[1] / 1000, originMm[2] / 1000],
        rotation: [0, 0, 0, 1],
      },
      axis: unitAxis,
      transmissionId: transmissionId || undefined,
      direction,
      zeroOffset: zeroOffsetDeg * DEG_TO_RAD,
      limits: limitsEnabled
        ? { min: limitMinDeg * DEG_TO_RAD, max: limitMaxDeg * DEG_TO_RAD }
        : null,
    });
    setEditingJointId(null);
  };

  return (
    <div
      className="modal-backdrop"
      role="dialog"
      aria-modal="true"
      aria-label={`Configure ${joint.id}`}
    >
      <div className="modal-card modal-lg">
        <div className="modal-header">
          <span>
            Configure Joint <strong>{joint.id}</strong>
          </span>
          <button
            type="button"
            className="panel-close-btn"
            onClick={() => setEditingJointId(null)}
            aria-label="Close Joint Editor"
          >
            <IconClose size={13} />
          </button>
        </div>

        <div className="modal-body config-modal-body">
          {errorMsg && <div className="inline-error">{errorMsg}</div>}

          <div className="je-grid-2">
            <label className="je-field">
              <span>Name</span>
              <input
                type="text"
                className="prop-text-input"
                value={name}
                onChange={(e) => setName(e.target.value)}
              />
            </label>
            <label className="je-field">
              <span>Status</span>
              <select
                className="prop-select"
                value={status}
                onChange={(e) => setStatus(e.target.value as JointStatus)}
              >
                <option value="unconfigured">Unconfigured</option>
                <option value="provisional">Provisional</option>
                <option value="verified">Verified</option>
              </select>
            </label>
          </div>

          <div className="je-grid-2">
            <label className="je-field">
              <span>Parent Component (stationary reference)</span>
              <select
                className="prop-select"
                value={parentId}
                onChange={(e) => setParentId(e.target.value)}
              >
                <option value="">— Select —</option>
                {compList.map((c) => (
                  <option key={c.id} value={c.id}>
                    {c.name}
                  </option>
                ))}
              </select>
            </label>
            <label className="je-field">
              <span>Primary Driven Child</span>
              <select
                className="prop-select"
                value={childId}
                onChange={(e) => setChildId(e.target.value)}
              >
                <option value="">— Select —</option>
                {compList.map((c) => (
                  <option key={c.id} value={c.id}>
                    {c.name}
                  </option>
                ))}
              </select>
            </label>
          </div>

          <div className="je-section">
            <div className="je-section-title">
              Additional Driven Parts (rotate rigidly with primary child)
            </div>
            <div className="je-checklist">
              {compList
                .filter((c) => c.id !== parentId && c.id !== childId)
                .map((c) => (
                  <label key={c.id} className="je-check-item" title={c.id}>
                    <input
                      type="checkbox"
                      checked={additionalIds.includes(c.id)}
                      onChange={() => toggleAdditional(c.id)}
                    />
                    <span>{c.name}</span>
                  </label>
                ))}
            </div>
          </div>

          <div className="je-section">
            <div className="je-section-title">Pick Origin & Axis from Component (in Parent Frame)</div>
            <div className="je-pick-row">
              <select
                className="prop-select"
                value={pickNodeId}
                onChange={(e) => setPickNodeId(e.target.value)}
              >
                <option value="">— Reference component —</option>
                {compList.map((c) => (
                  <option key={c.id} value={c.id}>
                    {c.name}
                  </option>
                ))}
              </select>
              <button
                type="button"
                className="btn-secondary btn-xs"
                onClick={() => handlePickAxis([1, 0, 0])}
              >
                Local X
              </button>
              <button
                type="button"
                className="btn-secondary btn-xs"
                onClick={() => handlePickAxis([0, 1, 0])}
              >
                Local Y
              </button>
              <button
                type="button"
                className="btn-secondary btn-xs"
                onClick={() => handlePickAxis([0, 0, 1])}
              >
                Local Z
              </button>
            </div>
            <div className="prop-hint">
              Tip: Pick a concentric part like <code>DigitalTwinOutput Carrier</code>,{' '}
              <code>DigitalTwinshaft</code>, <code>DigitalTwinOutput CarrierShoulder</code>,{' '}
              <code>DigitalTwinJ3 Output Carrier</code>, or <code>DigitalTwin Servo Horn</code> —
              assembly origins are often offset from the shaft centreline.
            </div>
          </div>

          <div className="je-grid-2">
            <div className="je-section">
              <div className="je-section-title">Origin (mm, parent frame)</div>
              <div className="prop-vec-grid">
                {(['X', 'Y', 'Z'] as const).map((lbl, idx) => (
                  <label key={lbl} className="prop-vec-input-cell">
                    <span className={`axis-tag axis-${lbl.toLowerCase()}`}>{lbl}</span>
                    <input
                      type="number"
                      step={0.5}
                      value={originMm[idx]}
                      onChange={(e) => {
                        const v = Number(e.target.value);
                        if (!Number.isFinite(v)) return;
                        setOriginMm((prev) => {
                          const next: Vec3 = [...prev];
                          next[idx] = v;
                          return next;
                        });
                      }}
                    />
                  </label>
                ))}
              </div>
            </div>

            <div className="je-section">
              <div className="je-section-title">Axis (unit vector, parent frame)</div>
              <div className="prop-vec-grid">
                {(['X', 'Y', 'Z'] as const).map((lbl, idx) => (
                  <label key={lbl} className="prop-vec-input-cell">
                    <span className={`axis-tag axis-${lbl.toLowerCase()}`}>{lbl}</span>
                    <input
                      type="number"
                      step={0.1}
                      value={axis[idx]}
                      onChange={(e) => {
                        const v = Number(e.target.value);
                        if (!Number.isFinite(v)) return;
                        setAxis((prev) => {
                          const next: Vec3 = [...prev];
                          next[idx] = v;
                          return next;
                        });
                      }}
                    />
                  </label>
                ))}
              </div>
            </div>
          </div>

          <div className="je-grid-3">
            <div className="je-field">
              <span>Transmission</span>
              <div className="je-tx-row">
                <select
                  className="prop-select"
                  value={transmissionId}
                  onChange={(e) => setTransmissionId(e.target.value)}
                >
                  <option value="">None</option>
                  {Object.values(transmissions).map((tx) => (
                    <option key={tx.id} value={tx.id}>
                      {tx.name} {tx.verified ? '(verified)' : '(unverified)'}
                    </option>
                  ))}
                </select>
                <button
                  type="button"
                  className="btn-secondary btn-xs"
                  onClick={() => setShowAddTx((v) => !v)}
                >
                  +
                </button>
              </div>
            </div>
            <label className="je-field">
              <span>Direction Sign (s)</span>
              <select
                className="prop-select"
                value={direction}
                onChange={(e) => setDirection(Number(e.target.value) === -1 ? -1 : 1)}
              >
                <option value={1}>+1 (Normal)</option>
                <option value={-1}>-1 (Inverted)</option>
              </select>
            </label>
            <label className="je-field">
              <span>Zero Offset (deg)</span>
              <input
                type="number"
                className="prop-text-input"
                step={1}
                value={zeroOffsetDeg}
                onChange={(e) => setZeroOffsetDeg(Number(e.target.value) || 0)}
              />
            </label>
          </div>

          {showAddTx && (
            <div className="je-add-tx">
              <input
                type="text"
                className="prop-text-input"
                placeholder="Transmission name (e.g. Elbow 15:1)"
                value={newTxName}
                onChange={(e) => setNewTxName(e.target.value)}
              />
              <input
                type="number"
                className="prop-text-input"
                style={{ maxWidth: '100px' }}
                min={0.01}
                step={0.5}
                value={newTxRatio}
                onChange={(e) => setNewTxRatio(e.target.value)}
                placeholder="Ratio"
              />
              <button type="button" className="btn-primary btn-xs" onClick={handleAddTransmission}>
                Add (unverified)
              </button>
            </div>
          )}

          <div className="je-section">
            <label className="je-check-item">
              <input
                type="checkbox"
                checked={limitsEnabled}
                onChange={(e) => setLimitsEnabled(e.target.checked)}
              />
              <span>Enable Angle Limits (unchecked = continuous rotation)</span>
            </label>
            {limitsEnabled && (
              <div className="je-grid-2" style={{ marginTop: '6px' }}>
                <label className="je-field">
                  <span>Min Output Angle (deg)</span>
                  <input
                    type="number"
                    className="prop-text-input"
                    value={limitMinDeg}
                    onChange={(e) => setLimitMinDeg(Number(e.target.value) || 0)}
                  />
                </label>
                <label className="je-field">
                  <span>Max Output Angle (deg)</span>
                  <input
                    type="number"
                    className="prop-text-input"
                    value={limitMaxDeg}
                    onChange={(e) => setLimitMaxDeg(Number(e.target.value) || 0)}
                  />
                </label>
              </div>
            )}
          </div>
        </div>

        <div className="modal-footer">
          {cadDefaultForJoint && (
            <button
              type="button"
              className="btn-secondary"
              style={{ marginRight: 'auto' }}
              onClick={handleLoadCadDefault}
              title="Load exact CAD origin, axis & driven chain for this joint"
            >
              Use CAD Default
            </button>
          )}
          <button
            type="button"
            className="btn-secondary"
            onClick={() => setEditingJointId(null)}
          >
            Cancel
          </button>
          <button type="button" className="btn-primary" onClick={handleSave}>
            Save Joint
          </button>
        </div>
      </div>
    </div>
  );
}
