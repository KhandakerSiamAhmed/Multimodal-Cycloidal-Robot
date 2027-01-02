import { useEffect, useMemo, useState } from 'react';
import {
  eulerDegToQuat,
  isTransformModified,
  localToWorldTransform,
  quatToEulerDeg,
  wouldCreateCycle,
} from '../core/assembly/transforms';
import { getSceneManager } from '../scene/sceneBridge';
import { useAppStore } from '../state/useAppStore';
import type { AssemblyRelationship, RelationshipType, Vec3 } from '../core/types';
import { ConfirmDialog } from './ConfirmDialog';
import { IconClose, IconEye, IconEyeOff, IconLock, IconUnlock } from './Icons';

interface PropertiesPanelProps {
  widthPx?: number;
  onClose?: () => void;
}

function round2(n: number): string {
  const r = Math.abs(n) < 1e-4 ? 0 : n;
  return r.toFixed(2);
}

interface Vec3InputsProps {
  values: Vec3;
  step: string;
  disabled: boolean;
  onCommit: (next: Vec3) => void;
}

function Vec3Inputs({ values, step, disabled, onCommit }: Vec3InputsProps) {
  const [drafts, setDrafts] = useState<[string, string, string]>([
    round2(values[0]),
    round2(values[1]),
    round2(values[2]),
  ]);
  const [editing, setEditing] = useState<number | null>(null);

  useEffect(() => {
    if (editing !== null) return;
    setDrafts([round2(values[0]), round2(values[1]), round2(values[2])]);
  }, [values[0], values[1], values[2], editing]);

  const commitIndex = (idx: number, raw: string) => {
    const parsed = Number(raw);
    if (!Number.isFinite(parsed)) {
      setDrafts((d) => {
        const next: [string, string, string] = [...d] as [string, string, string];
        next[idx] = round2(values[idx]);
        return next;
      });
      return;
    }
    const nextVec: Vec3 = [values[0], values[1], values[2]];
    nextVec[idx] = parsed;
    onCommit(nextVec);
  };

  const tags = ['X', 'Y', 'Z'] as const;
  const classes = ['axis-x', 'axis-y', 'axis-z'] as const;

  return (
    <div className="prop-vec-grid">
      {tags.map((tag, idx) => (
        <label key={tag} className="prop-vec-input-cell">
          <span className={`axis-tag ${classes[idx]}`}>{tag}</span>
          <input
            type="number"
            step={step}
            disabled={disabled}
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
              commitIndex(idx, drafts[idx]);
            }}
            onKeyDown={(e) => {
              if (e.key === 'Enter') {
                setEditing(null);
                commitIndex(idx, drafts[idx]);
                (e.target as HTMLInputElement).blur();
              } else if (e.key === 'Escape') {
                setEditing(null);
                setDrafts([round2(values[0]), round2(values[1]), round2(values[2])]);
                (e.target as HTMLInputElement).blur();
              }
            }}
          />
        </label>
      ))}
    </div>
  );
}

export function PropertiesPanel({ widthPx, onClose }: PropertiesPanelProps) {
  const selectedId = useAppStore((s) => s.selectedComponentId);
  const components = useAppStore((s) => s.components);
  const rootIds = useAppStore((s) => s.rootComponentIds);
  const childrenByParent = useAppStore((s) => s.childrenByParent);
  const manifest = useAppStore((s) => s.manifest);
  const transformSpace = useAppStore((s) => s.transformSpace);
  const relationships = useAppStore((s) => s.relationships);
  const joints = useAppStore((s) => s.joints);
  const transmissions = useAppStore((s) => s.transmissions);
  const setEditingJointId = useAppStore((s) => s.setEditingJointId);

  const setTransformSpace = useAppStore((s) => s.setTransformSpace);
  const renameComponent = useAppStore((s) => s.renameComponent);
  const setComponentVisibility = useAppStore((s) => s.setComponentVisibility);
  const setComponentLocked = useAppStore((s) => s.setComponentLocked);
  const setComponentLocalTransform = useAppStore((s) => s.setComponentLocalTransform);
  const setComponentWorldTransform = useAppStore((s) => s.setComponentWorldTransform);
  const resetComponentTransform = useAppStore((s) => s.resetComponentTransform);
  const reparentComponent = useAppStore((s) => s.reparentComponent);
  const addDuplicatedSubtree = useAppStore((s) => s.addDuplicatedSubtree);
  const deleteComponent = useAppStore((s) => s.deleteComponent);
  const upsertRelationship = useAppStore((s) => s.upsertRelationship);
  const deleteRelationship = useAppStore((s) => s.deleteRelationship);
  const setStatusMessage = useAppStore((s) => s.setStatusMessage);

  const comp = selectedId ? components[selectedId] : undefined;

  const [nameDraft, setNameDraft] = useState('');
  const [confirmDeleteOpen, setConfirmDeleteOpen] = useState(false);
  const [relFormOpen, setRelFormOpen] = useState(false);
  const [editingRelId, setEditingRelId] = useState<string | null>(null);
  const [relType, setRelType] = useState<RelationshipType>('fixed');
  const [relRole, setRelRole] = useState<'parent' | 'child'>('parent');
  const [relPartnerId, setRelPartnerId] = useState('');
  const [relPosMm, setRelPosMm] = useState<Vec3>([0, 0, 0]);
  const [relRotDeg, setRelRotDeg] = useState<Vec3>([0, 0, 0]);

  useEffect(() => {
    setNameDraft(comp?.name ?? '');
    setRelFormOpen(false);
    setEditingRelId(null);
  }, [comp?.id, comp?.name]);

  const validParents = useMemo(() => {
    if (!comp) return [];
    return Object.values(components).filter(
      (cand) => !wouldCreateCycle(comp.id, cand.id, components),
    );
  }, [comp, components]);

  const relatedRels = useMemo(() => {
    if (!comp) return [];
    return Object.values(relationships).filter(
      (r) => r.parentComponentId === comp.id || r.childComponentId === comp.id,
    );
  }, [comp, relationships]);

  if (!comp) {
    return (
      <aside
        className="panel panel-right"
        style={widthPx != null ? { width: `${widthPx}px` } : undefined}
      >
        <div className="panel-header">
          <span className="panel-header-title">Inspector</span>
          {onClose && (
            <button
              type="button"
              className="panel-close-btn"
              onClick={onClose}
              title="Collapse Inspector (])"
              aria-label="Collapse Inspector"
            >
              <IconClose size={12} />
            </button>
          )}
        </div>
        <div className="panel-body">
          <div className="empty-inline">Select a component in the viewport or assembly tree.</div>
        </div>
      </aside>
    );
  }

  const isRoot = comp.parentId === null && rootIds.includes(comp.id);
  const isAssembly = (childrenByParent[comp.id]?.length ?? 0) > 0;
  const manifestNode = manifest?.nodes.find((n) => n.id === comp.id);
  const modified = isTransformModified(comp);

  const activeTransform =
    transformSpace === 'world'
      ? localToWorldTransform(comp.id, components)
      : comp.localTransform;
  const posMm: Vec3 = [
    activeTransform.position[0] * 1000,
    activeTransform.position[1] * 1000,
    activeTransform.position[2] * 1000,
  ];
  const rotDeg = quatToEulerDeg(activeTransform.rotation);

  const applyPosMm = (nextMm: Vec3) => {
    const nextTransform = {
      position: [nextMm[0] / 1000, nextMm[1] / 1000, nextMm[2] / 1000] as Vec3,
      rotation: activeTransform.rotation,
    };
    if (transformSpace === 'world') setComponentWorldTransform(comp.id, nextTransform);
    else setComponentLocalTransform(comp.id, nextTransform);
  };

  const applyRotDeg = (nextDeg: Vec3) => {
    const nextTransform = {
      position: activeTransform.position,
      rotation: eulerDegToQuat(nextDeg),
    };
    if (transformSpace === 'world') setComponentWorldTransform(comp.id, nextTransform);
    else setComponentLocalTransform(comp.id, nextTransform);
  };

  const handleDuplicate = () => {
    const idMap = addDuplicatedSubtree(comp.id);
    if (idMap) {
      getSceneManager()?.cloneSubtree(comp.id, idMap);
    }
  };

  const openNewRelForm = () => {
    const firstPartner = Object.keys(components).find((id) => id !== comp.id) ?? '';
    setEditingRelId(null);
    setRelType('fixed');
    setRelRole('parent');
    setRelPartnerId(firstPartner);
    setRelPosMm([0, 0, 0]);
    setRelRotDeg([0, 0, 0]);
    setRelFormOpen(true);
  };

  const openEditRelForm = (rel: AssemblyRelationship) => {
    const isParent = rel.parentComponentId === comp.id;
    setEditingRelId(rel.id);
    setRelType(rel.type);
    setRelRole(isParent ? 'parent' : 'child');
    setRelPartnerId(isParent ? rel.childComponentId : rel.parentComponentId);
    setRelPosMm([
      rel.origin.position[0] * 1000,
      rel.origin.position[1] * 1000,
      rel.origin.position[2] * 1000,
    ]);
    setRelRotDeg(quatToEulerDeg(rel.origin.rotation));
    setRelFormOpen(true);
  };

  const saveRelForm = () => {
    if (!relPartnerId || relPartnerId === comp.id) return;
    const rel: AssemblyRelationship = {
      id: editingRelId ?? `rel_${Date.now().toString(36)}_${Math.random().toString(36).slice(2, 5)}`,
      type: relType,
      parentComponentId: relRole === 'parent' ? comp.id : relPartnerId,
      childComponentId: relRole === 'parent' ? relPartnerId : comp.id,
      origin: {
        position: [relPosMm[0] / 1000, relPosMm[1] / 1000, relPosMm[2] / 1000],
        rotation: eulerDegToQuat(relRotDeg),
      },
    };
    upsertRelationship(rel);
    setRelFormOpen(false);
    setEditingRelId(null);
  };

  return (
    <aside
      className="panel panel-right"
      style={widthPx != null ? { width: `${widthPx}px` } : undefined}
    >
      <div className="panel-header">
        <span className="panel-header-title">Inspector</span>
        {onClose && (
          <button
            type="button"
            className="panel-close-btn"
            onClick={onClose}
            title="Collapse Inspector (])"
            aria-label="Collapse Inspector"
          >
            <IconClose size={12} />
          </button>
        )}
      </div>
      <div className="panel-body props-body">
        <div className="prop-section">
          <div className="prop-section-title">Identity</div>
          <label className="prop-field">
            <span className="prop-key">Name</span>
            <input
              type="text"
              className="prop-text-input"
              disabled={comp.locked}
              value={nameDraft}
              onChange={(e) => setNameDraft(e.target.value)}
              onBlur={() => renameComponent(comp.id, nameDraft)}
              onKeyDown={(e) => {
                if (e.key === 'Enter') {
                  renameComponent(comp.id, nameDraft);
                  (e.target as HTMLInputElement).blur();
                } else if (e.key === 'Escape') {
                  setNameDraft(comp.name);
                  (e.target as HTMLInputElement).blur();
                }
              }}
            />
          </label>
          <div className="prop-row prop-row-stack">
            <span className="prop-key">Stable ID</span>
            <span className="prop-val prop-mono prop-wrap">{comp.id}</span>
          </div>
          <div className="prop-row">
            <span className="prop-key">Type</span>
            <span className="prop-val">
              {isAssembly ? 'Assembly' : 'Part'}
              {comp.sourceType === 'duplicate' ? ' (Duplicate)' : ''}
              {comp.sourceType === 'imported_extra' ? ' (Extra GLB)' : ''}
            </span>
          </div>
          <label className="prop-field">
            <span className="prop-key">Parent</span>
            <select
              className="prop-select"
              disabled={isRoot || comp.locked}
              value={comp.parentId ?? ''}
              onChange={(e) => {
                const res = reparentComponent(comp.id, e.target.value || null);
                if (!res.ok && res.error) setStatusMessage(res.error);
              }}
            >
              {isRoot && <option value="">World (root)</option>}
              {!isRoot &&
                validParents.map((p) => (
                  <option key={p.id} value={p.id}>
                    {p.name}
                  </option>
                ))}
            </select>
          </label>
          {(manifestNode?.partFile || comp.sourceFileName) && (
            <div className="prop-row prop-row-stack">
              <span className="prop-key">Source File</span>
              <span className="prop-val prop-mono prop-wrap">
                {manifestNode?.partFile ?? comp.sourceFileName}
              </span>
            </div>
          )}
        </div>

        <div className="prop-section">
          <div className="prop-section-header">
            <span className="prop-section-title">Transform</span>
            <div className="mini-toggle">
              <button
                type="button"
                className={transformSpace === 'local' ? 'active' : ''}
                onClick={() => setTransformSpace('local')}
              >
                Local
              </button>
              <button
                type="button"
                className={transformSpace === 'world' ? 'active' : ''}
                onClick={() => setTransformSpace('world')}
              >
                World
              </button>
            </div>
          </div>

          <div className="prop-sub-label">Position (mm)</div>
          <Vec3Inputs
            values={posMm}
            step="0.5"
            disabled={comp.locked}
            onCommit={applyPosMm}
          />

          <div className="prop-sub-label">Rotation (deg)</div>
          <Vec3Inputs
            values={rotDeg}
            step="1"
            disabled={comp.locked}
            onCommit={applyRotDeg}
          />

          <button
            type="button"
            className="btn-secondary btn-xs"
            disabled={comp.locked || !modified}
            onClick={() => resetComponentTransform(comp.id)}
          >
            Reset to CAD{modified ? ' •' : ''}
          </button>
        </div>

        <div className="prop-section">
          <div className="prop-section-title">Component</div>
          <div className="prop-btn-grid-2">
            <button
              type="button"
              className={`btn-secondary btn-xs btn-icon-label${!comp.visible ? ' btn-warn-active' : ''}`}
              onClick={() => setComponentVisibility(comp.id, !comp.visible)}
            >
              {comp.visible ? <IconEye size={12} /> : <IconEyeOff size={12} />}
              <span>{comp.visible ? 'Visible' : 'Hidden'}</span>
            </button>
            <button
              type="button"
              className={`btn-secondary btn-xs btn-icon-label${comp.locked ? ' btn-warn-active' : ''}`}
              onClick={() => setComponentLocked(comp.id, !comp.locked)}
            >
              {comp.locked ? <IconLock size={12} /> : <IconUnlock size={12} />}
              <span>{comp.locked ? 'Locked' : 'Unlocked'}</span>
            </button>
            <button
              type="button"
              className="btn-secondary btn-xs"
              disabled={isRoot}
              onClick={handleDuplicate}
            >
              Duplicate
            </button>
            <button
              type="button"
              className="btn-danger btn-xs"
              disabled={isRoot || comp.locked}
              onClick={() => setConfirmDeleteOpen(true)}
            >
              Delete
            </button>
          </div>
        </div>

        <div className="prop-section">
          <div className="prop-section-header">
            <span className="prop-section-title">Relationships</span>
            <button type="button" className="btn-secondary btn-xs" onClick={openNewRelForm}>
              + Add
            </button>
          </div>

          {relatedRels.length === 0 && !relFormOpen && (
            <div className="prop-note">No relationships defined.</div>
          )}

          {relatedRels.map((rel) => {
            const isParent = rel.parentComponentId === comp.id;
            const partnerId = isParent ? rel.childComponentId : rel.parentComponentId;
            const partnerName = components[partnerId]?.name ?? partnerId;
            return (
              <div key={rel.id} className="rel-card">
                <div className="rel-card-head">
                  <span className="rel-type-badge">{rel.type}</span>
                  <span className="rel-role">{isParent ? '→ child:' : '← parent:'}</span>
                  <span className="rel-partner" title={partnerId}>
                    {partnerName}
                  </span>
                </div>
                <div className="rel-origin">
                  ({round2(rel.origin.position[0] * 1000)},{' '}
                  {round2(rel.origin.position[1] * 1000)},{' '}
                  {round2(rel.origin.position[2] * 1000)}) mm
                </div>
                <div className="rel-btns">
                  <button
                    type="button"
                    className="btn-secondary btn-xs"
                    onClick={() => openEditRelForm(rel)}
                  >
                    Edit
                  </button>
                  <button
                    type="button"
                    className="btn-danger btn-xs"
                    onClick={() => deleteRelationship(rel.id)}
                  >
                    Remove
                  </button>
                </div>
              </div>
            );
          })}

          {relFormOpen && (
            <div className="rel-form">
              <div className="prop-btn-row">
                <select
                  className="prop-select"
                  value={relType}
                  onChange={(e) => setRelType(e.target.value as RelationshipType)}
                >
                  <option value="fixed">Fixed</option>
                  <option value="revolute">Revolute</option>
                </select>
                <select
                  className="prop-select"
                  value={relRole}
                  onChange={(e) => setRelRole(e.target.value as 'parent' | 'child')}
                >
                  <option value="parent">This is Parent</option>
                  <option value="child">This is Child</option>
                </select>
              </div>
              <select
                className="prop-select"
                value={relPartnerId}
                onChange={(e) => setRelPartnerId(e.target.value)}
              >
                {Object.values(components)
                  .filter((c) => c.id !== comp.id)
                  .map((c) => (
                    <option key={c.id} value={c.id}>
                      {c.name}
                    </option>
                  ))}
              </select>
              <div className="prop-sub-label">Origin Position (mm)</div>
              <Vec3Inputs values={relPosMm} step="0.5" disabled={false} onCommit={setRelPosMm} />
              <div className="prop-sub-label">Origin Rotation (deg)</div>
              <Vec3Inputs values={relRotDeg} step="1" disabled={false} onCommit={setRelRotDeg} />
              <div className="prop-btn-row">
                <button type="button" className="btn-primary btn-xs" onClick={saveRelForm}>
                  Save
                </button>
                <button
                  type="button"
                  className="btn-secondary btn-xs"
                  onClick={() => {
                    setRelFormOpen(false);
                    setEditingRelId(null);
                  }}
                >
                  Cancel
                </button>
              </div>
            </div>
          )}
        </div>

        <div className="prop-section">
          <div className="prop-section-title">Linked Joints</div>
          {(() => {
            const linked = Object.values(joints).filter(
              (j) =>
                j.parentComponentId === comp.id ||
                j.childComponentId === comp.id ||
                (j.additionalDrivenIds ?? []).includes(comp.id),
            );
            if (linked.length === 0) {
              return <div className="prop-note">No joint references this component.</div>;
            }
            return linked.map((j) => {
              const role =
                j.parentComponentId === comp.id ? 'Parent (fixed ref)' : 'Driven output';
              const tx = j.transmissionId ? transmissions[j.transmissionId] : undefined;
              return (
                <div key={j.id} className="rel-card">
                  <div className="rel-card-head">
                    <span className="rel-type-badge">{j.id}</span>
                    <span className="rel-partner">{j.name}</span>
                    <span className="rel-role">· {j.status}</span>
                  </div>
                  <div className="rel-origin">
                    {role} · {tx ? `${tx.ratio}:1` : 'No ratio'}
                  </div>
                  <div className="rel-btns">
                    <button
                      type="button"
                      className="btn-secondary btn-xs"
                      onClick={() => setEditingJointId(j.id)}
                    >
                      Edit Joint
                    </button>
                  </div>
                </div>
              );
            });
          })()}
        </div>
      </div>

      <ConfirmDialog
        open={confirmDeleteOpen}
        title="Delete Component"
        message={`Delete "${comp.name}"${isAssembly ? ' and all of its children' : ''} from the working assembly? Original CAD files in CAD/ are never touched.`}
        confirmLabel="Delete"
        danger
        onCancel={() => setConfirmDeleteOpen(false)}
        onConfirm={() => {
          const res = deleteComponent(comp.id);
          if (!res.ok && res.error) setStatusMessage(res.error);
          setConfirmDeleteOpen(false);
        }}
      />
    </aside>
  );
}
