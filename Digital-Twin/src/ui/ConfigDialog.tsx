import { useRef, useState } from 'react';
import {
  parseConfiguration,
  serializeConfiguration,
} from '../core/config/ConfigurationManager';
import { getSceneManager } from '../scene/sceneBridge';
import { useAppStore } from '../state/useAppStore';
import type { AppConfiguration } from '../core/types';
import { ConfirmDialog } from './ConfirmDialog';
import { IconClose } from './Icons';

function mountDuplicates(
  duplicates: Array<{ sourceId: string; newId: string; rootOfDuplicate: boolean }>,
): void {
  const manager = getSceneManager();
  if (!manager || duplicates.length === 0) return;
  const roots = duplicates.filter((d) => d.rootOfDuplicate);
  for (const r of roots) {
    const idMap: Record<string, string> = {};
    for (const d of duplicates) {
      if (d.newId === r.newId || d.newId.startsWith(`${r.newId}/`)) {
        idMap[d.sourceId] = d.newId;
      } else {
        idMap[d.sourceId] = d.newId;
      }
    }
    manager.cloneSubtree(r.sourceId, idMap);
  }
}

function downloadJson(config: AppConfiguration): void {
  const slug =
    config.name
      .toLowerCase()
      .replace(/[^a-z0-9]+/g, '_')
      .replace(/^_+|_+$/g, '') || 'configuration';
  const blob = new Blob([serializeConfiguration(config)], { type: 'application/json' });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = `${slug}.json`;
  document.body.appendChild(a);
  a.click();
  document.body.removeChild(a);
  URL.revokeObjectURL(url);
}

export function ConfigDialog() {
  const open = useAppStore((s) => s.configDialogOpen);
  const setOpen = useAppStore((s) => s.setConfigDialogOpen);
  const activeConfigName = useAppStore((s) => s.activeConfigName);
  const catalog = useAppStore((s) => s.catalog);
  const activeAssetUrl = useAppStore((s) => s.activeAssetUrl);
  const manifest = useAppStore((s) => s.manifest);
  const selectCadRevision = useAppStore((s) => s.selectCadRevision);
  const savedConfigs = useAppStore((s) => s.savedConfigs);
  const isDirty = useAppStore((s) => s.isDirty);
  const pending = useAppStore((s) => s.pendingConfigApply);
  const saveCurrentConfig = useAppStore((s) => s.saveCurrentConfig);
  const duplicateSavedConfig = useAppStore((s) => s.duplicateSavedConfig);
  const renameSavedConfig = useAppStore((s) => s.renameSavedConfig);
  const deleteSavedConfig = useAppStore((s) => s.deleteSavedConfig);
  const requestApplyConfig = useAppStore((s) => s.requestApplyConfig);
  const confirmApplyPendingConfig = useAppStore((s) => s.confirmApplyPendingConfig);
  const cancelPendingConfig = useAppStore((s) => s.cancelPendingConfig);
  const resetAllTransforms = useAppStore((s) => s.resetAllTransforms);
  const setStatusMessage = useAppStore((s) => s.setStatusMessage);

  const fileInputRef = useRef<HTMLInputElement | null>(null);
  const [newName, setNewName] = useState('');
  const [renamingId, setRenamingId] = useState<string | null>(null);
  const [renameDraft, setRenameDraft] = useState('');
  const [errorMsg, setErrorMsg] = useState<string | null>(null);
  const [confirmDeleteId, setConfirmDeleteId] = useState<string | null>(null);
  const [confirmRestoreAll, setConfirmRestoreAll] = useState(false);
  const [selectedRevPath, setSelectedRevPath] = useState('');

  const catalogOptions =
    catalog?.assets.flatMap((asset) =>
      asset.revisions.map((rev) => ({
        label: `${asset.name} (${asset.assetId}@${rev.revision}, ${rev.partInstanceCount} parts)`,
        path: rev.path,
      })),
    ) ?? [];
  const chosenRevPath = selectedRevPath || activeAssetUrl;

  const handleImportJson = async (file: File) => {
    setErrorMsg(null);
    try {
      const text = await file.text();
      const cfg = parseConfiguration(text);
      const res = requestApplyConfig(cfg);
      if (res.applied && res.duplicatesToMount) {
        mountDuplicates(res.duplicatesToMount);
      }
      setOpen(false);
    } catch (err) {
      setErrorMsg(err instanceof Error ? err.message : String(err));
    }
  };

  const handleLoadConfig = (cfg: AppConfiguration) => {
    setErrorMsg(null);
    const res = requestApplyConfig(cfg);
    if (res.applied) {
      if (res.duplicatesToMount) mountDuplicates(res.duplicatesToMount);
      setOpen(false);
    }
  };

  const handleExportCurrent = () => {
    const cfg = saveCurrentConfig(activeConfigName);
    downloadJson(cfg);
    setStatusMessage(`Exported "${cfg.name}" as JSON.`);
  };

  const handleSaveAs = () => {
    const name = newName.trim();
    if (!name) return;
    saveCurrentConfig(name);
    setNewName('');
  };

  const deleteTarget = confirmDeleteId
    ? savedConfigs.find((c) => c.id === confirmDeleteId)
    : null;

  return (
    <>
      {open && (
        <div
          className="modal-backdrop"
          role="dialog"
          aria-modal="true"
          aria-label="Configuration Manager"
        >
          <div className="modal-card modal-lg">
            <div className="modal-header">
              <span>
                Configurations{' '}
                <span className="modal-subtitle">
                  Active: {activeConfigName}
                  {isDirty ? ' (unsaved)' : ''}
                </span>
              </span>
              <button
                type="button"
                className="panel-close-btn"
                onClick={() => setOpen(false)}
                aria-label="Close Configurations"
              >
                <IconClose size={13} />
              </button>
            </div>

            <div className="modal-body config-modal-body">
              {errorMsg && <div className="inline-error">{errorMsg}</div>}

              {manifest && (
                <div className="modal-section">
                  <div className="config-list-title modal-section-title">
                    Active CAD Asset &amp; Revision
                  </div>
                  <div className="je-pick-row">
                    <select
                      className="prop-select"
                      value={chosenRevPath}
                      onChange={(e) => setSelectedRevPath(e.target.value)}
                    >
                      {catalogOptions.length > 0 ? (
                        catalogOptions.map((opt) => (
                          <option key={opt.path} value={opt.path}>
                            {opt.label}
                          </option>
                        ))
                      ) : (
                        <option value={activeAssetUrl}>
                          {manifest.assetId}@{manifest.revision}
                        </option>
                      )}
                    </select>
                    <button
                      type="button"
                      className="btn-secondary btn-xs"
                      disabled={chosenRevPath === activeAssetUrl}
                      onClick={() => {
                        selectCadRevision(chosenRevPath);
                        setOpen(false);
                      }}
                    >
                      Switch Revision
                    </button>
                  </div>
                </div>
              )}

              <div className="config-actions-row">
                <button
                  type="button"
                  className="btn-primary"
                  onClick={() => saveCurrentConfig()}
                >
                  Save Current
                </button>
                <button type="button" className="btn-secondary" onClick={handleExportCurrent}>
                  Export JSON
                </button>
                <button
                  type="button"
                  className="btn-secondary"
                  onClick={() => fileInputRef.current?.click()}
                >
                  Import JSON
                </button>
                <button
                  type="button"
                  className="btn-secondary"
                  onClick={() => setConfirmRestoreAll(true)}
                >
                  Restore All Imported
                </button>
                <input
                  ref={fileInputRef}
                  type="file"
                  accept=".json,application/json"
                  style={{ display: 'none' }}
                  onChange={(e) => {
                    const f = e.target.files?.[0];
                    if (f) void handleImportJson(f);
                    e.target.value = '';
                  }}
                />
              </div>

              <div className="config-save-as">
                <input
                  type="text"
                  placeholder="Save copy as new configuration name…"
                  value={newName}
                  onChange={(e) => setNewName(e.target.value)}
                  onKeyDown={(e) => {
                    if (e.key === 'Enter') handleSaveAs();
                  }}
                />
                <button
                  type="button"
                  className="btn-secondary"
                  disabled={!newName.trim()}
                  onClick={handleSaveAs}
                >
                  Save As
                </button>
              </div>

              <div className="config-list-title">Saved in Browser ({savedConfigs.length})</div>
              {savedConfigs.length === 0 ? (
                <div className="empty-state">
                  <p className="empty-note">
                    No saved configurations yet. Browser autosave keeps your latest working state;
                    use <strong>Save Current</strong> or <strong>Export JSON</strong> (save into{' '}
                    <code>03_CONFIGURATIONS/saved_states/</code>) for named snapshots.
                  </p>
                </div>
              ) : (
                <div className="config-list">
                  {savedConfigs.map((cfg) => (
                    <div key={cfg.id} className="config-item">
                      <div className="config-item-info">
                        {renamingId === cfg.id ? (
                          <input
                            type="text"
                            className="inline-rename-input"
                            value={renameDraft}
                            autoFocus
                            onChange={(e) => setRenameDraft(e.target.value)}
                            onKeyDown={(e) => {
                              if (e.key === 'Enter') {
                                renameSavedConfig(cfg.id, renameDraft);
                                setRenamingId(null);
                              } else if (e.key === 'Escape') {
                                setRenamingId(null);
                              }
                            }}
                            onBlur={() => {
                              renameSavedConfig(cfg.id, renameDraft);
                              setRenamingId(null);
                            }}
                          />
                        ) : (
                          <div className="config-item-name">{cfg.name}</div>
                        )}
                        <div className="config-item-meta">
                          {cfg.assets.map((a) => `${a.assetId}@${a.revision}`).join(', ') ||
                            'no assets'}{' '}
                          · {Object.keys(cfg.placements).length} nodes ·{' '}
                          {Object.keys(cfg.relationships).length} rels ·{' '}
                          {new Date(cfg.updatedAt).toLocaleString()}
                        </div>
                      </div>
                      <div className="config-item-btns">
                        <button
                          type="button"
                          className="btn-secondary btn-xs"
                          onClick={() => handleLoadConfig(cfg)}
                        >
                          Load
                        </button>
                        <button
                          type="button"
                          className="btn-secondary btn-xs"
                          onClick={() => {
                            setRenamingId(cfg.id);
                            setRenameDraft(cfg.name);
                          }}
                        >
                          Rename
                        </button>
                        <button
                          type="button"
                          className="btn-secondary btn-xs"
                          onClick={() => duplicateSavedConfig(cfg.id, `${cfg.name} (Copy)`)}
                        >
                          Dup
                        </button>
                        <button
                          type="button"
                          className="btn-secondary btn-xs"
                          onClick={() => downloadJson(cfg)}
                        >
                          JSON
                        </button>
                        <button
                          type="button"
                          className="btn-danger btn-xs"
                          onClick={() => setConfirmDeleteId(cfg.id)}
                        >
                          Del
                        </button>
                      </div>
                    </div>
                  ))}
                </div>
              )}
            </div>

            <div className="modal-footer">
              <button type="button" className="btn-secondary" onClick={() => setOpen(false)}>
                Close
              </button>
            </div>
          </div>
        </div>
      )}

      {/* Compatibility warning modal when config does not match current manifest */}
      {pending && (
        <div
          className="modal-backdrop"
          role="dialog"
          aria-modal="true"
          aria-label="Configuration Compatibility Warning"
        >
          <div className="modal-card modal-md">
            <div className="modal-header">
              <span>Configuration Compatibility Warning</span>
            </div>
            <div className="modal-body config-modal-body">
              <p className="modal-text">
                <strong>{pending.config.name}</strong> differs from the currently loaded CAD
                manifest. Nothing will be discarded unless you choose to apply matching entries.
              </p>

              {pending.report.revisionMismatches.length > 0 && (
                <div className="compat-block">
                  <div className="compat-title">Revision mismatches</div>
                  <ul>
                    {pending.report.revisionMismatches.map((m) => (
                      <li key={m.assetId}>
                        <code>{m.assetId}</code>: config expects <code>{m.expected}</code>, loaded{' '}
                        <code>{m.actual ?? 'missing'}</code>
                      </li>
                    ))}
                  </ul>
                </div>
              )}

              {pending.report.modifiedSourceFiles.length > 0 && (
                <div className="compat-block">
                  <div className="compat-title">
                    Modified STEP source files ({pending.report.modifiedSourceFiles.length})
                  </div>
                  <ul>
                    {pending.report.modifiedSourceFiles.slice(0, 8).map((f) => (
                      <li key={f}>
                        <code>{f}</code>
                      </li>
                    ))}
                  </ul>
                </div>
              )}

              {pending.report.missingInManifest.length > 0 && (
                <div className="compat-block">
                  <div className="compat-title">
                    Missing in current CAD ({pending.report.missingInManifest.length})
                  </div>
                  <ul>
                    {pending.report.missingInManifest.slice(0, 8).map((id) => (
                      <li key={id}>
                        <code>{id}</code>
                      </li>
                    ))}
                  </ul>
                </div>
              )}

              {pending.report.newInManifest.length > 0 && (
                <div className="compat-block">
                  <div className="compat-title">
                    New in current CAD ({pending.report.newInManifest.length})
                  </div>
                  <p className="modal-note">
                    These will stay at their imported CAD positions if applied partially.
                  </p>
                </div>
              )}

              {pending.report.customComponents.length > 0 && (
                <div className="compat-block">
                  <div className="compat-title">
                    Custom / duplicated items ({pending.report.customComponents.length})
                  </div>
                  <p className="modal-note">
                    Duplicates of valid manifest nodes are recreated; external GLB files must be
                    re-imported manually.
                  </p>
                </div>
              )}
            </div>
            <div className="modal-footer">
              <button type="button" className="btn-secondary" onClick={cancelPendingConfig}>
                Cancel
              </button>
              <button
                type="button"
                className="btn-primary"
                onClick={() => {
                  const dups = confirmApplyPendingConfig();
                  mountDuplicates(dups);
                  setOpen(false);
                }}
              >
                Apply Partial (Keep Matching)
              </button>
            </div>
          </div>
        </div>
      )}

      <ConfirmDialog
        open={Boolean(deleteTarget)}
        title="Delete Saved Configuration"
        message={`Permanently delete "${deleteTarget?.name ?? ''}" from browser storage?`}
        confirmLabel="Delete"
        danger
        onCancel={() => setConfirmDeleteId(null)}
        onConfirm={() => {
          if (deleteTarget) deleteSavedConfig(deleteTarget.id);
          setConfirmDeleteId(null);
        }}
      />

      <ConfirmDialog
        open={confirmRestoreAll}
        title="Restore All Imported Transforms"
        message="Reset every unlocked component back to its original imported SolidWorks CAD position and rotation?"
        confirmLabel="Restore All"
        onCancel={() => setConfirmRestoreAll(false)}
        onConfirm={() => {
          resetAllTransforms();
          setConfirmRestoreAll(false);
        }}
      />
    </>
  );
}
