import { useState } from 'react';
import { isTransformModified } from '../core/assembly/transforms';
import { useAppStore } from '../state/useAppStore';

const DEFAULT_EXPANDED = new Set([
  'current_assembly',
  'current_assembly/base_assembly',
  'current_assembly/shoulder_assembly',
]);

export function AssemblyExplorer() {
  const cadStatus = useAppStore((s) => s.cadStatus);
  const cadError = useAppStore((s) => s.cadError);
  const rootIds = useAppStore((s) => s.rootComponentIds);
  const childrenByParent = useAppStore((s) => s.childrenByParent);
  const components = useAppStore((s) => s.components);
  const selectedId = useAppStore((s) => s.selectedComponentId);
  const selectComponent = useAppStore((s) => s.selectComponent);
  const setComponentVisibility = useAppStore((s) => s.setComponentVisibility);
  const setComponentLocked = useAppStore((s) => s.setComponentLocked);
  const renameComponent = useAppStore((s) => s.renameComponent);
  const triggerCadReload = useAppStore((s) => s.triggerCadReload);

  const [expanded, setExpanded] = useState<Set<string>>(() => new Set(DEFAULT_EXPANDED));
  const [renamingId, setRenamingId] = useState<string | null>(null);
  const [renameDraft, setRenameDraft] = useState('');

  const toggleExpand = (id: string) => {
    setExpanded((prev) => {
      const next = new Set(prev);
      if (next.has(id)) next.delete(id);
      else next.add(id);
      return next;
    });
  };

  const partCount = Object.values(components).filter(
    (c) => (childrenByParent[c.id]?.length ?? 0) === 0,
  ).length;

  const commitRename = () => {
    if (renamingId && renameDraft.trim()) {
      renameComponent(renamingId, renameDraft);
    }
    setRenamingId(null);
  };

  const renderNode = (id: string, depth: number) => {
    const comp = components[id];
    if (!comp) return null;
    const children = childrenByParent[id] ?? [];
    const isAssembly = children.length > 0;
    const isExpanded = expanded.has(id);
    const isSelected = selectedId === id;
    const modified = isTransformModified(comp);

    return (
      <div key={id}>
        <div
          className={`tree-row${isSelected ? ' selected' : ''}${!comp.visible ? ' is-hidden' : ''}`}
          style={{ paddingLeft: `${8 + depth * 12}px` }}
          onClick={() => selectComponent(id)}
          onDoubleClick={() => {
            if (!comp.locked) {
              setRenamingId(id);
              setRenameDraft(comp.name);
            }
          }}
          role="treeitem"
          aria-selected={isSelected}
          aria-expanded={isAssembly ? isExpanded : undefined}
          title={`${id}\nDouble-click to rename`}
        >
          {isAssembly ? (
            <button
              type="button"
              className="tree-chevron"
              aria-label={isExpanded ? 'Collapse' : 'Expand'}
              onClick={(e) => {
                e.stopPropagation();
                toggleExpand(id);
              }}
            >
              {isExpanded ? '▾' : '▸'}
            </button>
          ) : (
            <span className="tree-chevron-spacer" />
          )}

          <span className={`tree-kind ${isAssembly ? 'kind-asm' : 'kind-part'}`}>
            {isAssembly ? 'A' : 'P'}
          </span>

          {renamingId === id ? (
            <input
              type="text"
              className="tree-rename-input"
              value={renameDraft}
              autoFocus
              onClick={(e) => e.stopPropagation()}
              onChange={(e) => setRenameDraft(e.target.value)}
              onKeyDown={(e) => {
                if (e.key === 'Enter') commitRename();
                else if (e.key === 'Escape') setRenamingId(null);
              }}
              onBlur={commitRename}
            />
          ) : (
            <span className="tree-label">
              {comp.name}
              {modified && (
                <span className="tree-mod-dot" title="Transform modified from imported CAD">
                  •
                </span>
              )}
            </span>
          )}

          {comp.sourceType === 'duplicate' && <span className="tree-tag">dup</span>}
          {comp.sourceType === 'imported_extra' && <span className="tree-tag">ext</span>}

          <div className="tree-actions" onClick={(e) => e.stopPropagation()}>
            <button
              type="button"
              className={`tree-act-btn${!comp.visible ? ' act-off' : ''}`}
              title={comp.visible ? 'Hide' : 'Show'}
              aria-label={comp.visible ? `Hide ${comp.name}` : `Show ${comp.name}`}
              onClick={() => setComponentVisibility(id, !comp.visible)}
            >
              {comp.visible ? 'V' : '—'}
            </button>
            <button
              type="button"
              className={`tree-act-btn${comp.locked ? ' act-locked' : ''}`}
              title={comp.locked ? 'Unlock' : 'Lock'}
              aria-label={comp.locked ? `Unlock ${comp.name}` : `Lock ${comp.name}`}
              onClick={() => setComponentLocked(id, !comp.locked)}
            >
              {comp.locked ? 'L' : 'u'}
            </button>
          </div>
        </div>
        {isAssembly && isExpanded && children.map((cid) => renderNode(cid, depth + 1))}
      </div>
    );
  };

  return (
    <aside className="panel panel-left">
      <div className="panel-header">
        Assembly Explorer{cadStatus === 'loaded' ? ` (${partCount})` : ''}
      </div>
      <div className="panel-body explorer-body">
        {cadStatus === 'loading' || cadStatus === 'idle' ? (
          <div className="empty-state">
            <p className="empty-title">Loading CAD assembly…</p>
            <p className="empty-note">Fetching manifest and 3D geometry.</p>
          </div>
        ) : cadStatus === 'error' ? (
          <div className="empty-state error-state">
            <p className="empty-title">CAD load failed</p>
            <p className="empty-note">{cadError}</p>
            <button type="button" className="btn-retry" onClick={triggerCadReload}>
              Retry
            </button>
          </div>
        ) : (
          <div className="tree-root" role="tree" aria-label="Assembly hierarchy">
            {rootIds.map((id) => renderNode(id, 0))}
          </div>
        )}
      </div>
    </aside>
  );
}
