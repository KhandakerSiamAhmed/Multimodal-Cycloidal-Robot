import { useMemo, useState } from 'react';
import { isTransformModified } from '../core/assembly/transforms';
import { useAppStore } from '../state/useAppStore';
import {
  IconBox,
  IconChevronDown,
  IconChevronRight,
  IconClose,
  IconEye,
  IconEyeOff,
  IconLayers,
  IconLock,
  IconSearch,
  IconUnlock,
} from './Icons';

const DEFAULT_EXPANDED = new Set([
  'current_assembly',
  'current_assembly/base_assembly',
  'current_assembly/shoulder_assembly',
]);

interface AssemblyExplorerProps {
  widthPx?: number;
  onClose?: () => void;
}

export function AssemblyExplorer({ widthPx, onClose }: AssemblyExplorerProps) {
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
  const [filterQuery, setFilterQuery] = useState('');

  const trimmedQuery = filterQuery.trim().toLowerCase();

  // When filtering, keep every matching node plus all of its ancestors
  const visibleIds = useMemo(() => {
    if (!trimmedQuery) return null;
    const set = new Set<string>();
    const visit = (id: string): boolean => {
      const comp = components[id];
      if (!comp) return false;
      const selfMatch =
        comp.name.toLowerCase().includes(trimmedQuery) ||
        comp.id.toLowerCase().includes(trimmedQuery);
      let childMatch = false;
      for (const cid of childrenByParent[id] ?? []) {
        if (visit(cid)) childMatch = true;
      }
      if (selfMatch || childMatch) {
        set.add(id);
        return true;
      }
      return false;
    };
    for (const rid of rootIds) visit(rid);
    return set;
  }, [trimmedQuery, components, childrenByParent, rootIds]);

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
    if (visibleIds && !visibleIds.has(id)) return null;
    const comp = components[id];
    if (!comp) return null;
    const allChildren = childrenByParent[id] ?? [];
    const isAssembly = allChildren.length > 0;
    const isExpanded = trimmedQuery ? true : expanded.has(id);
    const isSelected = selectedId === id;
    const modified = isTransformModified(comp);
    const hasActiveFlag = !comp.visible || comp.locked;

    return (
      <div key={id}>
        <div
          className={`tree-row${isSelected ? ' selected' : ''}${!comp.visible ? ' is-hidden' : ''}${hasActiveFlag ? ' has-flag' : ''}`}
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
              {isExpanded ? <IconChevronDown size={11} /> : <IconChevronRight size={11} />}
            </button>
          ) : (
            <span className="tree-chevron-spacer" />
          )}

          <span className={`tree-icon ${isAssembly ? 'icon-asm' : 'icon-part'}`}>
            {isAssembly ? <IconLayers size={12} /> : <IconBox size={12} />}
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
              className={`tree-act-btn${!comp.visible ? ' act-off is-pinned' : ''}`}
              title={comp.visible ? 'Hide' : 'Show'}
              aria-label={comp.visible ? `Hide ${comp.name}` : `Show ${comp.name}`}
              onClick={() => setComponentVisibility(id, !comp.visible)}
            >
              {comp.visible ? <IconEye size={12} /> : <IconEyeOff size={12} />}
            </button>
            <button
              type="button"
              className={`tree-act-btn${comp.locked ? ' act-locked is-pinned' : ''}`}
              title={comp.locked ? 'Unlock' : 'Lock'}
              aria-label={comp.locked ? `Unlock ${comp.name}` : `Lock ${comp.name}`}
              onClick={() => setComponentLocked(id, !comp.locked)}
            >
              {comp.locked ? <IconLock size={12} /> : <IconUnlock size={12} />}
            </button>
          </div>
        </div>
        {isAssembly && isExpanded && allChildren.map((cid) => renderNode(cid, depth + 1))}
      </div>
    );
  };

  return (
    <aside
      className="panel panel-left"
      style={widthPx != null ? { width: `${widthPx}px` } : undefined}
    >
      <div className="panel-header">
        <span className="panel-header-title">
          Assembly{cadStatus === 'loaded' ? <span className="panel-count">{partCount}</span> : null}
        </span>
        {onClose && (
          <button
            type="button"
            className="panel-close-btn"
            onClick={onClose}
            title="Collapse Assembly Explorer ([)"
            aria-label="Collapse Assembly Explorer"
          >
            <IconClose size={12} />
          </button>
        )}
      </div>

      {cadStatus === 'loaded' && (
        <div className="explorer-search">
          <IconSearch size={12} className="explorer-search-icon" />
          <input
            type="text"
            className="explorer-search-input"
            placeholder="Filter parts…"
            aria-label="Filter parts"
            value={filterQuery}
            onChange={(e) => setFilterQuery(e.target.value)}
            onKeyDown={(e) => {
              if (e.key === 'Escape' && filterQuery) {
                e.stopPropagation();
                setFilterQuery('');
              }
            }}
          />
          {filterQuery && (
            <button
              type="button"
              className="explorer-search-clear"
              onClick={() => setFilterQuery('')}
              aria-label="Clear filter"
            >
              <IconClose size={11} />
            </button>
          )}
        </div>
      )}

      <div className="panel-body explorer-body">
        {cadStatus === 'loading' || cadStatus === 'idle' ? (
          <div className="empty-inline">Loading CAD assembly…</div>
        ) : cadStatus === 'error' ? (
          <div className="empty-state error-state">
            <p className="empty-title">CAD load failed</p>
            <p className="empty-note">{cadError}</p>
            <button type="button" className="btn-retry" onClick={triggerCadReload}>
              Retry
            </button>
          </div>
        ) : visibleIds && visibleIds.size === 0 ? (
          <div className="empty-inline">No matching parts</div>
        ) : (
          <div className="tree-root" role="tree" aria-label="Assembly hierarchy">
            {rootIds.map((id) => renderNode(id, 0))}
          </div>
        )}
      </div>
    </aside>
  );
}
