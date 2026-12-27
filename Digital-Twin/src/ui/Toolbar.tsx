import { useRef } from 'react';
import { parseExtraGlbFile } from '../cad/CadImportManager';
import { getSceneManager } from '../scene/sceneBridge';
import { useAppStore } from '../state/useAppStore';
import type { TransformMode, ViewPreset } from '../core/types';

const VIEW_PRESETS: Array<{ id: ViewPreset; label: string }> = [
  { id: 'iso', label: 'Iso' },
  { id: 'top', label: 'Top' },
  { id: 'front', label: 'Front' },
  { id: 'right', label: 'Right' },
  { id: 'fit', label: 'Fit' },
];

const TRANSFORM_MODES: Array<{ id: TransformMode; label: string; title: string }> = [
  { id: 'select', label: 'Select', title: 'Select (Q)' },
  { id: 'translate', label: 'Move', title: 'Translate (W)' },
  { id: 'rotate', label: 'Rotate', title: 'Rotate (E)' },
];

export function Toolbar() {
  const cameraMode = useAppStore((s) => s.cameraMode);
  const showGrid = useAppStore((s) => s.showGrid);
  const showAxes = useAppStore((s) => s.showAxes);
  const transformMode = useAppStore((s) => s.transformMode);
  const transformSpace = useAppStore((s) => s.transformSpace);
  const cadStatus = useAppStore((s) => s.cadStatus);
  const manifest = useAppStore((s) => s.manifest);
  const isDirty = useAppStore((s) => s.isDirty);
  const rootIds = useAppStore((s) => s.rootComponentIds);
  const setCameraMode = useAppStore((s) => s.setCameraMode);
  const toggleGrid = useAppStore((s) => s.toggleGrid);
  const toggleAxes = useAppStore((s) => s.toggleAxes);
  const ikEnabled = useAppStore((s) => s.ikEnabled);
  const setIkEnabled = useAppStore((s) => s.setIkEnabled);
  const collisionEnabled = useAppStore((s) => s.collisionEnabled);
  const collisionHasHit = useAppStore((s) => s.collisionReport.hasCollision);
  const setCollisionEnabled = useAppStore((s) => s.setCollisionEnabled);
  const setTransformMode = useAppStore((s) => s.setTransformMode);
  const setTransformSpace = useAppStore((s) => s.setTransformSpace);
  const requestView = useAppStore((s) => s.requestView);
  const saveCurrentConfig = useAppStore((s) => s.saveCurrentConfig);
  const setConfigDialogOpen = useAppStore((s) => s.setConfigDialogOpen);
  const setHardwarePanelOpen = useAppStore((s) => s.setHardwarePanelOpen);
  const hardwareState = useAppStore((s) => s.hardwareState);
  const addExtraComponent = useAppStore((s) => s.addExtraComponent);
  const setStatusMessage = useAppStore((s) => s.setStatusMessage);

  const importInputRef = useRef<HTMLInputElement | null>(null);

  const handleImportGlb = async (file: File) => {
    try {
      const { sceneRoot, displayName, localBounds } = await parseExtraGlbFile(file);
      const slug =
        displayName
          .toLowerCase()
          .replace(/[^a-z0-9]+/g, '_')
          .replace(/^_+|_+$/g, '') || 'extra';
      const nodeId = `extra/${slug}_${Date.now().toString(36)}`;
      const parentId = rootIds[0] ?? null;
      getSceneManager()?.mountExtraComponent(nodeId, parentId, sceneRoot);
      addExtraComponent(nodeId, displayName, parentId, file.name, localBounds);
    } catch (err) {
      setStatusMessage(err instanceof Error ? err.message : String(err));
    }
  };

  let statusLabel = 'Initializing…';
  let statusClass = 'status-pill';
  if (cadStatus === 'loading') {
    statusLabel = 'Loading CAD…';
  } else if (cadStatus === 'loaded' && manifest) {
    const partCount =
      manifest.partInstanceCount ?? manifest.nodes.filter((n) => n.partFile !== null).length;
    statusLabel = `${partCount} parts (${manifest.revision})${isDirty ? ' · Unsaved' : ''}`;
    statusClass = isDirty ? 'status-pill status-dirty' : 'status-pill status-ok';
  } else if (cadStatus === 'error') {
    statusLabel = 'CAD Load Error';
    statusClass = 'status-pill status-error';
  }

  return (
    <header className="toolbar">
      <div className="toolbar-brand">
        <span className="toolbar-title">4-DOF Digital Twin</span>
      </div>

      <div className="toolbar-controls">
        <div className="control-group" role="group" aria-label="Transform tools">
          {TRANSFORM_MODES.map((m) => (
            <button
              key={m.id}
              type="button"
              title={m.title}
              className={transformMode === m.id ? 'active' : ''}
              onClick={() => setTransformMode(m.id)}
            >
              {m.label}
            </button>
          ))}
        </div>

        <div className="control-group" role="group" aria-label="Coordinate space">
          <button
            type="button"
            title="Local / Global (X)"
            className={transformSpace === 'local' ? 'active' : ''}
            onClick={() => setTransformSpace('local')}
          >
            Local
          </button>
          <button
            type="button"
            title="Local / Global (X)"
            className={transformSpace === 'world' ? 'active' : ''}
            onClick={() => setTransformSpace('world')}
          >
            Global
          </button>
        </div>

        <div className="control-group" role="group" aria-label="Camera projection">
          <button
            type="button"
            className={cameraMode === 'perspective' ? 'active' : ''}
            onClick={() => setCameraMode('perspective')}
          >
            Persp
          </button>
          <button
            type="button"
            className={cameraMode === 'orthographic' ? 'active' : ''}
            onClick={() => setCameraMode('orthographic')}
          >
            Ortho
          </button>
        </div>

        <div className="control-group" role="group" aria-label="View presets">
          {VIEW_PRESETS.map((v) => (
            <button key={v.id} type="button" onClick={() => requestView(v.id)}>
              {v.label}
            </button>
          ))}
        </div>

        <div className="control-group" role="group" aria-label="Viewport helpers">
          <button type="button" className={showGrid ? 'active' : ''} onClick={toggleGrid}>
            Grid
          </button>
          <button type="button" className={showAxes ? 'active' : ''} onClick={toggleAxes}>
            Axes
          </button>
          <button
            type="button"
            disabled={cadStatus !== 'loaded'}
            className={ikEnabled ? 'active' : ''}
            onClick={() => setIkEnabled(!ikEnabled)}
            title="Toggle interactive Inverse Kinematics target gizmo"
          >
            IK Mode
          </button>
          <button
            type="button"
            disabled={cadStatus !== 'loaded'}
            className={
              collisionEnabled
                ? collisionHasHit
                  ? 'btn-collision-alert'
                  : 'active'
                : ''
            }
            onClick={() => setCollisionEnabled(!collisionEnabled)}
            title="Toggle real-time collision detection while moving"
          >
            Collision{collisionEnabled && collisionHasHit ? ' !' : ''}
          </button>
        </div>

        <div className="control-group" role="group" aria-label="Assembly actions">
          <button
            type="button"
            disabled={cadStatus !== 'loaded'}
            onClick={() => importInputRef.current?.click()}
            title="Import extra GLB/glTF component"
          >
            + GLB
          </button>
          <button
            type="button"
            disabled={cadStatus !== 'loaded'}
            className={isDirty ? 'active' : ''}
            onClick={() => saveCurrentConfig()}
            title="Save current configuration"
          >
            Save{isDirty ? ' •' : ''}
          </button>
          <button
            type="button"
            disabled={cadStatus !== 'loaded'}
            onClick={() => setConfigDialogOpen(true)}
            title="Open Configuration Manager"
          >
            Configs…
          </button>
          <button
            type="button"
            className={hardwareState === 'connected' ? 'active' : ''}
            onClick={() => setHardwarePanelOpen(true)}
            title="ESP32-C6 USB Serial / Wi-Fi HTTP Telemetry"
          >
            <span className={`hw-dot hw-dot-${hardwareState}`} /> Hardware
          </button>
          <input
            ref={importInputRef}
            type="file"
            accept=".glb,.gltf"
            style={{ display: 'none' }}
            onChange={(e) => {
              const file = e.target.files?.[0];
              if (file) void handleImportGlb(file);
              e.target.value = '';
            }}
          />
        </div>
      </div>

      <div className="toolbar-status">
        <span className={statusClass}>{statusLabel}</span>
      </div>
    </header>
  );
}
