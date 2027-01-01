import { useEffect, useRef, useState } from 'react';
import { parseExtraGlbFile } from '../cad/CadImportManager';
import { isWebSerialSupported } from '../hardware/Esp32HardwareBridge';
import {
  remoteControllerBridge,
  type RemoteBridgeStatus,
} from '../hardware/RemoteControllerBridge';
import { getSceneManager } from '../scene/sceneBridge';
import { useAppStore } from '../state/useAppStore';
import type { TransformMode } from '../core/types';
import {
  IconCpu,
  IconCursor,
  IconFolder,
  IconMove,
  IconPanelBottom,
  IconPlus,
  IconRotate,
  IconSave,
  IconSidebarLeft,
  IconSidebarRight,
  IconSmartphone,
  IconTarget,
} from './Icons';

interface ToolbarProps {
  explorerOpen: boolean;
  inspectorOpen: boolean;
  motionOpen: boolean;
  onToggleExplorer: () => void;
  onToggleInspector: () => void;
  onToggleMotion: () => void;
}

const TRANSFORM_MODES: Array<{
  id: TransformMode;
  label: string;
  title: string;
  icon: typeof IconCursor;
}> = [
  { id: 'select', label: 'Select', title: 'Select (Q)', icon: IconCursor },
  { id: 'translate', label: 'Move', title: 'Move (W)', icon: IconMove },
  { id: 'rotate', label: 'Rotate', title: 'Rotate (E)', icon: IconRotate },
];

export function Toolbar({
  explorerOpen,
  inspectorOpen,
  motionOpen,
  onToggleExplorer,
  onToggleInspector,
  onToggleMotion,
}: ToolbarProps) {
  const transformMode = useAppStore((s) => s.transformMode);
  const transformSpace = useAppStore((s) => s.transformSpace);
  const cadStatus = useAppStore((s) => s.cadStatus);
  const manifest = useAppStore((s) => s.manifest);
  const isDirty = useAppStore((s) => s.isDirty);
  const rootIds = useAppStore((s) => s.rootComponentIds);
  const ikEnabled = useAppStore((s) => s.ikEnabled);
  const hardwareState = useAppStore((s) => s.hardwareState);

  const setIkEnabled = useAppStore((s) => s.setIkEnabled);
  const setTransformMode = useAppStore((s) => s.setTransformMode);
  const setTransformSpace = useAppStore((s) => s.setTransformSpace);
  const saveCurrentConfig = useAppStore((s) => s.saveCurrentConfig);
  const setConfigDialogOpen = useAppStore((s) => s.setConfigDialogOpen);
  const setHardwarePanelOpen = useAppStore((s) => s.setHardwarePanelOpen);
  const addExtraComponent = useAppStore((s) => s.addExtraComponent);
  const setStatusMessage = useAppStore((s) => s.setStatusMessage);

  const importInputRef = useRef<HTMLInputElement | null>(null);
  const remoteRef = useRef<HTMLDivElement | null>(null);
  const [remoteOpen, setRemoteOpen] = useState(false);
  const [remoteStatus, setRemoteStatus] = useState<RemoteBridgeStatus>(() =>
    remoteControllerBridge.getStatus(),
  );

  useEffect(() => {
    return remoteControllerBridge.onStatusChange(setRemoteStatus);
  }, []);

  useEffect(() => {
    if (!remoteOpen) return;
    const onPointerDown = (e: MouseEvent) => {
      if (remoteRef.current && !remoteRef.current.contains(e.target as Node)) {
        setRemoteOpen(false);
      }
    };
    window.addEventListener('mousedown', onPointerDown);
    return () => window.removeEventListener('mousedown', onPointerDown);
  }, [remoteOpen]);

  const remoteConnectedCount =
    remoteStatus.controllerCount + (remoteStatus.btSerialConnected ? 1 : 0);
  const serialSupported = isWebSerialSupported();

  const handleImportGlb = async (file: File) => {
    try {
      const { sceneRoot, displayName } = await parseExtraGlbFile(file);
      const slug =
        displayName
          .toLowerCase()
          .replace(/[^a-z0-9]+/g, '_')
          .replace(/^_+|_+$/g, '') || 'extra';
      const nodeId = `extra/${slug}_${Date.now().toString(36)}`;
      const parentId = rootIds[0] ?? null;
      getSceneManager()?.mountExtraComponent(nodeId, parentId, sceneRoot);
      addExtraComponent(nodeId, displayName, parentId, file.name);
    } catch (err) {
      setStatusMessage(err instanceof Error ? err.message : String(err));
    }
  };

  let statusDotClass = 'status-dot';
  let statusText = 'Initializing';
  if (cadStatus === 'loading') {
    statusText = 'Loading CAD';
  } else if (cadStatus === 'loaded' && manifest) {
    const partCount =
      manifest.partInstanceCount ?? manifest.nodes.filter((n) => n.partFile !== null).length;
    if (isDirty) {
      statusDotClass = 'status-dot dot-warn';
      statusText = `${manifest.revision} · ${partCount} parts · Unsaved`;
    } else {
      statusDotClass = 'status-dot dot-ok';
      statusText = `${manifest.revision} · ${partCount} parts`;
    }
  } else if (cadStatus === 'error') {
    statusDotClass = 'status-dot dot-error';
    statusText = 'CAD Error';
  }

  return (
    <header className="toolbar">
      <div className="toolbar-left">
        <div className="toolbar-brand">
          <img
            src="/logo.png"
            alt="4-DOF Digital Twin logo"
            className="toolbar-logo"
            width={22}
            height={22}
          />
          <span className="toolbar-title">4-DOF Digital Twin</span>
          <span className="toolbar-divider" aria-hidden="true" />
          <span className="toolbar-meta" title={statusText}>
            <span className={statusDotClass} />
            <span className="toolbar-meta-text">{statusText}</span>
          </span>
        </div>

        <span className="toolbar-divider" aria-hidden="true" />

        <div className="seg-group" role="group" aria-label="Workspace panels">
          <button
            type="button"
            className={explorerOpen ? 'active' : ''}
            onClick={onToggleExplorer}
            title="Toggle Assembly Explorer ([)"
            aria-label="Toggle Assembly Explorer"
            aria-pressed={explorerOpen}
          >
            <IconSidebarLeft size={13} />
          </button>
          <button
            type="button"
            className={motionOpen ? 'active' : ''}
            onClick={onToggleMotion}
            title="Toggle Motion Control (M)"
            aria-label="Toggle Motion Control"
            aria-pressed={motionOpen}
          >
            <IconPanelBottom size={13} />
          </button>
          <button
            type="button"
            className={inspectorOpen ? 'active' : ''}
            onClick={onToggleInspector}
            title="Toggle Inspector (])"
            aria-label="Toggle Inspector"
            aria-pressed={inspectorOpen}
          >
            <IconSidebarRight size={13} />
          </button>
        </div>
      </div>

      <div className="toolbar-center">
        <div className="seg-group" role="group" aria-label="Transform tools">
          {TRANSFORM_MODES.map((m) => {
            const Icon = m.icon;
            return (
              <button
                key={m.id}
                type="button"
                title={m.title}
                className={transformMode === m.id && !ikEnabled ? 'active' : ''}
                onClick={() => setTransformMode(m.id)}
              >
                <Icon size={13} />
                <span className="tb-label">{m.label}</span>
              </button>
            );
          })}
        </div>

        <div className="seg-group" role="group" aria-label="Coordinate space">
          <button
            type="button"
            title="Local space (X)"
            className={transformSpace === 'local' ? 'active' : ''}
            onClick={() => setTransformSpace('local')}
          >
            Local
          </button>
          <button
            type="button"
            title="World space (X)"
            className={transformSpace === 'world' ? 'active' : ''}
            onClick={() => setTransformSpace('world')}
          >
            World
          </button>
        </div>

        <button
          type="button"
          disabled={cadStatus !== 'loaded'}
          className={`tb-btn${ikEnabled ? ' active' : ''}`}
          onClick={() => setIkEnabled(!ikEnabled)}
          title="Inverse Kinematics target gizmo (I)"
          aria-pressed={ikEnabled}
        >
          <IconTarget size={13} />
          <span>IK</span>
        </button>
      </div>

      <div className="toolbar-right">
        <div className="seg-group" role="group" aria-label="File and configuration actions">
          <button
            type="button"
            disabled={cadStatus !== 'loaded'}
            onClick={() => importInputRef.current?.click()}
            title="Import extra GLB/glTF component"
          >
            <IconPlus size={13} />
            <span className="tb-label">GLB</span>
          </button>
          <button
            type="button"
            disabled={cadStatus !== 'loaded'}
            className={isDirty ? 'active' : ''}
            onClick={() => saveCurrentConfig()}
            title="Save current configuration"
          >
            <IconSave size={13} />
            <span className="tb-label">Save</span>
            {isDirty && <span className="inline-dot dot-warn" aria-hidden="true" />}
          </button>
          <button
            type="button"
            disabled={cadStatus !== 'loaded'}
            onClick={() => setConfigDialogOpen(true)}
            title="Open Configuration Manager"
          >
            <IconFolder size={13} />
            <span className="tb-label">Configs</span>
          </button>
        </div>

        <div className="remote-anchor" ref={remoteRef}>
          <button
            type="button"
            className={`tb-btn${remoteConnectedCount > 0 ? ' active' : ''}`}
            onClick={() => setRemoteOpen((v) => !v)}
            title="Android Remote Controller (Wi-Fi / Bluetooth SPP)"
            aria-expanded={remoteOpen}
          >
            <span
              className={`hw-dot ${
                remoteConnectedCount > 0
                  ? 'hw-dot-connected'
                  : remoteStatus.wsConnected
                    ? 'hw-dot-connecting'
                    : 'hw-dot-disconnected'
              }`}
            />
            <IconSmartphone size={13} />
            <span className="tb-label">
              {remoteConnectedCount > 0 ? `Remote · ${remoteConnectedCount}` : 'Remote'}
            </span>
          </button>

          {remoteOpen && (
            <div className="remote-popover" role="dialog" aria-label="Android Remote Bridge">
              <div className="remote-popover-title">
                <span>Android Remote Bridge</span>
                <span className={remoteConnectedCount > 0 ? 'hw-ok' : 'remote-muted'}>
                  {remoteConnectedCount > 0
                    ? `${remoteConnectedCount} linked`
                    : remoteStatus.wsConnected
                      ? 'Listening'
                      : 'Offline'}
                </span>
              </div>
              <div className="remote-section">
                <div className="remote-label">Wi-Fi WebSocket (Digital Twin)</div>
                {remoteStatus.lanHosts.length > 0 ? (
                  remoteStatus.lanHosts.map((ip) => (
                    <div key={ip} className="remote-addr">
                      {ip}:{remoteStatus.port}
                    </div>
                  ))
                ) : (
                  <div className="remote-addr">localhost:{remoteStatus.port}</div>
                )}
              </div>
              <div className="remote-section">
                <div className="remote-label">Bluetooth SPP (PC COM Port)</div>
                <button
                  type="button"
                  className={`remote-action-btn${remoteStatus.btSerialConnected ? ' active' : ''}`}
                  disabled={!serialSupported}
                  onClick={() => {
                    if (remoteStatus.btSerialConnected) {
                      void remoteControllerBridge.disconnectBluetoothSerial();
                    } else {
                      void remoteControllerBridge.connectBluetoothSerial();
                    }
                  }}
                >
                  {!serialSupported
                    ? 'Web Serial unavailable'
                    : remoteStatus.btSerialConnected
                      ? 'Disconnect Bluetooth COM'
                      : 'Connect Bluetooth COM'}
                </button>
              </div>
              {remoteStatus.error && (
                <div className="remote-error">{remoteStatus.error}</div>
              )}
            </div>
          )}
        </div>

        <button
          type="button"
          className={`tb-btn${hardwareState === 'connected' ? ' active' : ''}`}
          onClick={() => setHardwarePanelOpen(true)}
          title="ESP32-C6 USB Serial / Wi-Fi HTTP Telemetry"
        >
          <span className={`hw-dot hw-dot-${hardwareState}`} />
          <IconCpu size={13} />
          <span className="tb-label">Hardware</span>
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
    </header>
  );
}
