import { useEffect, useMemo, useRef, useState } from 'react';
import { useAppStore } from './state/useAppStore';
import { Toolbar } from './ui/Toolbar';
import { AssemblyExplorer } from './ui/AssemblyExplorer';
import { Viewport3D } from './ui/Viewport3D';
import { PropertiesPanel } from './ui/PropertiesPanel';
import { MotionPanel } from './ui/MotionPanel';
import { ResizeHandle } from './ui/ResizeHandle';
import {
  clampExplorerWidth,
  clampInspectorWidth,
  clampMotionHeight,
  clampPanelLayoutForViewport,
  DEFAULT_EXPLORER_WIDTH,
  DEFAULT_INSPECTOR_WIDTH,
  loadPanelLayout,
  savePanelLayout,
  type PanelLayoutSizes,
} from './ui/panelLayout';
import { ConfigDialog } from './ui/ConfigDialog';
import { JointEditorDialog } from './ui/JointEditorDialog';
import { HardwarePanel } from './ui/HardwarePanel';
import { esp32Bridge } from './hardware/Esp32HardwareBridge';
import { remoteControllerBridge } from './hardware/RemoteControllerBridge';

export function App() {
  const [explorerOpen, setExplorerOpen] = useState(true);
  const [inspectorOpen, setInspectorOpen] = useState(false);
  const [motionOpen, setMotionOpen] = useState(true);

  const [panelLayout, setPanelLayout] = useState<PanelLayoutSizes>(() => loadPanelLayout());
  const panelLayoutRef = useRef<PanelLayoutSizes>(panelLayout);
  panelLayoutRef.current = panelLayout;

  const [viewportSize, setViewportSize] = useState(() => ({
    width: window.innerWidth,
    height: window.innerHeight,
  }));
  const motionPanelRef = useRef<HTMLElement | null>(null);

  const effectiveLayout = useMemo(
    () =>
      clampPanelLayoutForViewport(panelLayout, {
        width: viewportSize.width,
        height: viewportSize.height,
        explorerOpen,
        inspectorOpen,
      }),
    [panelLayout, viewportSize.width, viewportSize.height, explorerOpen, inspectorOpen],
  );
  const effectiveLayoutRef = useRef<PanelLayoutSizes>(effectiveLayout);
  effectiveLayoutRef.current = effectiveLayout;

  const commitPanelLayout = (updater: (prev: PanelLayoutSizes) => PanelLayoutSizes) => {
    const next = updater(panelLayoutRef.current);
    panelLayoutRef.current = next;
    setPanelLayout(next);
    savePanelLayout(next);
  };

  useEffect(() => {
    const onResize = () => {
      setViewportSize({ width: window.innerWidth, height: window.innerHeight });
    };
    window.addEventListener('resize', onResize);
    return () => window.removeEventListener('resize', onResize);
  }, []);

  const selectedComponentId = useAppStore((s) => s.selectedComponentId);

  // Auto-open Inspector when a component is selected
  useEffect(() => {
    if (selectedComponentId !== null) {
      setInspectorOpen(true);
    }
  }, [selectedComponentId]);

  useEffect(() => {
    const onKeyDown = (e: KeyboardEvent) => {
      if (e.ctrlKey || e.metaKey || e.altKey) return;
      const target = e.target as HTMLElement | null;
      if (
        target &&
        (target.tagName === 'INPUT' ||
          target.tagName === 'TEXTAREA' ||
          target.tagName === 'SELECT' ||
          target.isContentEditable)
      ) {
        return;
      }
      const key = e.key.toLowerCase();
      const store = useAppStore.getState();
      if (key === 'q') store.setTransformMode('select');
      else if (key === 'w') store.setTransformMode('translate');
      else if (key === 'e') store.setTransformMode('rotate');
      else if (key === 'x') {
        store.setTransformSpace(store.transformSpace === 'local' ? 'world' : 'local');
      } else if (key === '[') {
        setExplorerOpen((v) => !v);
      } else if (key === ']') {
        setInspectorOpen((v) => !v);
      } else if (key === 'm') {
        setMotionOpen((v) => !v);
      } else if (key === 'i') {
        if (store.cadStatus === 'loaded') {
          store.setIkEnabled(!store.ikEnabled);
        }
      } else if (key === 'f') {
        store.requestView('fit');
      } else if (key === 'escape') {
        store.selectComponent(null);
      }
    };
    window.addEventListener('keydown', onKeyDown);

    // Wire ESP32-C6 hardware telemetry listeners (stays offline unless user connects)
    let sampleCount = 0;
    let lastHzTs = performance.now();
    const unsubState = esp32Bridge.onStateChange((state, err) => {
      useAppStore.getState().setHardwareState(state, err ?? null);
      if (state === 'disconnected' || state === 'error') {
        useAppStore.getState().setHardwareHz(0);
      }
    });
    const unsubTelemetry = esp32Bridge.onTelemetry((pkt) => {
      useAppStore.getState().applyHardwareTelemetry(pkt);
      sampleCount++;
      const now = performance.now();
      if (now - lastHzTs >= 1000) {
        useAppStore.getState().setHardwareHz(sampleCount);
        sampleCount = 0;
        lastHzTs = now;
      }
    });

    remoteControllerBridge.start();
    void useAppStore.getState().hydrateAngleLimitSlotsFromDisk();

    return () => {
      window.removeEventListener('keydown', onKeyDown);
      unsubState();
      unsubTelemetry();
      remoteControllerBridge.stop();
      void esp32Bridge.disconnect();
    };
  }, []);

  return (
    <div className="app-shell">
      <Toolbar
        explorerOpen={explorerOpen}
        inspectorOpen={inspectorOpen}
        motionOpen={motionOpen}
        onToggleExplorer={() => setExplorerOpen((v) => !v)}
        onToggleInspector={() => setInspectorOpen((v) => !v)}
        onToggleMotion={() => setMotionOpen((v) => !v)}
      />
      <div className="workspace-row">
        {explorerOpen && (
          <AssemblyExplorer
            widthPx={effectiveLayout.explorerWidth}
            onClose={() => setExplorerOpen(false)}
          />
        )}
        {explorerOpen && (
          <ResizeHandle
            orientation="vertical"
            edge="left-panel"
            ariaLabel="Resize Assembly panel"
            title="Drag to resize Assembly panel · Double-click to reset"
            onDragStart={() => effectiveLayoutRef.current.explorerWidth}
            onDragDelta={(startSize, deltaPx) => {
              const nextWidth = clampExplorerWidth(
                startSize + deltaPx,
                window.innerWidth,
                inspectorOpen,
                effectiveLayoutRef.current.inspectorWidth,
              );
              setPanelLayout((prev) => {
                if (prev.explorerWidth === nextWidth) return prev;
                const next = { ...prev, explorerWidth: nextWidth };
                panelLayoutRef.current = next;
                return next;
              });
            }}
            onDragEnd={() => savePanelLayout(panelLayoutRef.current)}
            onReset={() =>
              commitPanelLayout((prev) => ({
                ...prev,
                explorerWidth: DEFAULT_EXPLORER_WIDTH,
              }))
            }
            onStep={(stepPx) =>
              commitPanelLayout((prev) => ({
                ...prev,
                explorerWidth: clampExplorerWidth(
                  effectiveLayoutRef.current.explorerWidth + stepPx,
                  window.innerWidth,
                  inspectorOpen,
                  effectiveLayoutRef.current.inspectorWidth,
                ),
              }))
            }
          />
        )}
        <Viewport3D />
        {inspectorOpen && (
          <ResizeHandle
            orientation="vertical"
            edge="right-panel"
            ariaLabel="Resize Inspector panel"
            title="Drag to resize Inspector panel · Double-click to reset"
            onDragStart={() => effectiveLayoutRef.current.inspectorWidth}
            onDragDelta={(startSize, deltaPx) => {
              const nextWidth = clampInspectorWidth(
                startSize - deltaPx,
                window.innerWidth,
                explorerOpen,
                effectiveLayoutRef.current.explorerWidth,
              );
              setPanelLayout((prev) => {
                if (prev.inspectorWidth === nextWidth) return prev;
                const next = { ...prev, inspectorWidth: nextWidth };
                panelLayoutRef.current = next;
                return next;
              });
            }}
            onDragEnd={() => savePanelLayout(panelLayoutRef.current)}
            onReset={() =>
              commitPanelLayout((prev) => ({
                ...prev,
                inspectorWidth: DEFAULT_INSPECTOR_WIDTH,
              }))
            }
            onStep={(stepPx) =>
              commitPanelLayout((prev) => ({
                ...prev,
                inspectorWidth: clampInspectorWidth(
                  effectiveLayoutRef.current.inspectorWidth - stepPx,
                  window.innerWidth,
                  explorerOpen,
                  effectiveLayoutRef.current.explorerWidth,
                ),
              }))
            }
          />
        )}
        {inspectorOpen && (
          <PropertiesPanel
            widthPx={effectiveLayout.inspectorWidth}
            onClose={() => setInspectorOpen(false)}
          />
        )}
      </div>
      {motionOpen && (
        <ResizeHandle
          orientation="horizontal"
          edge="bottom-panel"
          ariaLabel="Resize Motion Control panel"
          title="Drag to resize Motion Control panel · Double-click to reset"
          onDragStart={() =>
            motionPanelRef.current?.getBoundingClientRect().height ?? 176
          }
          onDragDelta={(startSize, deltaPx) => {
            const nextHeight = clampMotionHeight(
              startSize - deltaPx,
              window.innerHeight,
            );
            setPanelLayout((prev) => {
              if (prev.motionHeight === nextHeight) return prev;
              const next = { ...prev, motionHeight: nextHeight };
              panelLayoutRef.current = next;
              return next;
            });
          }}
          onDragEnd={() => savePanelLayout(panelLayoutRef.current)}
          onReset={() =>
            commitPanelLayout((prev) => ({
              ...prev,
              motionHeight: null,
            }))
          }
          onStep={(stepPx) =>
            commitPanelLayout((prev) => {
              const currentHeight =
                motionPanelRef.current?.getBoundingClientRect().height ??
                effectiveLayoutRef.current.motionHeight ??
                176;
              return {
                ...prev,
                motionHeight: clampMotionHeight(
                  currentHeight - stepPx,
                  window.innerHeight,
                ),
              };
            })
          }
        />
      )}
      {motionOpen && (
        <MotionPanel
          panelRef={motionPanelRef}
          heightPx={effectiveLayout.motionHeight}
          onClose={() => setMotionOpen(false)}
        />
      )}
      <ConfigDialog />
      <JointEditorDialog />
      <HardwarePanel />
    </div>
  );
}
