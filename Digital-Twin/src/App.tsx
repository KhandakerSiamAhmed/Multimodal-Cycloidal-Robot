import { useEffect, useState } from 'react';
import { useAppStore } from './state/useAppStore';
import { Toolbar } from './ui/Toolbar';
import { AssemblyExplorer } from './ui/AssemblyExplorer';
import { Viewport3D } from './ui/Viewport3D';
import { PropertiesPanel } from './ui/PropertiesPanel';
import { MotionPanel } from './ui/MotionPanel';
import { ConfigDialog } from './ui/ConfigDialog';
import { JointEditorDialog } from './ui/JointEditorDialog';
import { HardwarePanel } from './ui/HardwarePanel';
import { esp32Bridge } from './hardware/Esp32HardwareBridge';
import { remoteControllerBridge } from './hardware/RemoteControllerBridge';

export function App() {
  const [explorerOpen, setExplorerOpen] = useState(true);
  const [inspectorOpen, setInspectorOpen] = useState(false);
  const [motionOpen, setMotionOpen] = useState(true);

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
        {explorerOpen && <AssemblyExplorer onClose={() => setExplorerOpen(false)} />}
        <Viewport3D />
        {inspectorOpen && <PropertiesPanel onClose={() => setInspectorOpen(false)} />}
      </div>
      {motionOpen && <MotionPanel onClose={() => setMotionOpen(false)} />}
      <ConfigDialog />
      <JointEditorDialog />
      <HardwarePanel />
    </div>
  );
}
