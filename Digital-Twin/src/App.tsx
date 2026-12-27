import { useEffect } from 'react';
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

export function App() {
  useEffect(() => {
    const onKeyDown = (e: KeyboardEvent) => {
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

    return () => {
      window.removeEventListener('keydown', onKeyDown);
      unsubState();
      unsubTelemetry();
      void esp32Bridge.disconnect();
    };
  }, []);

  return (
    <div className="app-shell">
      <Toolbar />
      <div className="workspace-row">
        <AssemblyExplorer />
        <Viewport3D />
        <PropertiesPanel />
      </div>
      <MotionPanel />
      <ConfigDialog />
      <JointEditorDialog />
      <HardwarePanel />
    </div>
  );
}
