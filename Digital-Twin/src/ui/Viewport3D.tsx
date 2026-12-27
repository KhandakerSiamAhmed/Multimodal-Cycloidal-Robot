import { useEffect, useMemo, useRef } from 'react';
import { loadCadAsset, loadCadCatalog } from '../cad/CadImportManager';
import {
  createConfiguration,
  loadAutosave,
  saveAutosave,
} from '../core/config/ConfigurationManager';
import { computeForwardKinematics, JOINT_ORDER } from '../core/kinematics/KinematicsEngine';
import { registerSceneManager } from '../scene/sceneBridge';
import { SceneManager } from '../scene/SceneManager';
import { useAppStore } from '../state/useAppStore';

export function Viewport3D() {
  const containerRef = useRef<HTMLDivElement | null>(null);
  const managerRef = useRef<SceneManager | null>(null);

  const cameraMode = useAppStore((s) => s.cameraMode);
  const showGrid = useAppStore((s) => s.showGrid);
  const showAxes = useAppStore((s) => s.showAxes);
  const showJointAxes = useAppStore((s) => s.showJointAxes);
  const transformMode = useAppStore((s) => s.transformMode);
  const transformSpace = useAppStore((s) => s.transformSpace);
  const viewRequest = useAppStore((s) => s.viewRequest);
  const selectedComponentId = useAppStore((s) => s.selectedComponentId);
  const components = useAppStore((s) => s.components);
  const joints = useAppStore((s) => s.joints);
  const transmissions = useAppStore((s) => s.transmissions);
  const runningJoints = useAppStore((s) => s.runningJoints);
  const cadStatus = useAppStore((s) => s.cadStatus);
  const cadError = useAppStore((s) => s.cadError);
  const activeAssetUrl = useAppStore((s) => s.activeAssetUrl);
  const reloadNonce = useAppStore((s) => s.reloadNonce);
  const statusMessage = useAppStore((s) => s.statusMessage);

  const selectComponent = useAppStore((s) => s.selectComponent);
  const setCadLoading = useAppStore((s) => s.setCadLoading);
  const setCadLoaded = useAppStore((s) => s.setCadLoaded);
  const setCadError = useAppStore((s) => s.setCadError);
  const setCatalog = useAppStore((s) => s.setCatalog);
  const triggerCadReload = useAppStore((s) => s.triggerCadReload);
  const setStatusMessage = useAppStore((s) => s.setStatusMessage);

  useEffect(() => {
    const el = containerRef.current;
    if (!el) return;
    const manager = new SceneManager(el);
    managerRef.current = manager;
    registerSceneManager(manager);

    manager.setOnSelect((id) => useAppStore.getState().selectComponent(id));
    manager.setTransformCallbacks({
      onLive: (nodeId, transform) => {
        useAppStore.getState().setComponentLocalTransform(nodeId, transform, true);
      },
      onCommit: (nodeId, transform) => {
        useAppStore.getState().setComponentLocalTransform(nodeId, transform, true);
      },
    });

    const current = useAppStore.getState();
    manager.setCameraMode(current.cameraMode);
    manager.setGridVisible(current.showGrid);
    manager.setAxesVisible(current.showAxes);

    return () => {
      registerSceneManager(null);
      manager.dispose();
      managerRef.current = null;
    };
  }, []);

  // Fetch available CAD assets/revisions catalog once on mount
  useEffect(() => {
    let cancelled = false;
    void loadCadCatalog().then((cat) => {
      if (!cancelled) setCatalog(cat);
    });
    return () => {
      cancelled = true;
    };
  }, [setCatalog]);

  // Load active CAD asset revision and preserve/check working config on switch
  useEffect(() => {
    const manager = managerRef.current;
    if (!manager) return;
    let cancelled = false;

    const prevState = useAppStore.getState();
    const previousConfig =
      prevState.manifest !== null
        ? createConfiguration({
            id: prevState.activeConfigId ?? 'session_before_switch',
            name: prevState.activeConfigName,
            manifest: prevState.manifest,
            placements: prevState.components,
            relationships: prevState.relationships,
            joints: prevState.joints,
            transmissions: prevState.transmissions,
          })
        : null;

    setCadLoading();
    loadCadAsset(activeAssetUrl)
      .then((asset) => {
        if (cancelled) return;
        manager.mountAssembly(asset.sceneRoot, asset.nodeMap);
        setCadLoaded(asset.manifest, asset.placements, asset.rootIds, asset.childrenByParent);

        if (previousConfig) {
          const res = useAppStore.getState().requestApplyConfig(previousConfig);
          if (res.applied && res.duplicatesToMount && res.duplicatesToMount.length > 0) {
            const roots = res.duplicatesToMount.filter((d) => d.rootOfDuplicate);
            for (const r of roots) {
              const idMap: Record<string, string> = {};
              for (const d of res.duplicatesToMount) idMap[d.sourceId] = d.newId;
              manager.cloneSubtree(r.sourceId, idMap);
            }
          }
          useAppStore.getState().applyDefaultRevAJointsIfUnconfigured();
          return;
        }

        const autosaved = loadAutosave();
        if (autosaved) {
          const res = useAppStore.getState().requestApplyConfig(autosaved);
          if (res.applied && res.duplicatesToMount && res.duplicatesToMount.length > 0) {
            const roots = res.duplicatesToMount.filter((d) => d.rootOfDuplicate);
            for (const r of roots) {
              const idMap: Record<string, string> = {};
              for (const d of res.duplicatesToMount) {
                idMap[d.sourceId] = d.newId;
              }
              manager.cloneSubtree(r.sourceId, idMap);
            }
          }
          useAppStore.getState().applyDefaultRevAJointsIfUnconfigured();
        } else {
          useAppStore.getState().applyDefaultRevAJointsIfUnconfigured();
          selectComponent(null);
        }
      })
      .catch((err) => {
        if (cancelled) return;
        setCadError(err instanceof Error ? err.message : String(err));
      });

    return () => {
      cancelled = true;
    };
  }, [activeAssetUrl, reloadNonce, selectComponent, setCadError, setCadLoaded, setCadLoading]);

  // Debounced autosave to localStorage whenever working state changes
  useEffect(() => {
    let timer: number | null = null;
    const unsub = useAppStore.subscribe((state, prev) => {
      if (state.cadStatus !== 'loaded' || !state.manifest) return;
      if (
        state.components === prev.components &&
        state.relationships === prev.relationships &&
        state.joints === prev.joints &&
        state.transmissions === prev.transmissions
      ) {
        return;
      }
      if (timer !== null) window.clearTimeout(timer);
      timer = window.setTimeout(() => {
        const latest = useAppStore.getState();
        if (latest.cadStatus !== 'loaded' || !latest.manifest) return;
        const cfg = createConfiguration({
          id: latest.activeConfigId ?? 'autosave',
          name: latest.activeConfigName,
          manifest: latest.manifest,
          placements: latest.components,
          relationships: latest.relationships,
          joints: latest.joints,
          transmissions: latest.transmissions,
        });
        saveAutosave(cfg);
      }, 300);
    });

    return () => {
      unsub();
      if (timer !== null) window.clearTimeout(timer);
    };
  }, []);

  // Auto-dismiss status toast after 4s
  useEffect(() => {
    if (!statusMessage) return;
    const t = window.setTimeout(() => setStatusMessage(null), 4000);
    return () => window.clearTimeout(t);
  }, [statusMessage, setStatusMessage]);

  useEffect(() => {
    managerRef.current?.setCameraMode(cameraMode);
  }, [cameraMode]);

  useEffect(() => {
    managerRef.current?.setGridVisible(showGrid);
  }, [showGrid]);

  useEffect(() => {
    managerRef.current?.setAxesVisible(showAxes);
  }, [showAxes]);

  useEffect(() => {
    if (!viewRequest) return;
    managerRef.current?.applyViewPreset(viewRequest.preset);
  }, [viewRequest]);

  // Compute Layer 4 forward kinematics without mutating Layer 2 placements
  const fk = useMemo(
    () => computeForwardKinematics(components, joints, transmissions),
    [components, joints, transmissions],
  );

  // Motor simulation RAF loop (runs ONLY while at least one motor is active)
  const anyMotorRunning = JOINT_ORDER.some((jid) => runningJoints[jid]);
  useEffect(() => {
    if (!anyMotorRunning) return;
    let rafId = 0;
    let lastTime = performance.now();
    const tick = (now: number) => {
      const dtSec = Math.min((now - lastTime) / 1000, 0.05);
      lastTime = now;
      useAppStore.getState().stepSimulation(dtSec);
      rafId = requestAnimationFrame(tick);
    };
    rafId = requestAnimationFrame(tick);
    return () => cancelAnimationFrame(rafId);
  }, [anyMotorRunning]);

  useEffect(() => {
    if (cadStatus !== 'loaded') return;
    managerRef.current?.syncFromPlacements(components, fk.effectiveLocalTransforms);
    managerRef.current?.setJointAxes(fk.jointWorldAxes, showJointAxes);
  }, [cadStatus, components, fk, showJointAxes]);

  useEffect(() => {
    managerRef.current?.setSelected(selectedComponentId);
    const comp = selectedComponentId ? components[selectedComponentId] : undefined;
    const canEdit = Boolean(comp && !comp.locked && comp.visible);
    managerRef.current?.setTransformGizmo(
      transformMode,
      transformSpace,
      selectedComponentId,
      canEdit,
    );
  }, [selectedComponentId, transformMode, transformSpace, components]);

  return (
    <main className="viewport">
      <div ref={containerRef} className="viewport-canvas" />
      {cadStatus === 'error' && cadError && (
        <div className="viewport-error" role="alert">
          <div className="error-title">Failed to load CAD assembly</div>
          <div className="error-message">{cadError}</div>
          <button type="button" className="btn-retry" onClick={triggerCadReload}>
            Retry
          </button>
        </div>
      )}
      {statusMessage && (
        <div className="viewport-toast" role="status">
          {statusMessage}
        </div>
      )}
      <div className="viewport-overlay">
        <span>World: Z-up (Red +X · Green +Y · Blue +Z)</span>
        <span className="overlay-sep">|</span>
        <span>Grid: 50 mm</span>
        <span className="overlay-sep">|</span>
        <span>Keys: Q/W/E · X space</span>
      </div>
    </main>
  );
}
