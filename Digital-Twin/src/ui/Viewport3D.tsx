import { useEffect, useMemo, useRef } from 'react';
import { loadCadAsset, loadCadCatalog } from '../cad/CadImportManager';
import {
  createConfiguration,
  loadAutosave,
  saveAutosave,
  savePickPlaceSession,
} from '../core/config/ConfigurationManager';
import {
  computeEndEffectorWorldPose,
  computeForwardKinematics,
  JOINT_ORDER,
} from '../core/kinematics/KinematicsEngine';
import { applyJointAngleLimitPreview } from '../core/trajectory/PickPlacePlanner';
import {
  assessArmClearanceAgainstObstaclesFromFk,
  extractArmCylinders,
} from '../core/trajectory/ObstacleAvoidance';
import { registerSceneManager } from '../scene/sceneBridge';
import { SceneManager } from '../scene/SceneManager';
import { useAppStore } from '../state/useAppStore';
import type { ViewPreset } from '../core/types';
import { IconAxes, IconClose, IconCompass, IconFit, IconGrid } from './Icons';

const VIEW_PRESETS: Array<{ id: ViewPreset; label: string; title: string }> = [
  { id: 'iso', label: 'Iso', title: 'Isometric view' },
  { id: 'top', label: 'Top', title: 'Top view (XY)' },
  { id: 'front', label: 'Front', title: 'Front view' },
  { id: 'right', label: 'Right', title: 'Right view' },
];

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
  const motionTab = useAppStore((s) => s.motionTab);
  const ikEnabled = useAppStore((s) => s.ikEnabled);
  const ikEndEffector = useAppStore((s) => s.ikEndEffector);
  const ikTargetWorld = useAppStore((s) => s.ikTargetWorld);
  const ikLastResult = useAppStore((s) => s.ikLastResult);
  const ikWarning = useAppStore((s) => s.ikWarning);
  const ikTrajectory = useAppStore((s) => s.ikTrajectory);
  const pickPointWorld = useAppStore((s) => s.pickPointWorld);
  const placePointWorld = useAppStore((s) => s.placePointWorld);
  const pickPlaceGizmoTarget = useAppStore((s) => s.pickPlaceGizmoTarget);
  const pickPlacePlan = useAppStore((s) => s.pickPlacePlan);
  const pickPlacePlaying = useAppStore((s) => s.pickPlacePlaying);
  const pickPlaceTimeSec = useAppStore((s) => s.pickPlaceTimeSec);
  const pickPlaceLimitPreview = useAppStore((s) => s.pickPlaceLimitPreview);
  const pickPlaceObstacles = useAppStore((s) => s.pickPlaceObstacles);
  const selectedObstacleId = useAppStore((s) => s.selectedObstacleId);
  const linkCylinderRadiusM = useAppStore((s) => s.linkCylinderRadiusM);
  const showLinkCylinders = useAppStore((s) => s.showLinkCylinders);
  const floorSurfaceZM = useAppStore((s) => s.floorSurfaceZM);
  const cadStatus = useAppStore((s) => s.cadStatus);
  const cadError = useAppStore((s) => s.cadError);
  const activeAssetUrl = useAppStore((s) => s.activeAssetUrl);
  const reloadNonce = useAppStore((s) => s.reloadNonce);
  const statusMessage = useAppStore((s) => s.statusMessage);

  const selectComponent = useAppStore((s) => s.selectComponent);
  const setCameraMode = useAppStore((s) => s.setCameraMode);
  const toggleGrid = useAppStore((s) => s.toggleGrid);
  const toggleAxes = useAppStore((s) => s.toggleAxes);
  const toggleJointAxes = useAppStore((s) => s.toggleJointAxes);
  const requestView = useAppStore((s) => s.requestView);
  const setCadLoading = useAppStore((s) => s.setCadLoading);
  const setCadLoaded = useAppStore((s) => s.setCadLoaded);
  const setCadError = useAppStore((s) => s.setCadError);
  const setCatalog = useAppStore((s) => s.setCatalog);
  const triggerCadReload = useAppStore((s) => s.triggerCadReload);
  const setStatusMessage = useAppStore((s) => s.setStatusMessage);
  const clearIkWarning = useAppStore((s) => s.clearIkWarning);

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
    manager.setIkCallbacks({
      onTargetDrag: (worldPos) => {
        const s = useAppStore.getState();
        const solveLive = s.motionTab === 'path' ? true : s.ikLiveSolve;
        s.setIkTargetWorld(worldPos, {
          solve: solveLive,
          multiStart: false,
          snapToAchieved: false,
          isLiveDrag: true,
          animate: false,
        });
      },
      onTargetCommit: (worldPos) => {
        const s = useAppStore.getState();
        const solveLive = s.motionTab === 'path' ? true : s.ikLiveSolve;
        const needsSmoothArc = Boolean(s.ikLastResult?.blocked);
        s.setIkTargetWorld(worldPos, {
          solve: solveLive,
          multiStart: false,
          snapToAchieved: true,
          isLiveDrag: !needsSmoothArc,
          animate: needsSmoothArc,
        });
        const after = useAppStore.getState();
        if (after.motionTab === 'path' && after.pickPlacePlan !== null && after.ikTrajectory === null) {
          after.generatePickPlacePath();
        }
      },
    });
    manager.setPickPlaceCallbacks({
      clampPoint: (kind, worldPos) => {
        const s = useAppStore.getState();
        const res =
          kind === 'pick'
            ? s.setPickPointWorld(worldPos, { clampToSafe: true })
            : s.setPlacePointWorld(worldPos, { clampToSafe: true });
        return res.point;
      },
      onPickDrag: () => {
        // Point already clamped and stored by clampPoint
      },
      onPickCommit: (worldPos) => {
        const s = useAppStore.getState();
        s.setPickPointWorld(worldPos, { clampToSafe: true });
        if (s.motionTab === 'path') {
          s.generatePickPlacePath();
        }
      },
      onPlaceDrag: () => {
        // Point already clamped and stored by clampPoint
      },
      onPlaceCommit: (worldPos) => {
        const s = useAppStore.getState();
        s.setPlacePointWorld(worldPos, { clampToSafe: true });
        if (s.motionTab === 'path') {
          s.generatePickPlacePath();
        }
      },
    });

    let obstacleDragTimer: number | null = null;
    const clearObstacleDragTimer = () => {
      if (obstacleDragTimer !== null) {
        window.clearTimeout(obstacleDragTimer);
        obstacleDragTimer = null;
      }
    };
    manager.setObstacleCallbacks({
      onObstacleSelect: (id) => {
        useAppStore.getState().selectObstacle(id);
      },
      onObstacleDrag: (id, patch) => {
        const s = useAppStore.getState();
        if (s.pickPlacePlaying) {
          if (obstacleDragTimer === null) {
            s.updateObstacleCube(id, patch, { regenerate: true });
            obstacleDragTimer = window.setTimeout(() => {
              obstacleDragTimer = null;
            }, 120);
          }
          return;
        }
        s.updateObstacleCube(id, patch, { regenerate: false });
        if (s.motionTab === 'path' && s.pickPlacePlan !== null && obstacleDragTimer === null) {
          obstacleDragTimer = window.setTimeout(() => {
            obstacleDragTimer = null;
            const latest = useAppStore.getState();
            if (latest.motionTab === 'path' && latest.pickPlacePlan !== null) {
              latest.generatePickPlacePath();
            }
          }, 100);
        }
      },
      onObstacleCommit: (id, patch) => {
        clearObstacleDragTimer();
        useAppStore.getState().updateObstacleCube(id, patch, { regenerate: true });
      },
    });

    const current = useAppStore.getState();
    manager.setCameraMode(current.cameraMode);
    manager.setGridVisible(current.showGrid);
    manager.setAxesVisible(current.showAxes);

    return () => {
      clearObstacleDragTimer();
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
        setCadLoaded(
          asset.manifest,
          asset.placements,
          asset.rootIds,
          asset.childrenByParent,
        );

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
          useAppStore.getState().initDefaultIkEndEffector();
          return;
        }

        const autosaved = loadAutosave();
        const matchesLoadedRevision = Boolean(
          autosaved &&
            autosaved.assets.some(
              (a) =>
                a.assetId === asset.manifest.assetId &&
                a.revision === asset.manifest.revision,
            ),
        );
        if (autosaved && matchesLoadedRevision) {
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
          useAppStore.getState().initDefaultIkEndEffector();
        } else {
          useAppStore.getState().applyDefaultRevAJointsIfUnconfigured();
          useAppStore.getState().initDefaultIkEndEffector();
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

  // Debounced autosave + Pick & Place session persistence (flushed on unload)
  useEffect(() => {
    let timer: number | null = null;
    const flushPersistence = () => {
      if (timer !== null) {
        window.clearTimeout(timer);
        timer = null;
      }
      const latest = useAppStore.getState();
      if (latest.cadStatus === 'loaded' && latest.manifest) {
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
      }
      savePickPlaceSession({
        pickPointWorld: latest.pickPointWorld,
        placePointWorld: latest.placePointWorld,
        liftHeightM: latest.pickPlaceLiftHeightM,
        dwellSec: latest.pickPlaceDwellSec,
        speedScale: latest.pickPlaceSpeedScale,
        returnToApproach: latest.pickPlaceReturnToApproach,
        loop: latest.pickPlaceLoop,
        profileType: latest.pickPlaceProfileType,
        motorMaxRpmLimits: latest.motorMaxRpmLimits,
        obstacle: latest.pickPlaceObstacle,
        obstacles: latest.pickPlaceObstacles,
        selectedObstacleId: latest.selectedObstacleId,
        linkCylinderRadiusM: latest.linkCylinderRadiusM,
      });
    };

    const unsub = useAppStore.subscribe((state, prev) => {
      if (state.cadStatus !== 'loaded' || !state.manifest) return;
      const configChanged =
        state.components !== prev.components ||
        state.relationships !== prev.relationships ||
        state.joints !== prev.joints ||
        state.transmissions !== prev.transmissions;
      const sessionChanged =
        state.pickPointWorld !== prev.pickPointWorld ||
        state.placePointWorld !== prev.placePointWorld ||
        state.pickPlaceLiftHeightM !== prev.pickPlaceLiftHeightM ||
        state.pickPlaceDwellSec !== prev.pickPlaceDwellSec ||
        state.pickPlaceSpeedScale !== prev.pickPlaceSpeedScale ||
        state.pickPlaceReturnToApproach !== prev.pickPlaceReturnToApproach ||
        state.pickPlaceLoop !== prev.pickPlaceLoop ||
        state.pickPlaceProfileType !== prev.pickPlaceProfileType ||
        state.motorMaxRpmLimits !== prev.motorMaxRpmLimits ||
        state.pickPlaceObstacle !== prev.pickPlaceObstacle ||
        state.pickPlaceObstacles !== prev.pickPlaceObstacles ||
        state.selectedObstacleId !== prev.selectedObstacleId ||
        state.linkCylinderRadiusM !== prev.linkCylinderRadiusM;
      if (!configChanged && !sessionChanged) {
        return;
      }
      if (timer !== null) window.clearTimeout(timer);
      timer = window.setTimeout(flushPersistence, 300);
    });

    window.addEventListener('beforeunload', flushPersistence);
    window.addEventListener('pagehide', flushPersistence);

    return () => {
      window.removeEventListener('beforeunload', flushPersistence);
      window.removeEventListener('pagehide', flushPersistence);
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
    managerRef.current?.setFloorSurfaceZ(floorSurfaceZM);
  }, [floorSurfaceZM]);

  useEffect(() => {
    if (!viewRequest) return;
    managerRef.current?.applyViewPreset(viewRequest.preset);
  }, [viewRequest]);

  // Apply temporary live angle preview during Pick & Place limit editing without mutating store.joints
  const renderJoints = useMemo(
    () => applyJointAngleLimitPreview(joints, transmissions, pickPlaceLimitPreview),
    [joints, transmissions, pickPlaceLimitPreview],
  );

  // Compute Layer 4 forward kinematics without mutating Layer 2 placements
  const fk = useMemo(
    () => computeForwardKinematics(components, renderJoints, transmissions),
    [components, renderJoints, transmissions],
  );

  // Compute live End-Effector TCP pose in world frame
  const tcpPose = useMemo(
    () => computeEndEffectorWorldPose(components, fk.effectiveLocalTransforms, ikEndEffector),
    [components, fk, ikEndEffector],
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

  // Smooth IK trajectory playback RAF loop (runs only while playing validated waypoints)
  const hasActiveTrajectory = ikTrajectory !== null;
  useEffect(() => {
    if (!hasActiveTrajectory) return;
    let rafId = 0;
    let lastTime = performance.now();
    const tick = (now: number) => {
      const dtSec = Math.min((now - lastTime) / 1000, 0.05);
      lastTime = now;
      useAppStore.getState().stepIkTrajectory(dtSec);
      rafId = requestAnimationFrame(tick);
    };
    rafId = requestAnimationFrame(tick);
    return () => cancelAnimationFrame(rafId);
  }, [hasActiveTrajectory]);

  // Smooth Pick & Place trajectory playback RAF loop (runs only while playing)
  useEffect(() => {
    if (!pickPlacePlaying) return;
    let rafId = 0;
    let lastTime = performance.now();
    const tick = (now: number) => {
      const dtSec = Math.min((now - lastTime) / 1000, 0.05);
      lastTime = now;
      useAppStore.getState().stepPickPlacePlayback(dtSec);
      rafId = requestAnimationFrame(tick);
    };
    rafId = requestAnimationFrame(tick);
    return () => cancelAnimationFrame(rafId);
  }, [pickPlacePlaying]);

  useEffect(() => {
    if (cadStatus !== 'loaded') return;
    managerRef.current?.syncFromPlacements(components, fk.effectiveLocalTransforms);
    managerRef.current?.setJointAxes(fk.jointWorldAxes, showJointAxes);
  }, [cadStatus, components, fk, showJointAxes]);

  const pathTcpGizmoActive = motionTab === 'path' && pickPlaceGizmoTarget === 'tcp';

  useEffect(() => {
    if (cadStatus !== 'loaded') return;
    managerRef.current?.setIkVisuals({
      visible: ikEnabled || motionTab === 'ik' || motionTab === 'path',
      gizmoActive: ikEnabled || pathTcpGizmoActive,
      tcpWorld: tcpPose?.position ?? null,
      targetWorld: ikEnabled || motionTab === 'ik' || pathTcpGizmoActive ? ikTargetWorld : null,
      reachable: ikLastResult?.reachable ?? null,
      blocked: Boolean(ikLastResult?.blocked),
    });
  }, [
    cadStatus,
    ikEnabled,
    motionTab,
    pathTcpGizmoActive,
    pickPlaceGizmoTarget,
    tcpPose,
    ikTargetWorld,
    ikLastResult,
  ]);

  useEffect(() => {
    if (cadStatus !== 'loaded') return;
    managerRef.current?.setPickPlaceVisuals({
      visible: motionTab === 'path' || pickPlacePlaying,
      pickWorld: pickPointWorld,
      placeWorld: placePointWorld,
      pickApproachWorld: pickPlacePlan?.pickApproachWorld ?? null,
      placeApproachWorld: pickPlacePlan?.placeApproachWorld ?? null,
      gizmoTarget: pickPlaceGizmoTarget,
      tcpPathSamples: pickPlacePlan?.tcpPathSamples ?? [],
      currentTimeSec: pickPlaceTimeSec,
      planValid: pickPlacePlan ? pickPlacePlan.valid : null,
      blocked: Boolean(pickPlacePlan?.blocked),
    });
  }, [
    cadStatus,
    motionTab,
    pickPlacePlaying,
    pickPointWorld,
    placePointWorld,
    pickPlaceGizmoTarget,
    pickPlacePlan,
    pickPlaceTimeSec,
  ]);

  useEffect(() => {
    if (cadStatus !== 'loaded') return;
    const anyEnabled = pickPlaceObstacles.some((o) => o.enabled);
    const obsVisible =
      (motionTab === 'path' || motionTab === 'ik' || pickPlacePlaying) && anyEnabled;
    managerRef.current?.setObstacleVisuals({
      visible: obsVisible,
      obstacles: pickPlaceObstacles,
      selectedObstacleId,
      gizmoTarget: pickPlaceGizmoTarget,
      blocked: Boolean(pickPlacePlan?.blocked),
    });
    if (obsVisible && showLinkCylinders && ikEndEffector) {
      const { cylinders } = extractArmCylinders(components, fk, ikEndEffector, linkCylinderRadiusM);
      const clr = assessArmClearanceAgainstObstaclesFromFk(
        components,
        fk,
        ikEndEffector,
        pickPlaceObstacles,
        linkCylinderRadiusM,
      );
      const statusMap = new Map(clr.linkClearances.map((lc) => [lc.part, lc.clear]));
      managerRef.current?.setLinkCylinderVisuals(
        cylinders.map((c) => ({ ...c, clear: statusMap.get(c.part) ?? true })),
        true,
      );
    } else {
      managerRef.current?.setLinkCylinderVisuals([], false);
    }
  }, [
    cadStatus,
    motionTab,
    pickPlacePlaying,
    pickPlaceObstacles,
    selectedObstacleId,
    linkCylinderRadiusM,
    showLinkCylinders,
    pickPlaceGizmoTarget,
    pickPlacePlan,
    components,
    fk,
    ikEndEffector,
  ]);

  useEffect(() => {
    managerRef.current?.setSelected(selectedComponentId);
    if (ikEnabled || pickPlaceGizmoTarget !== 'none') return;
    const comp = selectedComponentId ? components[selectedComponentId] : undefined;
    const canEdit = Boolean(comp && !comp.locked && comp.visible);
    managerRef.current?.setTransformGizmo(
      transformMode,
      transformSpace,
      selectedComponentId,
      canEdit,
    );
  }, [
    selectedComponentId,
    transformMode,
    transformSpace,
    components,
    ikEnabled,
    pickPlaceGizmoTarget,
  ]);

  const modeCue = pickPlaceLimitPreview
    ? `Preview · ${pickPlaceLimitPreview.jointId} ${pickPlaceLimitPreview.bound === 'min' ? 'Min' : 'Max'} ${Math.round(pickPlaceLimitPreview.angleDeg)}°`
    : pickPlaceGizmoTarget === 'obstacle_move'
      ? 'Move Obstacle'
      : pickPlaceGizmoTarget === 'obstacle_scale'
        ? 'Scale Obstacle'
        : pickPlaceGizmoTarget === 'tcp'
          ? 'Move TCP (IK)'
          : pickPlaceGizmoTarget === 'pick'
            ? 'Pick Point'
            : pickPlaceGizmoTarget === 'place'
              ? 'Place Point'
              : ikEnabled
                ? 'IK Target'
                : transformMode === 'translate'
                  ? `Move · ${transformSpace === 'world' ? 'World' : 'Local'}`
                  : transformMode === 'rotate'
                    ? `Rotate · ${transformSpace === 'world' ? 'World' : 'Local'}`
                    : null;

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

      {ikWarning && (
        <div
          className={`viewport-warning${
            ikLastResult?.status === 'singularity_blocked' ||
            ikLastResult?.status === 'jump_blocked'
              ? ' warning-critical'
              : ''
          }`}
          role="alert"
        >
          <span className="viewport-warning-text">{ikWarning}</span>
          <button
            type="button"
            className="viewport-warning-close"
            onClick={clearIkWarning}
            title="Dismiss warning"
            aria-label="Dismiss warning"
          >
            <IconClose size={11} />
          </button>
        </div>
      )}

      <div className="viewport-hud viewport-cam-bar" role="toolbar" aria-label="Camera controls">
        <div className="hud-group" role="group" aria-label="View presets">
          {VIEW_PRESETS.map((v) => (
            <button
              key={v.id}
              type="button"
              title={v.title}
              onClick={() => requestView(v.id)}
            >
              {v.label}
            </button>
          ))}
          <button
            type="button"
            title="Fit assembly in view (F)"
            onClick={() => requestView('fit')}
          >
            <IconFit size={12} />
            <span>Fit</span>
          </button>
        </div>
        <span className="hud-sep" aria-hidden="true" />
        <div className="hud-group" role="group" aria-label="Camera projection">
          <button
            type="button"
            className={cameraMode === 'perspective' ? 'active' : ''}
            onClick={() => setCameraMode('perspective')}
            title="Perspective projection"
          >
            Persp
          </button>
          <button
            type="button"
            className={cameraMode === 'orthographic' ? 'active' : ''}
            onClick={() => setCameraMode('orthographic')}
            title="Orthographic projection"
          >
            Ortho
          </button>
        </div>
      </div>

      <div className="viewport-legend">
        <span>Z-up</span>
        <span className="overlay-sep">·</span>
        <span>50 mm grid</span>
        <span className="overlay-sep">·</span>
        <span>Solid floor {Math.round(floorSurfaceZM * 1000)} mm</span>
        {modeCue && (
          <>
            <span className="overlay-sep">·</span>
            <span className="legend-mode">{modeCue}</span>
          </>
        )}
      </div>

      <div className="viewport-hud viewport-display-bar" role="group" aria-label="Viewport display">
        <button
          type="button"
          className={showGrid ? 'active' : ''}
          onClick={toggleGrid}
          title="Toggle ground grid"
          aria-pressed={showGrid}
        >
          <IconGrid size={12} />
          <span>Grid</span>
        </button>
        <button
          type="button"
          className={showAxes ? 'active' : ''}
          onClick={toggleAxes}
          title="Toggle world axes"
          aria-pressed={showAxes}
        >
          <IconAxes size={12} />
          <span>Axes</span>
        </button>
        <button
          type="button"
          className={showJointAxes ? 'active' : ''}
          onClick={toggleJointAxes}
          title="Toggle joint axes"
          aria-pressed={showJointAxes}
        >
          <IconCompass size={12} />
          <span>Joints</span>
        </button>
      </div>
    </main>
  );
}
