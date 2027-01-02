import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { beforeEach, describe, expect, it } from 'vitest';
import { buildPlacementsFromManifest, validateManifest } from '../cad/CadImportManager';
import { eulerDegToQuat, localToWorldTransform } from '../core/assembly/transforms';
import {
  computeEndEffectorWorldPose,
  computeForwardKinematics,
  computeJointOutput,
  createCadDefaultTransmissions,
  createDefaultJointsForAssembly,
  createRevADefaultJoints,
} from '../core/kinematics/KinematicsEngine';
import { getDrivingJointIds } from '../core/kinematics/InverseKinematicsSolver';
import {
  computeJ4GroundPitchRad,
  detectJ4AzimuthSide,
} from '../core/kinematics/J4OrientationLock';
import { createInitialState, useAppStore } from './useAppStore';
import type { ComponentPlacement } from '../core/types';

function makePlacement(
  id: string,
  parentId: string | null,
  pos: [number, number, number],
  rotDeg: [number, number, number] = [0, 0, 0],
): ComponentPlacement {
  const t = { position: pos, rotation: eulerDegToQuat(rotDeg) };
  return {
    id,
    name: id,
    parentId,
    assetNodeId: id,
    sourceType: 'manifest',
    localTransform: { position: [...t.position], rotation: [...t.rotation] },
    importedTransform: { position: [...t.position], rotation: [...t.rotation] },
    visible: true,
    locked: false,
  };
}

function seedEditorStore() {
  useAppStore.setState({
    ...createInitialState(),
    cadStatus: 'loaded',
    rootComponentIds: ['root'],
    childrenByParent: { root: ['a', 'b'], a: ['child'] },
    components: {
      root: makePlacement('root', null, [0, 0, 0]),
      a: makePlacement('a', 'root', [0.1, 0, 0], [0, 0, 45]),
      b: makePlacement('b', 'root', [-0.2, 0.1, 0.05], [15, 0, -30]),
      child: makePlacement('child', 'a', [0, 0.05, 0.02], [0, 20, 0]),
    },
  });
}

describe('createInitialState', () => {
  it('initializes all four joint slots J1–J4 as unconfigured', () => {
    const state = createInitialState();
    expect(Object.keys(state.joints)).toEqual(['J1', 'J2', 'J3', 'J4']);
    for (const id of ['J1', 'J2', 'J3', 'J4'] as const) {
      expect(state.joints[id].status).toBe('unconfigured');
    }
  });

  it('includes only verified transmission ratios (Base 11:1, Shoulder 22:1)', () => {
    const state = createInitialState();
    expect(state.transmissions.TX_BASE).toMatchObject({ ratio: 11, verified: true });
    expect(state.transmissions.TX_SHOULDER).toMatchObject({ ratio: 22, verified: true });
    expect(Object.keys(state.transmissions).sort()).toEqual(['TX_BASE', 'TX_SHOULDER']);
  });

  it('leaves J3 and J4 without assigned transmissions', () => {
    const state = createInitialState();
    expect(state.joints.J1.transmissionId).toBe('TX_BASE');
    expect(state.joints.J2.transmissionId).toBe('TX_SHOULDER');
    expect(state.joints.J3.transmissionId).toBeUndefined();
    expect(state.joints.J4.transmissionId).toBeUndefined();
  });

  it('starts with no fabricated components', () => {
    const state = createInitialState();
    expect(Object.keys(state.components)).toHaveLength(0);
    expect(state.selectedComponentId).toBeNull();
  });
});

describe('Phase 3 assembly editor store actions', () => {
  beforeEach(() => {
    seedEditorStore();
  });

  it('handles visibility, lock, rename, and refuses edits/delete when locked', () => {
    const s = useAppStore.getState();
    s.setComponentVisibility('child', false);
    expect(useAppStore.getState().components.child.visible).toBe(false);

    s.renameComponent('child', 'Renamed Child');
    expect(useAppStore.getState().components.child.name).toBe('Renamed Child');
    expect(useAppStore.getState().components.child.id).toBe('child');

    s.setComponentLocked('child', true);
    const beforePos = [...useAppStore.getState().components.child.localTransform.position];
    s.setComponentLocalTransform('child', { position: [9, 9, 9], rotation: [0, 0, 0, 1] });
    expect(useAppStore.getState().components.child.localTransform.position).toEqual(beforePos);

    const delRes = s.deleteComponent('child');
    expect(delRes.ok).toBe(false);
    expect(useAppStore.getState().components.child).toBeDefined();
  });

  it('resets a modified placement back to importedTransform', () => {
    const s = useAppStore.getState();
    const original = [...s.components.child.importedTransform.position];
    s.setComponentLocalTransform('child', { position: [0.5, -0.2, 0.3], rotation: [0, 0, 0, 1] });
    expect(useAppStore.getState().components.child.localTransform.position).toEqual([0.5, -0.2, 0.3]);

    s.resetComponentTransform('child');
    expect(useAppStore.getState().components.child.localTransform.position).toEqual(original);
  });

  it('reparents while preserving world pose and rejects cycles', () => {
    const s = useAppStore.getState();
    const cycleRes = s.reparentComponent('a', 'child');
    expect(cycleRes.ok).toBe(false);

    const worldBefore = localToWorldTransform('child', useAppStore.getState().components);
    const okRes = s.reparentComponent('child', 'b');
    expect(okRes.ok).toBe(true);
    expect(useAppStore.getState().components.child.parentId).toBe('b');

    const worldAfter = localToWorldTransform('child', useAppStore.getState().components);
    for (let i = 0; i < 3; i++) {
      expect(worldAfter.position[i]).toBeCloseTo(worldBefore.position[i], 6);
    }
  });

  it('keeps Layer 3 relationships intact when editing Layer 2 placement', () => {
    const s = useAppStore.getState();
    const rel = {
      id: 'rel_1',
      type: 'revolute' as const,
      parentComponentId: 'a',
      childComponentId: 'child',
      origin: { position: [0.01, 0.02, 0.03] as [number, number, number], rotation: [0, 0, 0, 1] as [number, number, number, number] },
    };
    s.upsertRelationship(rel);

    s.setComponentLocalTransform('child', { position: [0.4, 0.5, 0.6], rotation: [0, 0, 0, 1] });
    expect(useAppStore.getState().relationships.rel_1).toEqual(rel);
  });

  it('deletes a subtree and removes dangling relationships', () => {
    const s = useAppStore.getState();
    s.upsertRelationship({
      id: 'rel_ac',
      type: 'fixed',
      parentComponentId: 'a',
      childComponentId: 'child',
      origin: { position: [0, 0, 0], rotation: [0, 0, 0, 1] },
    });
    s.selectComponent('child');

    const res = s.deleteComponent('a');
    expect(res.ok).toBe(true);
    expect(useAppStore.getState().components.a).toBeUndefined();
    expect(useAppStore.getState().components.child).toBeUndefined();
    expect(useAppStore.getState().relationships.rel_ac).toBeUndefined();
    expect(useAppStore.getState().selectedComponentId).toBeNull();
  });

  it('fills unconfigured rev_A slots individually and resets J1 to exact CAD centreline', () => {
    const __dirname = path.dirname(fileURLToPath(import.meta.url));
    const manifestPath = path.resolve(
      __dirname,
      '../../public/models/current_assembly/rev_A/manifest.json',
    );
    const manifest = validateManifest(JSON.parse(fs.readFileSync(manifestPath, 'utf8')));
    const { placements } = buildPlacementsFromManifest(manifest);
    const baseId = 'current_assembly/base_assembly';
    const shoulderId = 'current_assembly/shoulder_assembly';

    const init = createInitialState();
    useAppStore.setState({
      ...init,
      components: placements,
      joints: {
        ...init.joints,
        J1: {
          ...init.joints.J1,
          status: 'provisional',
          parentComponentId: baseId,
          childComponentId: shoulderId,
          origin: { position: [0.010357, 0.00638, -0.02082], rotation: [0, 0, 0, 1] },
          axis: [0, 1, 0],
        },
      },
    });

    // J2 should auto-populate even though J1 is already configured
    useAppStore.getState().applyDefaultRevAJointsIfUnconfigured();
    expect(useAppStore.getState().joints.J2.status).toBe('provisional');
    expect(useAppStore.getState().joints.J1.origin?.position[0]).toBeCloseTo(0.010357, 6);

    // Resetting J1 snaps it back to the exact base output carrier centreline
    useAppStore.getState().resetRevADefaultJoints('J1');
    expect(useAppStore.getState().joints.J1.origin?.position).toEqual([
      0.039606, 0.044582, 0.000836,
    ]);
    expect(useAppStore.getState().joints.J1.axis).toEqual([0, 1, 0]);
  });

  it('sets gearbox output angle directly and derives matching motor angle', () => {
    const DEG = Math.PI / 180;
    const init = createInitialState();
    useAppStore.setState({
      ...init,
      joints: {
        ...init.joints,
        J1: {
          ...init.joints.J1,
          status: 'verified',
          parentComponentId: 'p',
          childComponentId: 'c',
          axis: [0, 1, 0],
          direction: 1,
          zeroOffset: 0,
          limits: null,
        },
        J2: {
          ...init.joints.J2,
          status: 'verified',
          parentComponentId: 'p',
          childComponentId: 'c',
          axis: [1, 0, 0],
          direction: -1,
          zeroOffset: 10 * DEG,
          limits: { min: -45 * DEG, max: 45 * DEG },
        },
      },
    });

    // J1: 11:1, s=+1 -> 90° output = 990° motor
    useAppStore.getState().setJointOutputAngleRad('J1', 90 * DEG);
    const s1 = useAppStore.getState();
    expect(s1.joints.J1.motorAngleRad / DEG).toBeCloseTo(990, 4);
    expect(computeJointOutput(s1.joints.J1, s1.transmissions).outputAngleRad / DEG).toBeCloseTo(
      90,
      4,
    );

    // J2: 22:1, s=-1, offset=+10° -> 30° output = -440° motor
    useAppStore.getState().setJointOutputAngleRad('J2', 30 * DEG);
    const s2 = useAppStore.getState();
    expect(s2.joints.J2.motorAngleRad / DEG).toBeCloseTo(-440, 4);
    expect(computeJointOutput(s2.joints.J2, s2.transmissions).outputAngleRad / DEG).toBeCloseTo(
      30,
      4,
    );

    // Clamps to configured max limit (45°) and sets warning
    useAppStore.getState().setJointOutputAngleRad('J2', 100 * DEG);
    const s3 = useAppStore.getState();
    expect(computeJointOutput(s3.joints.J2, s3.transmissions).outputAngleRad / DEG).toBeCloseTo(
      45,
      4,
    );
    expect(s3.jointWarnings.J2).toMatch(/max limit/i);
  });
});

describe('IK store actions (rev_A)', () => {
  const __dirname = path.dirname(fileURLToPath(import.meta.url));
  const manifestPath = path.resolve(
    __dirname,
    '../../public/models/current_assembly/rev_A/manifest.json',
  );

  beforeEach(() => {
    const manifest = validateManifest(JSON.parse(fs.readFileSync(manifestPath, 'utf8')));
    const { placements, rootIds, childrenByParent } = buildPlacementsFromManifest(manifest);
    const init = createInitialState();
    const defaults = createRevADefaultJoints(placements);
    useAppStore.setState({
      ...init,
      cadStatus: 'loaded',
      manifest,
      components: placements,
      rootComponentIds: rootIds,
      childrenByParent,
      joints: { ...init.joints, ...defaults },
    });
  });

  it('enables IK without jumping the arm and switches to the IK tab', () => {
    const before = useAppStore.getState();
    const j1Before = before.joints.J1.motorAngleRad;
    const j2Before = before.joints.J2.motorAngleRad;

    before.setIkEnabled(true);
    const after = useAppStore.getState();
    expect(after.ikEnabled).toBe(true);
    expect(after.motionTab).toBe('ik');
    expect(after.ikEndEffector?.componentId).toBe('current_assembly/shoulder_assembly/2020');
    expect(after.ikTargetWorld).not.toBeNull();
    expect(after.joints.J1.motorAngleRad).toBe(j1Before);
    expect(after.joints.J2.motorAngleRad).toBe(j2Before);
  });

  it('solves live IK targets, stops motor simulation, and never mutates Layer 2 placements', () => {
    const DEG = Math.PI / 180;
    const init = useAppStore.getState();
    const placementSnapshot = JSON.stringify(init.components);

    // Compute a reachable target at (J1=25°, J2=-20°)
    const targetJoints = {
      ...init.joints,
      J1: { ...init.joints.J1, motorAngleRad: 25 * DEG * 11 },
      J2: { ...init.joints.J2, motorAngleRad: -20 * DEG * 22 },
    };
    const fk = computeForwardKinematics(init.components, targetJoints, init.transmissions);
    const ee = { componentId: 'current_assembly/shoulder_assembly/2020', localOffset: [0, 0, 0] as [number, number, number] };
    const targetPos = computeEndEffectorWorldPose(init.components, fk.effectiveLocalTransforms, ee)!.position;

    init.setIkEnabled(true);
    useAppStore.getState().setJointRunning('J1', true);
    expect(useAppStore.getState().runningJoints.J1).toBe(true);

    useAppStore.getState().setIkTargetWorld(targetPos, { solve: true, multiStart: true });
    const solved = useAppStore.getState();

    expect(solved.runningJoints.J1).toBe(false);
    expect(solved.ikLastResult?.status).toBe('reached');
    expect(solved.ikLastResult?.positionErrorM).toBeLessThan(0.0005);
    expect(JSON.stringify(solved.components)).toBe(placementSnapshot);
  });

  it('defaults to analytical 2-DOF solver, switches branches, and supports numerical fallback', () => {
    const DEG = Math.PI / 180;
    const init = useAppStore.getState();
    expect(init.ikSolverMode).toBe('analytical');

    const targetJoints = {
      ...init.joints,
      J1: { ...init.joints.J1, motorAngleRad: 35 * DEG * 11 },
      J2: { ...init.joints.J2, motorAngleRad: -25 * DEG * 22 },
    };
    const fk = computeForwardKinematics(init.components, targetJoints, init.transmissions);
    const ee = {
      componentId: 'current_assembly/shoulder_assembly/2020',
      localOffset: [0, 0, 0] as [number, number, number],
    };
    const targetPos = computeEndEffectorWorldPose(init.components, fk.effectiveLocalTransforms, ee)!
      .position;

    init.setIkEnabled(true);
    useAppStore.getState().setIkTargetWorld(targetPos, { solve: true });
    const aRes = useAppStore.getState().ikLastResult!;
    expect(aRes.solverUsed).toBe('analytical_2dof');
    expect(aRes.iterations).toBe(0);
    expect(aRes.branches).toHaveLength(2);

    useAppStore.getState().setIkBranchPreference(0);
    const b0 = useAppStore.getState();
    const b0Out = [
      computeJointOutput(b0.joints.J1, b0.transmissions).outputAngleRad,
      computeJointOutput(b0.joints.J2, b0.transmissions).outputAngleRad,
    ];
    expect(b0.ikLastResult?.selectedBranchIndex).toBe(0);
    expect(b0.ikLastResult?.positionErrorM).toBeLessThan(0.0005);

    useAppStore.getState().setIkBranchPreference(1);
    const b1 = useAppStore.getState();
    const b1Out = [
      computeJointOutput(b1.joints.J1, b1.transmissions).outputAngleRad,
      computeJointOutput(b1.joints.J2, b1.transmissions).outputAngleRad,
    ];
    expect(b1.ikLastResult?.selectedBranchIndex).toBe(1);
    expect(b1.ikLastResult?.positionErrorM).toBeLessThan(0.0005);
    expect(Math.abs(b0Out[0] - b1Out[0]) + Math.abs(b0Out[1] - b1Out[1])).toBeGreaterThan(0.5);

    // Switch to numerical DLS mode
    useAppStore.getState().setIkSolverMode('numerical_dls');
    useAppStore.getState().solveIkToTarget(targetPos, { multiStart: true });
    const nRes = useAppStore.getState().ikLastResult!;
    expect(nRes.solverUsed).toBe('numerical_dls');
    expect(nRes.status).toBe('reached');
  });
});

describe('4-DOF rev_B store integration', () => {
  const __dirname = path.dirname(fileURLToPath(import.meta.url));
  const revBManifestPath = path.resolve(
    __dirname,
    '../../public/models/current_assembly/rev_B/manifest.json',
  );

  beforeEach(() => {
    const manifest = validateManifest(JSON.parse(fs.readFileSync(revBManifestPath, 'utf8')));
    const { placements, rootIds, childrenByParent } = buildPlacementsFromManifest(manifest);
    const init = createInitialState();
    useAppStore.setState({
      ...init,
      cadStatus: 'loaded',
      manifest,
      components: placements,
      rootComponentIds: rootIds,
      childrenByParent,
    });
    useAppStore.getState().applyDefaultRevAJointsIfUnconfigured();
  });

  it('auto-populates J1–J4, CAD transmissions, and sets default TCP to servo_horn', () => {
    const s = useAppStore.getState();
    expect(s.transmissions.TX_ELBOW).toMatchObject({ ratio: 22, verified: false });
    expect(s.transmissions.TX_WRIST).toMatchObject({ ratio: 1, verified: false });
    for (const jid of ['J1', 'J2', 'J3', 'J4'] as const) {
      expect(s.joints[jid].status).toBe('provisional');
    }
    s.setIkEnabled(true);
    expect(useAppStore.getState().ikEndEffector?.componentId).toBe('current_assembly/servo_horn');
  });

  it('solves Analytical 3-DOF IK (L3=0), upgrades to 4-DOF with wrist offset, and supports Numerical DLS', () => {
    const DEG = Math.PI / 180;
    const init = useAppStore.getState();
    const ee3 = {
      componentId: 'current_assembly/servo_horn',
      localOffset: [0, 0, 0] as [number, number, number],
    };
    const ee4 = {
      componentId: 'current_assembly/servo_horn',
      localOffset: [0.03, 0.01, 0] as [number, number, number],
    };
    const targetJoints = {
      ...init.joints,
      J1: { ...init.joints.J1, motorAngleRad: 35 * DEG * 11 },
      J2: { ...init.joints.J2, motorAngleRad: -25 * DEG * 22 },
      J3: { ...init.joints.J3, motorAngleRad: 50 * DEG * 22 },
      J4: { ...init.joints.J4, motorAngleRad: -20 * DEG },
    };
    const fk = computeForwardKinematics(init.components, targetJoints, init.transmissions);
    const targetPos3 = computeEndEffectorWorldPose(
      init.components,
      fk.effectiveLocalTransforms,
      ee3,
    )!.position;
    const targetPos4 = computeEndEffectorWorldPose(
      init.components,
      fk.effectiveLocalTransforms,
      ee4,
    )!.position;

    // Zero wrist lever arm -> Analytical 3-DOF
    init.setIkEnabled(true);
    useAppStore.getState().setIkEndEffector(ee3);
    useAppStore.getState().setIkTargetWorld(targetPos3, { solve: true });
    const aRes3 = useAppStore.getState().ikLastResult!;
    expect(aRes3.solverUsed).toBe('analytical_3dof');
    expect(aRes3.status).toBe('reached');
    expect(aRes3.iterations).toBe(0);
    expect(aRes3.branches!.length).toBeGreaterThanOrEqual(4);

    // Switch branch
    useAppStore.getState().setIkBranchPreference(1);
    const b1Res = useAppStore.getState().ikLastResult!;
    expect(b1Res.selectedBranchIndex).toBe(1);
    expect(b1Res.positionErrorM).toBeLessThan(0.0005);

    // Non-zero wrist lever arm -> upgrades to Analytical 4-DOF
    useAppStore.getState().setIkEndEffector(ee4);
    useAppStore.getState().setIkTargetWorld(targetPos4, { solve: true });
    const aRes4 = useAppStore.getState().ikLastResult!;
    expect(aRes4.solverUsed).toBe('analytical_4dof');
    expect(aRes4.status).toBe('reached');
    expect(aRes4.iterations).toBe(0);

    // Numerical DLS mode
    useAppStore.getState().setIkSolverMode('numerical_dls');
    useAppStore.getState().solveIkToTarget(targetPos4, { multiStart: true });
    const nRes = useAppStore.getState().ikLastResult!;
    expect(nRes.solverUsed).toBe('numerical_dls');
    expect(nRes.status).toBe('reached');

    // Keep unused imports referenced check safe
    expect(Object.keys(createCadDefaultTransmissions(init.components)).length).toBe(2);
    expect(Object.keys(createDefaultJointsForAssembly(init.components)).length).toBe(4);
  });

  it('preserves ikLastBranchKey across an outer-boundary excursion in Auto mode', () => {
    const tgtStart: [number, number, number] = [0.28, -0.20, 0.24];
    const tgtOut: [number, number, number] = [0.3276, -0.2343, 0.2317];
    const tgtBack: [number, number, number] = [0.3185, -0.2196, 0.2388];

    for (const desiredLabel of ['Front Up', 'Front Dn'] as const) {
      const store = useAppStore.getState();
      store.homeAllJoints();
      store.setIkEnabled(true);
      store.setIkBranchPreference('auto');

      // Move inside and explicitly pick branch to establish memory
      store.setIkTargetWorld(tgtStart, { solve: true });
      const initBranches = useAppStore.getState().ikLastResult!.branches!;
      const pickIdx = initBranches.findIndex((b) => b.label === desiredLabel);
      expect(pickIdx).toBeGreaterThanOrEqual(0);
      store.setIkBranchPreference(pickIdx as 0 | 1 | 2 | 3);
      const expectedKey = useAppStore.getState().ikLastBranchKey;
      expect(expectedKey).toBe(desiredLabel === 'Front Up' ? 'front:up' : 'front:dn');

      // Switch back to Auto, keeping memory? Wait: switching to 'auto' clears memory,
      // so establish memory directly in Auto by starting from that pose and solving tgtStart.
      const savedPose = { ...useAppStore.getState().joints };
      useAppStore.setState({ joints: savedPose, ikBranchPreference: 'auto', ikLastBranchKey: null });
      useAppStore.getState().setIkTargetWorld(tgtStart, { solve: true });
      expect(useAppStore.getState().ikLastBranchKey).toBe(expectedKey);

      // Go outside boundary (elbow singularity / unreachable blocks motion while preserving branch memory!)
      useAppStore.getState().setIkTargetWorld(tgtOut, { solve: true });
      const outRes = useAppStore.getState().ikLastResult!;
      expect(outRes.blocked).toBe(true);
      expect(['singularity_blocked', 'unreachable']).toContain(outRes.status);
      expect(useAppStore.getState().ikWarning).toBeTruthy();
      expect(useAppStore.getState().ikLastBranchKey).toBe(expectedKey);

      // Re-enter workspace -> restores the exact same elbow side and clears warning!
      useAppStore.getState().setIkTargetWorld(tgtBack, { solve: true });
      const backRes = useAppStore.getState().ikLastResult!;
      expect(backRes.status).toBe('reached');
      expect(useAppStore.getState().ikWarning).toBeNull();
      expect(backRes.branches![backRes.selectedBranchIndex!].branchKey).toBe(expectedKey);
    }
  });
});

describe('IK pointer snapping', () => {
  const __dirname = path.dirname(fileURLToPath(import.meta.url));
  const revAManifestPath = path.resolve(
    __dirname,
    '../../public/models/current_assembly/rev_A/manifest.json',
  );
  const revBManifestPath = path.resolve(
    __dirname,
    '../../public/models/current_assembly/rev_B/manifest.json',
  );

  const getLiveTcp = () => {
    const s = useAppStore.getState();
    const fk = computeForwardKinematics(s.components, s.joints, s.transmissions);
    return computeEndEffectorWorldPose(
      s.components,
      fk.effectiveLocalTransforms,
      s.ikEndEffector,
    )!.position;
  };

  const expectVecClose = (a: [number, number, number], b: [number, number, number]) => {
    expect(Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2])).toBeLessThan(1e-6);
  };

  beforeEach(() => {
    const manifest = validateManifest(JSON.parse(fs.readFileSync(revBManifestPath, 'utf8')));
    const { placements, rootIds, childrenByParent } = buildPlacementsFromManifest(manifest);
    const init = createInitialState();
    useAppStore.setState({
      ...init,
      cadStatus: 'loaded',
      manifest,
      components: placements,
      rootComponentIds: rootIds,
      childrenByParent,
    });
    useAppStore.getState().applyDefaultRevAJointsIfUnconfigured();
    useAppStore.getState().setIkEnabled(true);
  });

  it('snaps ikTargetWorld to achieved TCP on unreachable IK solve while keeping status unreachable', () => {
    const unreachableTarget: [number, number, number] = [1.2, -1.2, 1.2];
    useAppStore.getState().setIkTargetWorld(unreachableTarget, { solve: true });
    const s = useAppStore.getState();
    expect(s.ikLastResult?.status).toBe('unreachable');
    expectVecClose(s.ikTargetWorld!, s.ikLastResult!.achievedPositionWorld);
    expectVecClose(s.ikTargetWorld!, getLiveTcp());
  });

  it('keeps dragged cursor during active drag (snapToAchieved: false) and snaps on commit', () => {
    const farTarget: [number, number, number] = [1.1, -1.0, 0.9];
    useAppStore.getState().setIkTargetWorld(farTarget, {
      solve: true,
      multiStart: false,
      snapToAchieved: false,
    });
    const dragging = useAppStore.getState();
    expectVecClose(dragging.ikTargetWorld!, farTarget);
    expect(dragging.ikLastResult?.status).toBe('unreachable');

    useAppStore.getState().setIkTargetWorld(farTarget, {
      solve: true,
      multiStart: false,
      snapToAchieved: true,
    });
    const committed = useAppStore.getState();
    expectVecClose(committed.ikTargetWorld!, getLiveTcp());
  });

  it('keeps ikTargetWorld snapped through FK edits, simulation steps, home, reset, and IK tab open', () => {
    const DEG = Math.PI / 180;

    useAppStore.getState().setJointOutputAngleRad('J1', 30 * DEG);
    expectVecClose(useAppStore.getState().ikTargetWorld!, getLiveTcp());

    useAppStore.getState().setJointMotorAngleRad('J2', 20 * DEG * 22);
    expectVecClose(useAppStore.getState().ikTargetWorld!, getLiveTcp());

    useAppStore.getState().setJointRunning('J3', true);
    useAppStore.getState().stepSimulation(0.2);
    expectVecClose(useAppStore.getState().ikTargetWorld!, getLiveTcp());

    useAppStore.getState().homeAllJoints();
    expectVecClose(useAppStore.getState().ikTargetWorld!, getLiveTcp());

    useAppStore.getState().resetRevADefaultJoints();
    expectVecClose(useAppStore.getState().ikTargetWorld!, getLiveTcp());

    // Simulate stale target while on FK tab, then switch to IK tab -> snaps
    useAppStore.setState({ motionTab: 'fk', ikTargetWorld: [9, 9, 9] });
    useAppStore.getState().setMotionTab('ik');
    expectVecClose(useAppStore.getState().ikTargetWorld!, getLiveTcp());

    // Toggling ikLiveSolve back on snaps stale target to TCP
    useAppStore.setState({ ikLiveSolve: false, ikTargetWorld: [8, 8, 8] });
    useAppStore.getState().setIkLiveSolve(true);
    expectVecClose(useAppStore.getState().ikTargetWorld!, getLiveTcp());
  });

  it('resets ikEndEffector to servo_horn and snaps TCP when switching from rev_A to rev_B', () => {
    const revA = validateManifest(JSON.parse(fs.readFileSync(revAManifestPath, 'utf8')));
    const aBuilt = buildPlacementsFromManifest(revA);
    useAppStore.getState().setCadLoaded(revA, aBuilt.placements, aBuilt.rootIds, aBuilt.childrenByParent);
    useAppStore.getState().applyDefaultRevAJointsIfUnconfigured();
    useAppStore.getState().initDefaultIkEndEffector();
    expect(useAppStore.getState().ikEndEffector?.componentId).toBe(
      'current_assembly/shoulder_assembly/2020',
    );
    expectVecClose(useAppStore.getState().ikTargetWorld!, getLiveTcp());

    const revB = validateManifest(JSON.parse(fs.readFileSync(revBManifestPath, 'utf8')));
    const bBuilt = buildPlacementsFromManifest(revB);
    useAppStore.getState().setCadLoaded(revB, bBuilt.placements, bBuilt.rootIds, bBuilt.childrenByParent);
    useAppStore.getState().applyDefaultRevAJointsIfUnconfigured();
    useAppStore.getState().initDefaultIkEndEffector();
    expect(useAppStore.getState().ikEndEffector?.componentId).toBe('current_assembly/servo_horn');
    expectVecClose(useAppStore.getState().ikTargetWorld!, getLiveTcp());
  });

  it('falls back to next default end-effector and snaps TCP when active EE is deleted', () => {
    expect(useAppStore.getState().ikEndEffector?.componentId).toBe('current_assembly/servo_horn');
    const del = useAppStore.getState().deleteComponent('current_assembly/servo_horn');
    expect(del.ok).toBe(true);
    const s = useAppStore.getState();
    expect(s.ikEndEffector?.componentId).not.toBe('current_assembly/servo_horn');
    expect(s.ikEndEffector).not.toBeNull();
    expectVecClose(s.ikTargetWorld!, getLiveTcp());
  });
});

describe('rev_C 4-DOF + J4 gripper holder store integration', () => {
  const __dirname = path.dirname(fileURLToPath(import.meta.url));
  const revCManifestPath = path.resolve(
    __dirname,
    '../../public/models/current_assembly/rev_C/manifest.json',
  );

  beforeEach(() => {
    useAppStore.setState(createInitialState());
  });

  it('defaults to rev_C, wires gripper_holder into J4, uses gripper_mg_996_r TCP, and runs analytical 4-DOF IK with pitch control', () => {
    expect(useAppStore.getState().activeAssetUrl).toBe('/models/current_assembly/rev_C');

    const manifest = validateManifest(JSON.parse(fs.readFileSync(revCManifestPath, 'utf8')));
    const built = buildPlacementsFromManifest(manifest);
    useAppStore
      .getState()
      .setCadLoaded(manifest, built.placements, built.rootIds, built.childrenByParent);
    useAppStore.getState().applyDefaultRevAJointsIfUnconfigured();
    useAppStore.getState().initDefaultIkEndEffector();

    const s = useAppStore.getState();
    expect(s.joints.J4.additionalDrivenIds).toContain('current_assembly/gripper_holder');
    expect(s.ikEndEffector?.componentId).toBe(
      'current_assembly/gripper_holder/gripper_mg_996_r',
    );
    expect(
      getDrivingJointIds(
        'current_assembly/gripper_holder/gripper_mg_996_r',
        s.components,
        s.joints,
        s.transmissions,
      ),
    ).toEqual(['J1', 'J2', 'J3', 'J4']);

    // Solve analytical 4-DOF IK to a reachable target with fixed -90° pitch (straight down)
    useAppStore.getState().setIkTargetPitchDeg(-90);
    const res = useAppStore.getState().solveIkToTarget([0.18, -0.18, 0.22]);
    expect(res).not.toBeNull();
    expect(res!.solverUsed).toBe('analytical_4dof');
    expect(res!.activeJointIds).toEqual(['J1', 'J2', 'J3', 'J4']);
    expect(res!.status).toBe('reached');
    expect(res!.positionErrorM).toBeLessThan(0.0005);
    expect((res!.achievedToolPitchRad! * 180) / Math.PI).toBeCloseTo(-90, 1);
    expect(Math.abs(useAppStore.getState().joints.J4.motorAngleRad)).toBeGreaterThan(0.05);
    expect(useAppStore.getState().ikTargetWorld![0]).toBeCloseTo(
      res!.achievedPositionWorld[0],
      5,
    );
  });

  it('locks J4 ground angle parallel (0°), perpendicular (-90°), or custom (30°) across FK, simulation, and IK', () => {
    const DEG = Math.PI / 180;
    const manifest = validateManifest(JSON.parse(fs.readFileSync(revCManifestPath, 'utf8')));
    const built = buildPlacementsFromManifest(manifest);
    useAppStore
      .getState()
      .setCadLoaded(manifest, built.placements, built.rootIds, built.childrenByParent);
    useAppStore.getState().applyDefaultRevAJointsIfUnconfigured();
    useAppStore.getState().initDefaultIkEndEffector();

    const getGroundDeg = () => {
      const s = useAppStore.getState();
      const side = detectJ4AzimuthSide(s.components, s.joints, s.transmissions);
      return (
        (computeJ4GroundPitchRad(s.components, s.joints, s.transmissions, undefined, side)! *
          180) /
        Math.PI
      );
    };

    // Lock parallel to ground (0°) in FK mode
    useAppStore.getState().setMotionTab('fk');
    useAppStore.getState().setJ4OrientationLock(true, 0);
    expect(useAppStore.getState().j4OrientationLockEnabled).toBe(true);
    expect(useAppStore.getState().ikPitchMode).toBe('fixed');
    expect(useAppStore.getState().ikTargetPitchDeg).toBe(0);
    expect(getGroundDeg()).toBeCloseTo(0, 2);

    // Move J2 and J3 -> J4 counter-rotates automatically to stay 0.0°
    useAppStore.getState().setJointOutputAngleRad('J2', -30 * DEG);
    expect(getGroundDeg()).toBeCloseTo(0, 2);
    useAppStore.getState().setJointOutputAngleRad('J3', 55 * DEG);
    expect(getGroundDeg()).toBeCloseTo(0, 2);

    // Continuous motor simulation keeps J4 locked at 0.0°
    useAppStore.getState().setJointRunning('J2', true);
    useAppStore.getState().stepSimulation(0.25);
    expect(getGroundDeg()).toBeCloseTo(0, 2);
    useAppStore.getState().stopAllJoints();

    // Manual J4 edits & J4 Play are ignored while locked
    const lockedJ4Motor = useAppStore.getState().joints.J4.motorAngleRad;
    useAppStore.getState().setJointOutputAngleRad('J4', 75 * DEG);
    useAppStore.getState().setJointRunning('J4', true);
    expect(useAppStore.getState().joints.J4.motorAngleRad).toBeCloseTo(lockedJ4Motor, 6);
    expect(useAppStore.getState().runningJoints.J4).toBe(false);

    // Switch lock to -90° (perpendicular down) and custom +30°
    useAppStore.getState().setJ4OrientationLock(true, -90);
    expect(getGroundDeg()).toBeCloseTo(-90, 2);
    useAppStore.getState().setJ4OrientationLock(true, 30);
    expect(getGroundDeg()).toBeCloseTo(30, 2);

    // Unlock restores manual J4 control without jumping and sets IK back to auto
    const beforeUnlock = useAppStore.getState().joints.J4.motorAngleRad;
    useAppStore.getState().setJ4OrientationLock(false);
    expect(useAppStore.getState().j4OrientationLockEnabled).toBe(false);
    expect(useAppStore.getState().ikPitchMode).toBe('auto');
    expect(useAppStore.getState().joints.J4.motorAngleRad).toBeCloseTo(beforeUnlock, 6);
    useAppStore.getState().setJointOutputAngleRad('J4', 45 * DEG);
    expect(useAppStore.getState().joints.J4.motorAngleRad).not.toBeCloseTo(beforeUnlock, 3);
  });

  it('blocks singular/unreachable IK moves without moving joints, sets/clears ikWarning, and animates smooth trajectories', () => {
    const manifest = validateManifest(JSON.parse(fs.readFileSync(revCManifestPath, 'utf8')));
    const built = buildPlacementsFromManifest(manifest);
    useAppStore
      .getState()
      .setCadLoaded(manifest, built.placements, built.rootIds, built.childrenByParent);
    useAppStore.getState().applyDefaultRevAJointsIfUnconfigured();
    useAppStore.getState().initDefaultIkEndEffector();
    useAppStore.getState().setIkEnabled(true);

    // Move smoothly into a healthy workspace pose first (escaping Home β = 0°)
    const safeTarget: [number, number, number] = [0.20, -0.18, 0.24];
    const safeRes = useAppStore.getState().solveIkToTarget(safeTarget, { animate: false });
    expect(safeRes?.status).toBe('reached');
    expect(safeRes?.blocked).toBe(false);
    expect(useAppStore.getState().ikWarning).toBeNull();
    const safeMotors = {
      J1: useAppStore.getState().joints.J1.motorAngleRad,
      J2: useAppStore.getState().joints.J2.motorAngleRad,
      J3: useAppStore.getState().joints.J3.motorAngleRad,
      J4: useAppStore.getState().joints.J4.motorAngleRad,
    };
    const safeBranchKey = useAppStore.getState().ikLastBranchKey;

    // Command singular J1 base-axis pose -> must NOT move, must set warning & preserve branch key
    const blockedRes = useAppStore.getState().solveIkToTarget([0.0, 0.0, 0.30], {
      isLiveDrag: true,
    });
    expect(blockedRes?.blocked).toBe(true);
    expect(blockedRes?.status).toBe('singularity_blocked');
    expect(useAppStore.getState().ikWarning).toBeTruthy();
    expect(useAppStore.getState().ikLastBranchKey).toBe(safeBranchKey);
    expect(useAppStore.getState().joints.J1.motorAngleRad).toBeCloseTo(safeMotors.J1, 8);
    expect(useAppStore.getState().joints.J2.motorAngleRad).toBeCloseTo(safeMotors.J2, 8);
    expect(useAppStore.getState().joints.J3.motorAngleRad).toBeCloseTo(safeMotors.J3, 8);
    expect(useAppStore.getState().joints.J4.motorAngleRad).toBeCloseTo(safeMotors.J4, 8);

    // Discrete smooth move with animate: true -> populates ikTrajectory & clears warning
    const nextTarget: [number, number, number] = [-0.18, -0.12, 0.25];
    const animRes = useAppStore.getState().solveIkToTarget(nextTarget, {
      animate: true,
      isLiveDrag: false,
    });
    expect(animRes?.blocked).toBe(false);
    expect(animRes?.status).toBe('reached');
    expect(useAppStore.getState().ikWarning).toBeNull();
    expect(useAppStore.getState().ikTrajectory).not.toBeNull();

    // Advance trajectory smoothly to completion with bounded per-frame steps
    let prevMotors = { ...safeMotors };
    let frames = 0;
    while (useAppStore.getState().ikTrajectory !== null && frames < 400) {
      useAppStore.getState().stepIkTrajectory(0.02);
      const s = useAppStore.getState();
      for (const jid of ['J1', 'J2', 'J3', 'J4'] as const) {
        const tx = s.transmissions[s.joints[jid].transmissionId!];
        const dOutDeg =
          (Math.abs(s.joints[jid].motorAngleRad - prevMotors[jid]) / tx.ratio) * (180 / Math.PI);
        expect(dOutDeg).toBeLessThan(2.5);
        prevMotors[jid] = s.joints[jid].motorAngleRad;
      }
      frames++;
    }
    expect(useAppStore.getState().ikTrajectory).toBeNull();
    expect(frames).toBeGreaterThan(2);

    const sFinal = useAppStore.getState();
    const fk = computeForwardKinematics(sFinal.components, sFinal.joints, sFinal.transmissions);
    const tcp = computeEndEffectorWorldPose(
      sFinal.components,
      fk.effectiveLocalTransforms,
      sFinal.ikEndEffector,
    )!.position;
    expect(
      Math.hypot(tcp[0] - nextTarget[0], tcp[1] - nextTarget[1], tcp[2] - nextTarget[2]),
    ).toBeLessThan(0.001);
  });

  it('generates, plays, loops, scrubs, stops, and swaps Pick & Place trajectories with gizmo mutual exclusion', () => {
    const manifest = validateManifest(JSON.parse(fs.readFileSync(revCManifestPath, 'utf8')));
    const built = buildPlacementsFromManifest(manifest);
    useAppStore
      .getState()
      .setCadLoaded(manifest, built.placements, built.rootIds, built.childrenByParent);
    useAppStore.getState().applyDefaultRevAJointsIfUnconfigured();
    useAppStore.getState().initDefaultIkEndEffector();

    // Mutual exclusion between Pick/Place gizmo and IK gizmo
    useAppStore.getState().setMotionTab('path');
    useAppStore.getState().setIkEnabled(true);
    expect(useAppStore.getState().ikEnabled).toBe(true);
    useAppStore.getState().setPickPlaceGizmoTarget('pick');
    expect(useAppStore.getState().pickPlaceGizmoTarget).toBe('pick');
    expect(useAppStore.getState().ikEnabled).toBe(false);
    useAppStore.getState().setIkEnabled(true);
    expect(useAppStore.getState().pickPlaceGizmoTarget).toBe('none');

    // Swap Pick & Place marks plan dirty
    const pBefore = [...useAppStore.getState().pickPointWorld];
    const lBefore = [...useAppStore.getState().placePointWorld];
    useAppStore.getState().swapPickPlacePoints();
    expect(useAppStore.getState().pickPointWorld).toEqual(lBefore);
    expect(useAppStore.getState().placePointWorld).toEqual(pBefore);
    expect(useAppStore.getState().pickPlaceDirty).toBe(true);
    useAppStore.getState().swapPickPlacePoints();

    // Generate & play to completion
    const plan = useAppStore.getState().generatePickPlacePath();
    expect(plan?.valid).toBe(true);
    expect(useAppStore.getState().pickPlaceDirty).toBe(false);

    // Changing speedScale does NOT invalidate the generated path
    useAppStore.getState().setPickPlaceOptions({ speedScale: 2.0 });
    expect(useAppStore.getState().pickPlaceDirty).toBe(false);

    useAppStore.getState().playPickPlacePath();
    expect(useAppStore.getState().pickPlacePlaying).toBe(true);

    let steps = 0;
    while (useAppStore.getState().pickPlacePlaying && steps < 400) {
      useAppStore.getState().stepPickPlacePlayback(0.04);
      steps++;
    }
    expect(useAppStore.getState().pickPlacePlaying).toBe(false);
    expect(useAppStore.getState().pickPlaceTimeSec).toBeCloseTo(plan!.totalDurationSec, 5);

    // Loop mode wraps time instead of stopping
    useAppStore.getState().setPickPlaceOptions({ loop: true });
    useAppStore.getState().playPickPlacePath();
    expect(useAppStore.getState().pickPlacePlaying).toBe(true);
    useAppStore.getState().scrubPickPlacePath(plan!.totalDurationSec - 0.02);
    expect(useAppStore.getState().pickPlacePlaying).toBe(false);
    useAppStore.setState({ pickPlacePlaying: true });
    useAppStore.getState().stepPickPlacePlayback(0.04);
    expect(useAppStore.getState().pickPlacePlaying).toBe(true);
    expect(useAppStore.getState().pickPlaceTimeSec).toBeLessThan(0.2);

    // Stop resets to start pose of the current plan (not default Home)
    useAppStore.getState().stopPickPlacePath(true);
    expect(useAppStore.getState().pickPlacePlaying).toBe(false);
    expect(useAppStore.getState().pickPlaceTimeSec).toBe(0);
    expect(useAppStore.getState().joints.J1.motorAngleRad).toBeCloseTo(
      useAppStore.getState().pickPlacePlan!.startMotorAnglesRad.J1 ?? 0,
      6,
    );
  });

  it('stops playback and regenerates Pick & Place path automatically when J4 lock is toggled or changed', () => {
    const manifest = validateManifest(JSON.parse(fs.readFileSync(revCManifestPath, 'utf8')));
    const built = buildPlacementsFromManifest(manifest);
    useAppStore
      .getState()
      .setCadLoaded(manifest, built.placements, built.rootIds, built.childrenByParent);
    useAppStore.getState().applyDefaultRevAJointsIfUnconfigured();
    useAppStore.getState().initDefaultIkEndEffector();
    useAppStore.getState().setMotionTab('path');

    const getGroundDeg = () => {
      const s = useAppStore.getState();
      const side = detectJ4AzimuthSide(s.components, s.joints, s.transmissions);
      return (
        (computeJ4GroundPitchRad(s.components, s.joints, s.transmissions, undefined, side)! *
          180) /
        Math.PI
      );
    };

    const pUnlocked = useAppStore.getState().generatePickPlacePath();
    expect(pUnlocked?.valid).toBe(true);
    useAppStore.getState().playPickPlacePath();
    useAppStore.getState().stepPickPlacePlayback(0.5);
    expect(useAppStore.getState().pickPlacePlaying).toBe(true);

    // Turning on J4 lock at -90° stops active playback and regenerates a valid locked plan
    useAppStore.getState().setJ4OrientationLock(true, -90);
    expect(useAppStore.getState().pickPlacePlaying).toBe(false);
    expect(useAppStore.getState().pickPlaceDirty).toBe(false);
    expect(useAppStore.getState().pickPlacePlan?.valid).toBe(true);
    expect(useAppStore.getState().pickPlacePlan).not.toBe(pUnlocked);
    expect(getGroundDeg()).toBeCloseTo(-90, 1);

    // Play the regenerated locked plan and confirm J4 stays locked at -90°
    useAppStore.getState().playPickPlacePath();
    for (let i = 0; i < 60 && useAppStore.getState().pickPlacePlaying; i++) {
      useAppStore.getState().stepPickPlacePlayback(0.05);
      expect(getGroundDeg()).toBeCloseTo(-90, 1);
    }

    // Unlocking J4 stops playback and regenerates cleanly
    useAppStore.getState().setJ4OrientationLock(false);
    expect(useAppStore.getState().pickPlacePlaying).toBe(false);
    expect(useAppStore.getState().pickPlaceDirty).toBe(false);
    expect(useAppStore.getState().pickPlacePlan?.valid).toBe(true);
  });

  it('defaults safePostureEnabled to true (J3 up, J2 back) and reports 0° live ground angle on back:dn', () => {
    const manifest = validateManifest(JSON.parse(fs.readFileSync(revCManifestPath, 'utf8')));
    const built = buildPlacementsFromManifest(manifest);
    useAppStore
      .getState()
      .setCadLoaded(manifest, built.placements, built.rootIds, built.childrenByParent);
    useAppStore.getState().applyDefaultRevAJointsIfUnconfigured();
    useAppStore.getState().initDefaultIkEndEffector();

    expect(useAppStore.getState().safePostureEnabled).toBe(true);
    useAppStore.getState().setJ4OrientationLock(true, 0);
    const res = useAppStore.getState().solveIkToTarget([0.2, -0.18, 0.14], { animate: false });
    expect(res?.status).toBe('reached');
    const s = useAppStore.getState();
    const side = detectJ4AzimuthSide(s.components, s.joints, s.transmissions);
    expect(side).toBe('back');
    const gndDeg =
      (computeJ4GroundPitchRad(s.components, s.joints, s.transmissions, undefined, side)! * 180) /
      Math.PI;
    expect(gndDeg).toBeCloseTo(0, 1);

    // Turning off safe posture allows front branches again
    useAppStore.getState().setSafePostureEnabled(false);
    expect(useAppStore.getState().safePostureEnabled).toBe(false);
  });

  it('switches between S-Curve and Trapezoidal profiles and tracks live/min/max motor RPM', () => {
    const manifest = validateManifest(JSON.parse(fs.readFileSync(revCManifestPath, 'utf8')));
    const built = buildPlacementsFromManifest(manifest);
    useAppStore
      .getState()
      .setCadLoaded(manifest, built.placements, built.rootIds, built.childrenByParent);
    useAppStore.getState().applyDefaultRevAJointsIfUnconfigured();
    useAppStore.getState().initDefaultIkEndEffector();
    useAppStore.getState().setMotionTab('path');

    expect(useAppStore.getState().pickPlaceProfileType).toBe('scurve');
    const pScurve = useAppStore.getState().generatePickPlacePath()!;
    expect(pScurve.valid).toBe(true);

    // Switch to Trapezoidal -> auto-regenerates faster plan
    useAppStore.getState().setPickPlaceOptions({ profileType: 'trapezoidal' });
    const pTrap = useAppStore.getState().pickPlacePlan!;
    expect(pTrap.valid).toBe(true);
    expect(pTrap.profileType).toBe('trapezoidal');
    expect(pTrap.totalDurationSec).toBeLessThan(pScurve.totalDurationSec);

    // Playing updates liveMotorRpm & motorRpmStats; stopping zeroes liveMotorRpm
    useAppStore.getState().playPickPlacePath();
    for (let i = 0; i < 15; i++) {
      useAppStore.getState().stepPickPlacePlayback(0.05);
    }
    const midState = useAppStore.getState();
    expect(
      Math.max(
        Math.abs(midState.liveMotorRpm.J1),
        Math.abs(midState.liveMotorRpm.J2),
        Math.abs(midState.liveMotorRpm.J3),
      ),
    ).toBeGreaterThan(0.1);
    expect(midState.motorRpmStats.J2.peakAbsRpm).toBeGreaterThan(0.1);

    useAppStore.getState().pausePickPlacePath();
    expect(useAppStore.getState().liveMotorRpm.J2).toBe(0);

    // FK simulation also tracks live/min/max RPM
    useAppStore.getState().resetMotorRpmStats();
    useAppStore.getState().setJointMotorVelocityRad('J1', (30 * 2 * Math.PI) / 60); // 30 RPM
    useAppStore.getState().setJointRunning('J1', true);
    useAppStore.getState().stepSimulation(0.05);
    expect(useAppStore.getState().liveMotorRpm.J1).toBeCloseTo(30, 1);
    expect(useAppStore.getState().motorRpmStats.J1.maxRpm).toBeCloseTo(30, 1);
    useAppStore.getState().stopAllJoints();
    expect(useAppStore.getState().liveMotorRpm.J1).toBe(0);
  });

  it('enforces per-motor RPM limits across Pick & Place auto-regeneration and FK velocity input', () => {
    const manifest = validateManifest(JSON.parse(fs.readFileSync(revCManifestPath, 'utf8')));
    const built = buildPlacementsFromManifest(manifest);
    useAppStore
      .getState()
      .setCadLoaded(manifest, built.placements, built.rootIds, built.childrenByParent);
    useAppStore.getState().applyDefaultRevAJointsIfUnconfigured();
    useAppStore.getState().initDefaultIkEndEffector();
    useAppStore.getState().setMotionTab('path');

    const pBase = useAppStore.getState().generatePickPlacePath()!;
    expect(pBase.valid).toBe(true);

    useAppStore.getState().setMotorMaxRpmLimit('J2', 80);
    const pLimited = useAppStore.getState().pickPlacePlan!;
    expect(pLimited.valid).toBe(true);
    expect(pLimited.motorRpmStats.J2.peakAbsRpm).toBeLessThanOrEqual(80.5);
    expect(pLimited.totalDurationSec).toBeGreaterThan(pBase.totalDurationSec);

    // FK velocity input is clamped to ±motorMaxRpmLimits[id]
    useAppStore.getState().setJointMotorVelocityRad('J2', (200 * 2 * Math.PI) / 60);
    const clampedRpm = (useAppStore.getState().joints.J2.motorVelocityRadPerSec * 60) / (2 * Math.PI);
    expect(clampedRpm).toBeCloseTo(80, 3);
  });

  it('manages per-joint path angle limits with clamping, min<max invariant, deferred drag regen, and reset', () => {
    const manifest = validateManifest(JSON.parse(fs.readFileSync(revCManifestPath, 'utf8')));
    const built = buildPlacementsFromManifest(manifest);
    useAppStore
      .getState()
      .setCadLoaded(manifest, built.placements, built.rootIds, built.childrenByParent);
    useAppStore.getState().applyDefaultRevAJointsIfUnconfigured();
    useAppStore.getState().initDefaultIkEndEffector();
    useAppStore.getState().setMotionTab('path');

    const pInitial = useAppStore.getState().generatePickPlacePath()!;
    expect(pInitial.valid).toBe(true);
    expect(useAppStore.getState().pickPlaceJointAngleLimits.J1.enabled).toBe(false);

    // Editing minDeg with regenerate=false auto-enables, clamps, marks dirty without regenerating
    useAppStore.getState().setPickPlaceJointAngleLimit('J1', { minDeg: -500 }, { regenerate: false });
    expect(useAppStore.getState().pickPlaceJointAngleLimits.J1).toEqual({
      enabled: true,
      minDeg: -360,
      maxDeg: 180,
    });
    expect(useAppStore.getState().pickPlaceDirty).toBe(true);
    expect(useAppStore.getState().pickPlacePlan).toBe(pInitial);

    // Enforces min < max when pushing minDeg past maxDeg
    useAppStore.getState().setPickPlaceJointAngleLimit('J1', { minDeg: 250 }, { regenerate: false });
    expect(useAppStore.getState().pickPlaceJointAngleLimits.J1.minDeg).toBe(179);

    // Tight limit with default regenerate=true blocks the path automatically
    useAppStore.getState().setPickPlaceJointAngleLimit('J1', { minDeg: -5, maxDeg: 5 });
    const pBlocked = useAppStore.getState().pickPlacePlan!;
    expect(pBlocked.valid).toBe(false);
    expect(pBlocked.blocked).toBe(true);

    // Reset clears limits and regenerates a valid path
    useAppStore.getState().resetPickPlaceJointAngleLimits();
    expect(useAppStore.getState().pickPlaceJointAngleLimits.J1).toEqual({
      enabled: false,
      minDeg: -180,
      maxDeg: 180,
    });
    expect(useAppStore.getState().pickPlacePlan?.valid).toBe(true);
  });

  it('sets and auto-clears pickPlaceLimitPreview without mutating real joint angles', () => {
    const manifest = validateManifest(JSON.parse(fs.readFileSync(revCManifestPath, 'utf8')));
    const built = buildPlacementsFromManifest(manifest);
    useAppStore
      .getState()
      .setCadLoaded(manifest, built.placements, built.rootIds, built.childrenByParent);
    useAppStore.getState().applyDefaultRevAJointsIfUnconfigured();
    useAppStore.getState().initDefaultIkEndEffector();
    useAppStore.getState().setMotionTab('path');

    const startMotors = {
      J1: useAppStore.getState().joints.J1.motorAngleRad,
      J2: useAppStore.getState().joints.J2.motorAngleRad,
      J3: useAppStore.getState().joints.J3.motorAngleRad,
      J4: useAppStore.getState().joints.J4.motorAngleRad,
    };

    useAppStore.getState().generatePickPlacePath();
    useAppStore.getState().playPickPlacePath();
    expect(useAppStore.getState().pickPlacePlaying).toBe(true);

    // Activating preview pauses playback and does NOT alter stored joint angles
    useAppStore.getState().setPickPlaceLimitPreview({
      jointId: 'J2',
      bound: 'min',
      angleDeg: -90,
    });
    expect(useAppStore.getState().pickPlacePlaying).toBe(false);
    expect(useAppStore.getState().pickPlaceLimitPreview).toEqual({
      jointId: 'J2',
      bound: 'min',
      angleDeg: -90,
    });
    expect(useAppStore.getState().joints.J2.motorAngleRad).toBe(startMotors.J2);

    // Auto-clears on playPickPlacePath
    useAppStore.getState().playPickPlacePath();
    expect(useAppStore.getState().pickPlaceLimitPreview).toBeNull();

    // Auto-clears on homeAllJoints
    useAppStore.getState().setPickPlaceLimitPreview({
      jointId: 'J1',
      bound: 'max',
      angleDeg: 45,
    });
    useAppStore.getState().homeAllJoints();
    expect(useAppStore.getState().pickPlaceLimitPreview).toBeNull();

    // Auto-clears when leaving Pick & Place tab
    useAppStore.getState().setPickPlaceLimitPreview({
      jointId: 'J3',
      bound: 'min',
      angleDeg: -60,
    });
    useAppStore.getState().setMotionTab('fk');
    expect(useAppStore.getState().pickPlaceLimitPreview).toBeNull();

    // Auto-clears on resetPickPlaceJointAngleLimits
    useAppStore.getState().setMotionTab('path');
    useAppStore.getState().setPickPlaceLimitPreview({
      jointId: 'J4',
      bound: 'max',
      angleDeg: 30,
    });
    useAppStore.getState().resetPickPlaceJointAngleLimits();
    expect(useAppStore.getState().pickPlaceLimitPreview).toBeNull();
  });

  it('saves, adds unlimited slots, overwrites, loads, renames, and deletes angle limit slots', () => {
    const manifest = validateManifest(JSON.parse(fs.readFileSync(revCManifestPath, 'utf8')));
    const built = buildPlacementsFromManifest(manifest);
    useAppStore
      .getState()
      .setCadLoaded(manifest, built.placements, built.rootIds, built.childrenByParent);
    useAppStore.getState().applyDefaultRevAJointsIfUnconfigured();
    useAppStore.getState().initDefaultIkEndEffector();
    useAppStore.getState().setMotionTab('path');
    useAppStore.setState({ pickPlaceAngleLimitSlots: [], activeAngleLimitSlotId: null });

    // First Save creates Slot 1
    useAppStore.getState().setPickPlaceJointAngleLimit('J1', { minDeg: -120, maxDeg: 120 });
    useAppStore.getState().setPickPlaceJointAngleLimit('J2', { minDeg: -150, maxDeg: 15 });
    const s1 = useAppStore.getState().saveCurrentAngleLimitsToSlot();
    expect(s1.name).toBe('Slot 1');
    expect(useAppStore.getState().activeAngleLimitSlotId).toBe(s1.id);
    expect(useAppStore.getState().pickPlaceAngleLimitSlots).toHaveLength(1);

    // Add Slot 2 with different J4 limits
    useAppStore.getState().setPickPlaceJointAngleLimit('J4', { minDeg: -60, maxDeg: 60 });
    const s2 = useAppStore.getState().addAngleLimitSlot();
    expect(s2.name).toBe('Slot 2');
    expect(useAppStore.getState().pickPlaceAngleLimitSlots).toHaveLength(2);
    expect(useAppStore.getState().activeAngleLimitSlotId).toBe(s2.id);

    // Add Slot 3 & Slot 4 (unlimited)
    const s3 = useAppStore.getState().addAngleLimitSlot();
    const s4 = useAppStore.getState().addAngleLimitSlot('Custom Zone');
    expect(useAppStore.getState().pickPlaceAngleLimitSlots).toHaveLength(4);
    expect(s3.name).toBe('Slot 3');
    expect(s4.name).toBe('Custom Zone');

    // Loading Slot 1 restores J4 to disabled (Free) while preserving J1/J2
    useAppStore.getState().loadAngleLimitSlot(s1.id);
    expect(useAppStore.getState().activeAngleLimitSlotId).toBe(s1.id);
    expect(useAppStore.getState().pickPlaceJointAngleLimits.J1).toEqual({
      enabled: true,
      minDeg: -120,
      maxDeg: 120,
    });
    expect(useAppStore.getState().pickPlaceJointAngleLimits.J4.enabled).toBe(false);

    // Save overwrites active Slot 1
    useAppStore.getState().setPickPlaceJointAngleLimit('J3', { minDeg: -100, maxDeg: 10 });
    useAppStore.getState().saveCurrentAngleLimitsToSlot();
    const s1Updated = useAppStore
      .getState()
      .pickPlaceAngleLimitSlots.find((sl) => sl.id === s1.id)!;
    expect(s1Updated.limits.J3).toEqual({ enabled: true, minDeg: -100, maxDeg: 10 });

    // Rename Slot 2
    useAppStore.getState().renameAngleLimitSlot(s2.id, 'Wrist Safe');
    expect(
      useAppStore.getState().pickPlaceAngleLimitSlots.find((sl) => sl.id === s2.id)!.name,
    ).toBe('Wrist Safe');

    // Delete active Slot 1 clears activeAngleLimitSlotId
    useAppStore.getState().deleteAngleLimitSlot(s1.id);
    expect(useAppStore.getState().activeAngleLimitSlotId).toBeNull();
    expect(useAppStore.getState().pickPlaceAngleLimitSlots).toHaveLength(3);

    // Clean up remaining test slots
    useAppStore.getState().deleteAngleLimitSlot(s2.id);
    useAppStore.getState().deleteAngleLimitSlot(s3.id);
    useAppStore.getState().deleteAngleLimitSlot(s4.id);
    expect(useAppStore.getState().pickPlaceAngleLimitSlots).toHaveLength(0);
  });

  it('supports TCP (IK) moving inside Path Planning and always remembers last arm position', () => {
    const manifest = validateManifest(JSON.parse(fs.readFileSync(revCManifestPath, 'utf8')));
    const built = buildPlacementsFromManifest(manifest);
    useAppStore
      .getState()
      .setCadLoaded(manifest, built.placements, built.rootIds, built.childrenByParent);
    useAppStore.getState().applyDefaultRevAJointsIfUnconfigured();
    useAppStore.getState().initDefaultIkEndEffector();
    useAppStore.getState().setMotionTab('path');

    const getLiveTcp = () => {
      const s = useAppStore.getState();
      const fk = computeForwardKinematics(s.components, s.joints, s.transmissions);
      return computeEndEffectorWorldPose(
        s.components,
        fk.effectiveLocalTransforms,
        s.ikEndEffector,
      )!.position;
    };

    // 1. TCP gizmo stays on 'path' tab, syncs target to live TCP, moves no joints, and is mutually exclusive
    const homeJ1 = useAppStore.getState().joints.J1.motorAngleRad;
    useAppStore.getState().setPickPlaceGizmoTarget('tcp');
    expect(useAppStore.getState().motionTab).toBe('path');
    expect(useAppStore.getState().pickPlaceGizmoTarget).toBe('tcp');
    expect(useAppStore.getState().ikEnabled).toBe(false);
    expect(useAppStore.getState().joints.J1.motorAngleRad).toBe(homeJ1);
    const liveTcpBefore = getLiveTcp();
    expect(useAppStore.getState().ikTargetWorld![0]).toBeCloseTo(liveTcpBefore[0], 5);
    expect(useAppStore.getState().ikTargetWorld![1]).toBeCloseTo(liveTcpBefore[1], 5);
    expect(useAppStore.getState().ikTargetWorld![2]).toBeCloseTo(liveTcpBefore[2], 5);

    useAppStore.getState().setPickPlaceGizmoTarget('pick');
    expect(useAppStore.getState().pickPlaceGizmoTarget).toBe('pick');
    useAppStore.getState().setPickPlaceGizmoTarget('tcp');
    expect(useAppStore.getState().pickPlaceGizmoTarget).toBe('tcp');
    useAppStore.getState().setIkEnabled(true);
    expect(useAppStore.getState().pickPlaceGizmoTarget).toBe('none');
    useAppStore.getState().setMotionTab('path');

    // 2. Move arm via IK & FK -> marks plan dirty and Play starts from the moved pose (not Home)
    const initialPlan = useAppStore.getState().generatePickPlacePath()!;
    expect(initialPlan.valid).toBe(true);
    expect(useAppStore.getState().pickPlaceDirty).toBe(false);

    const movedRes = useAppStore.getState().solveIkToTarget([0.15, -0.2, 0.2], { animate: false });
    expect(movedRes?.status).toBe('reached');
    expect(useAppStore.getState().pickPlaceDirty).toBe(true);
    const movedMotors = {
      J1: useAppStore.getState().joints.J1.motorAngleRad,
      J2: useAppStore.getState().joints.J2.motorAngleRad,
      J3: useAppStore.getState().joints.J3.motorAngleRad,
      J4: useAppStore.getState().joints.J4.motorAngleRad,
    };
    expect(Math.abs(movedMotors.J1)).toBeGreaterThan(0.1);

    useAppStore.getState().playPickPlacePath();
    const movedPlan = useAppStore.getState().pickPlacePlan!;
    expect(movedPlan.valid).toBe(true);
    expect(movedPlan.startMotorAnglesRad.J1).toBeCloseTo(movedMotors.J1, 5);
    expect(movedPlan.startMotorAnglesRad.J2).toBeCloseTo(movedMotors.J2, 5);
    expect(movedPlan.startMotorAnglesRad.J3).toBeCloseTo(movedMotors.J3, 5);
    expect(movedPlan.startMotorAnglesRad.J4).toBeCloseTo(movedMotors.J4, 5);

    // FK move also marks dirty
    useAppStore.getState().pausePickPlacePath();
    useAppStore.getState().setJointOutputAngleRad('J1', 0.25);
    expect(useAppStore.getState().pickPlaceDirty).toBe(true);

    // 3. Finishing a cycle and pressing Play again starts from Place Retreat (not Home)
    useAppStore.getState().generatePickPlacePath();
    useAppStore.getState().playPickPlacePath();
    for (let i = 0; i < 600 && useAppStore.getState().pickPlacePlaying; i++) {
      useAppStore.getState().stepPickPlacePlayback(0.05);
    }
    expect(useAppStore.getState().pickPlacePlaying).toBe(false);
    const endMotors = {
      J1: useAppStore.getState().joints.J1.motorAngleRad,
      J2: useAppStore.getState().joints.J2.motorAngleRad,
      J3: useAppStore.getState().joints.J3.motorAngleRad,
      J4: useAppStore.getState().joints.J4.motorAngleRad,
    };
    useAppStore.getState().playPickPlacePath();
    const replayPlan = useAppStore.getState().pickPlacePlan!;
    expect(replayPlan.valid).toBe(true);
    expect(replayPlan.startMotorAnglesRad.J1).toBeCloseTo(endMotors.J1, 5);
    expect(replayPlan.startMotorAnglesRad.J2).toBeCloseTo(endMotors.J2, 5);
    expect(replayPlan.startMotorAnglesRad.J3).toBeCloseTo(endMotors.J3, 5);
    expect(replayPlan.startMotorAnglesRad.J4).toBeCloseTo(endMotors.J4, 5);

    // 4. Looping on an open cycle (moved pose -> Place Retreat) replans Cycle 2 from Place Retreat without jumping back to Cycle 1 start
    useAppStore.getState().setPickPlaceOptions({ loop: true });
    useAppStore.getState().solveIkToTarget([0.15, -0.2, 0.2], { animate: false });
    const openPlan = useAppStore.getState().generatePickPlacePath()!;
    expect(openPlan.valid).toBe(true);
    const openStartJ1 = openPlan.startMotorAnglesRad.J1!;
    useAppStore.getState().scrubPickPlacePath(openPlan.totalDurationSec - 0.01);
    const beforeLoopMotors = {
      J1: useAppStore.getState().joints.J1.motorAngleRad,
      J2: useAppStore.getState().joints.J2.motorAngleRad,
      J3: useAppStore.getState().joints.J3.motorAngleRad,
      J4: useAppStore.getState().joints.J4.motorAngleRad,
    };
    useAppStore.setState({ pickPlacePlaying: true });
    useAppStore.getState().stepPickPlacePlayback(0.03);
    expect(useAppStore.getState().pickPlacePlaying).toBe(true);
    const cycle2Plan = useAppStore.getState().pickPlacePlan!;
    expect(cycle2Plan.valid).toBe(true);
    expect(cycle2Plan.startMotorAnglesRad.J1).not.toBeCloseTo(openStartJ1, 1);
    expect(cycle2Plan.startMotorAnglesRad.J1).toBeCloseTo(beforeLoopMotors.J1, 2);
    expect(
      Math.abs(useAppStore.getState().joints.J1.motorAngleRad - beforeLoopMotors.J1) / 11,
    ).toBeLessThan(0.08);

    // 5. stopPickPlacePath(false) holds the exact current pose and marks dirty
    const stoppedMotors = {
      J1: useAppStore.getState().joints.J1.motorAngleRad,
      J2: useAppStore.getState().joints.J2.motorAngleRad,
    };
    useAppStore.getState().stopPickPlacePath(false);
    expect(useAppStore.getState().pickPlacePlaying).toBe(false);
    expect(useAppStore.getState().pickPlaceTimeSec).toBe(0);
    expect(useAppStore.getState().pickPlaceDirty).toBe(true);
    expect(useAppStore.getState().joints.J1.motorAngleRad).toBe(stoppedMotors.J1);
    expect(useAppStore.getState().joints.J2.motorAngleRad).toBe(stoppedMotors.J2);
  });

  it('manages obstacle cube state, gizmo mutual exclusion, auto-regen, and reset', () => {
    const manifest = validateManifest(JSON.parse(fs.readFileSync(revCManifestPath, 'utf8')));
    const built = buildPlacementsFromManifest(manifest);
    useAppStore
      .getState()
      .setCadLoaded(manifest, built.placements, built.rootIds, built.childrenByParent);
    useAppStore.getState().applyDefaultRevAJointsIfUnconfigured();
    useAppStore.getState().initDefaultIkEndEffector();
    useAppStore.getState().setMotionTab('path');

    expect(useAppStore.getState().pickPlaceObstacle.enabled).toBe(true);

    // Gizmo mutual exclusion
    useAppStore.getState().setPickPlaceGizmoTarget('obstacle_move');
    expect(useAppStore.getState().pickPlaceGizmoTarget).toBe('obstacle_move');
    expect(useAppStore.getState().ikEnabled).toBe(false);
    useAppStore.getState().setPickPlaceGizmoTarget('obstacle_scale');
    expect(useAppStore.getState().pickPlaceGizmoTarget).toBe('obstacle_scale');
    useAppStore.getState().setPickPlaceGizmoTarget('pick');
    expect(useAppStore.getState().pickPlaceGizmoTarget).toBe('pick');
    useAppStore.getState().setPickPlaceGizmoTarget('obstacle_move');
    useAppStore.getState().setIkEnabled(true);
    expect(useAppStore.getState().pickPlaceGizmoTarget).toBe('none');
    useAppStore.getState().setMotionTab('path');

    // Generate plan with default obstacle
    const pDefault = useAppStore.getState().generatePickPlacePath()!;
    expect(pDefault.valid).toBe(true);
    expect(pDefault.obstacleActive).toBe(true);
    expect(pDefault.minObstacleClearanceM).not.toBeNull();
    expect(pDefault.minObstacleClearanceM!).toBeGreaterThanOrEqual(-0.001);

    // Disabling obstacle clears obstacle gizmo and auto-regenerates with obstacleActive = false
    useAppStore.getState().setPickPlaceGizmoTarget('obstacle_scale');
    useAppStore.getState().setPickPlaceObstacle({ enabled: false });
    expect(useAppStore.getState().pickPlaceGizmoTarget).toBe('none');
    expect(useAppStore.getState().pickPlacePlan?.valid).toBe(true);
    expect(useAppStore.getState().pickPlacePlan?.obstacleActive).toBe(false);

    // Re-enabling via reset restores default obstacle and auto-regenerates
    useAppStore.getState().resetPickPlaceObstacle();
    expect(useAppStore.getState().pickPlaceObstacle.enabled).toBe(true);
    expect(useAppStore.getState().pickPlacePlan?.valid).toBe(true);
    expect(useAppStore.getState().pickPlacePlan?.obstacleActive).toBe(true);

    // Link safety cylinders toggle works
    expect(useAppStore.getState().showLinkCylinders).toBe(true);
    useAppStore.getState().toggleShowLinkCylinders();
    expect(useAppStore.getState().showLinkCylinders).toBe(false);
    useAppStore.getState().toggleShowLinkCylinders();
    expect(useAppStore.getState().showLinkCylinders).toBe(true);
  });

  it('dynamically replans mid-playback when an obstacle moves into the active path', () => {
    const manifest = validateManifest(JSON.parse(fs.readFileSync(revCManifestPath, 'utf8')));
    const built = buildPlacementsFromManifest(manifest);
    useAppStore
      .getState()
      .setCadLoaded(manifest, built.placements, built.rootIds, built.childrenByParent);
    useAppStore.getState().applyDefaultRevAJointsIfUnconfigured();
    useAppStore.getState().initDefaultIkEndEffector();
    useAppStore.getState().setMotionTab('path');

    // Start with obstacle far away so the initial path is unobstructed
    useAppStore.getState().setPickPlaceObstacle({
      enabled: true,
      centerWorld: [0.45, 0.35, 0.15],
      sizeM: [0.06, 0.06, 0.06],
      safetyRadiusM: 0.02,
      linkCylinderRadiusM: 0.02,
    });
    const clearPlan = useAppStore.getState().generatePickPlacePath()!;
    expect(clearPlan.valid).toBe(true);
    expect(clearPlan.obstacleDetourStrategy).toBe('clear');

    // Start playing and advance into the path (past start)
    useAppStore.getState().playPickPlacePath();
    for (let i = 0; i < 6; i++) useAppStore.getState().stepPickPlacePlayback(0.05);
    expect(useAppStore.getState().pickPlacePlaying).toBe(true);

    // Move obstacle right into the active Pick -> Place lane mid-playback!
    useAppStore.getState().setPickPlaceObstacle({
      centerWorld: [0.01, -0.18, 0.11],
      sizeM: [0.07, 0.07, 0.07],
      safetyRadiusM: 0.03,
      linkCylinderRadiusM: 0.022,
    });
    const after = useAppStore.getState();
    expect(after.pickPlacePlaying).toBe(true);
    expect(after.pickPlacePlan?.valid).toBe(true);
    expect(after.pickPlacePlan?.obstacleDetourStrategy).not.toBe('clear');
    expect(after.pickPlacePlan?.minObstacleClearanceM).toBeGreaterThanOrEqual(-0.002);
  });

  it('routes discrete IK moves smoothly around an obstacle using full link cylinders', () => {
    const manifest = validateManifest(JSON.parse(fs.readFileSync(revCManifestPath, 'utf8')));
    const built = buildPlacementsFromManifest(manifest);
    useAppStore
      .getState()
      .setCadLoaded(manifest, built.placements, built.rootIds, built.childrenByParent);
    useAppStore.getState().applyDefaultRevAJointsIfUnconfigured();
    useAppStore.getState().initDefaultIkEndEffector();
    useAppStore.getState().setIkEnabled(true);

    // Move arm to Pick position first (safe back posture)
    const r1 = useAppStore.getState().solveIkToTarget([0.2, -0.18, 0.08], { animate: false });
    expect(r1?.status).toBe('reached');

    // Command Place position straight across the default obstacle cube!
    const r2 = useAppStore.getState().solveIkToTarget([-0.18, -0.18, 0.08], {
      animate: true,
      isLiveDrag: false,
    });
    expect(r2?.blocked).toBe(false);
    expect(r2?.status).toBe('reached');
    expect(useAppStore.getState().ikTrajectory).not.toBeNull();
  });

  it('supports multi-cube obstacle CRUD, presets, shared link cylinder radius, and reactive replanning', () => {
    const manifest = validateManifest(JSON.parse(fs.readFileSync(revCManifestPath, 'utf8')));
    const built = buildPlacementsFromManifest(manifest);
    useAppStore
      .getState()
      .setCadLoaded(manifest, built.placements, built.rootIds, built.childrenByParent);
    useAppStore.getState().applyDefaultRevAJointsIfUnconfigured();
    useAppStore.getState().initDefaultIkEndEffector();
    useAppStore.getState().setMotionTab('path');

    expect(useAppStore.getState().pickPlaceObstacles).toHaveLength(1);
    const firstId = useAppStore.getState().pickPlaceObstacles[0].id;
    expect(useAppStore.getState().selectedObstacleId).toBe(firstId);

    // Add a second cube
    const c2 = useAppStore.getState().addObstacleCube();
    expect(useAppStore.getState().pickPlaceObstacles).toHaveLength(2);
    expect(useAppStore.getState().selectedObstacleId).toBe(c2.id);

    // Update second cube & select first
    useAppStore.getState().updateObstacleCube(c2.id, { safetyRadiusM: 0.03 });
    expect(
      useAppStore.getState().pickPlaceObstacles.find((o) => o.id === c2.id)?.safetyRadiusM,
    ).toBe(0.03);
    useAppStore.getState().selectObstacle(firstId);
    expect(useAppStore.getState().selectedObstacleId).toBe(firstId);
    expect(useAppStore.getState().pickPlaceObstacle.id).toBe(firstId);

    // Shared link cylinder radius applies to all cubes
    useAppStore.getState().setLinkCylinderRadiusM(0.025);
    expect(useAppStore.getState().linkCylinderRadiusM).toBe(0.025);
    for (const o of useAppStore.getState().pickPlaceObstacles) {
      expect(o.linkCylinderRadiusM).toBe(0.025);
    }

    // Generate Slalom preset and plan
    useAppStore.getState().generateObstaclePreset('slalom');
    expect(useAppStore.getState().pickPlaceObstacles).toHaveLength(2);
    expect(useAppStore.getState().pickPlacePlan?.valid).toBe(true);
    expect(useAppStore.getState().pickPlacePlan?.obstacleActive).toBe(true);

    // Move cube into path while playing -> reactive replanning across ALL enabled cubes
    useAppStore.getState().playPickPlacePath();
    useAppStore.getState().stepPickPlacePlayback(0.1);
    const activeId = useAppStore.getState().pickPlaceObstacles[0].id;
    useAppStore.getState().updateObstacleCube(activeId, {
      centerWorld: [0.0, -0.18, 0.11],
      sizeM: [0.06, 0.06, 0.07],
    });
    expect(useAppStore.getState().pickPlacePlan?.valid).toBe(true);

    // Remove single cube
    useAppStore.getState().removeObstacleCube(activeId);
    expect(useAppStore.getState().pickPlaceObstacles).toHaveLength(1);

    // Clear all cubes
    useAppStore.getState().clearAllObstacles();
    expect(useAppStore.getState().pickPlaceObstacles).toHaveLength(0);
    expect(useAppStore.getState().selectedObstacleId).toBeNull();
    expect(useAppStore.getState().pickPlacePlan?.obstacleActive).toBe(false);

    // Reset restores default single cube
    useAppStore.getState().resetPickPlaceObstacle();
    expect(useAppStore.getState().pickPlaceObstacles).toHaveLength(1);
    expect(useAppStore.getState().pickPlacePlan?.valid).toBe(true);
    expect(useAppStore.getState().pickPlacePlan?.obstacleActive).toBe(true);
  });

  it('rejects out-of-range Pick/Place points, clamps gizmo drags, and stops FK/sim/preview at the solid floor', () => {
    const manifest = validateManifest(JSON.parse(fs.readFileSync(revCManifestPath, 'utf8')));
    const built = buildPlacementsFromManifest(manifest);
    useAppStore
      .getState()
      .setCadLoaded(manifest, built.placements, built.rootIds, built.childrenByParent);
    useAppStore.getState().applyDefaultRevAJointsIfUnconfigured();
    useAppStore.getState().initDefaultIkEndEffector();
    useAppStore.getState().setMotionTab('path');

    expect(useAppStore.getState().floorSurfaceZM).toBeCloseTo(-0.01, 5);
    const origPick = [...useAppStore.getState().pickPointWorld];

    // Numeric rejection outside outer 3D sphere
    const rejFar = useAppStore.getState().setPickPointWorld([0.6, 0.0, 0.15]);
    expect(rejFar.accepted).toBe(false);
    expect(useAppStore.getState().pickPointWorld).toEqual(origPick);
    expect(useAppStore.getState().pickPlaceSafeZoneWarning).toMatch(/rejected/i);

    // Numeric rejection below solid floor
    const rejLow = useAppStore.getState().setPlacePointWorld([-0.18, -0.18, 0.01]);
    expect(rejLow.accepted).toBe(false);
    expect(useAppStore.getState().pickPlaceSafeZoneWarning).toMatch(/solid surface/i);

    // Clamped drag snaps onto nearest safe 3D sphere point
    const clampedDrag = useAppStore.getState().setPickPointWorld([0.6, -0.18, -0.02], {
      clampToSafe: true,
    });
    expect(clampedDrag.accepted).toBe(true);
    expect(clampedDrag.point[2]).toBeGreaterThanOrEqual(0.03 - 1e-4);
    expect(useAppStore.getState().pickPlaceSafeZoneWarning).toMatch(/constrained/i);

    // Restore valid Pick point clears warning
    const okPick = useAppStore.getState().setPickPointWorld([0.2, -0.18, 0.08]);
    expect(okPick.accepted).toBe(true);
    expect(useAppStore.getState().pickPlaceSafeZoneWarning).toBeNull();

    // FK manual angle stops cleanly at solid floor surface
    useAppStore.getState().setJointOutputAngleRad('J2', (95 * Math.PI) / 180);
    expect(useAppStore.getState().jointWarnings.J2).toMatch(/flat solid surface/i);
    const sAfterFk = useAppStore.getState();
    const fkAfter = computeForwardKinematics(
      sAfterFk.components,
      sAfterFk.joints,
      sAfterFk.transmissions,
    );
    const tcpAfter = computeEndEffectorWorldPose(
      sAfterFk.components,
      fkAfter.effectiveLocalTransforms,
      sAfterFk.ikEndEffector,
    )!.position;
    expect(tcpAfter[2]).toBeGreaterThanOrEqual(0.029);

    // Motor simulation stops cleanly at the solid floor surface
    useAppStore.getState().homeAllJoints();
    useAppStore.getState().setJointMotorVelocityRad('J2', (120 * 2 * Math.PI) / 60);
    useAppStore.getState().setJointRunning('J2', true);
    for (let i = 0; i < 120 && useAppStore.getState().runningJoints.J2; i++) {
      useAppStore.getState().stepSimulation(0.05);
    }
    expect(useAppStore.getState().runningJoints.J2).toBe(false);
    expect(useAppStore.getState().jointWarnings.J2).toMatch(/flat solid surface/i);

    // Limit preview clamps above solid floor without mutating real joints
    useAppStore.getState().homeAllJoints();
    const realJ2 = useAppStore.getState().joints.J2.motorAngleRad;
    useAppStore.getState().setPickPlaceLimitPreview({
      jointId: 'J2',
      bound: 'max',
      angleDeg: 110,
    });
    expect(useAppStore.getState().pickPlaceLimitPreview!.angleDeg).toBeLessThan(95);
    expect(useAppStore.getState().joints.J2.motorAngleRad).toBe(realJ2);
  });
});
