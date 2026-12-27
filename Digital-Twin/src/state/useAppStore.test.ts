import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { NodeIO } from '@gltf-transform/core';
import { beforeEach, describe, expect, it } from 'vitest';
import { buildPlacementsFromManifest, validateManifest } from '../cad/CadImportManager';
import { eulerDegToQuat, localToWorldTransform } from '../core/assembly/transforms';
import {
  computeEndEffectorWorldPose,
  computeForwardKinematics,
  computeJointOutput,
  createRevADefaultJoints,
} from '../core/kinematics/KinematicsEngine';
import { createInitialState, useAppStore } from './useAppStore';
import type { ComponentPlacement, PartLocalBounds } from '../core/types';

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
    const base = makePlacement('current_assembly/base_assembly', null, [0, 0, 0]);
    const shoulder = makePlacement('current_assembly/shoulder_assembly', null, [0, 0, 0]);
    const carrier = makePlacement('current_assembly/base_assembly/full/output_carrier', null, [0, 0, 0]);
    const m2020 = makePlacement('current_assembly/shoulder_assembly/2020_mount_new', null, [0, 0, 0]);
    const ext = makePlacement('current_assembly/shoulder_assembly/2020', null, [0, 0, 0]);
    const carrierSh = makePlacement(
      'current_assembly/shoulder_assembly/shoulder_gear/output_carrier_shoulder',
      null,
      [0, 0, 0],
    );

    const init = createInitialState();
    useAppStore.setState({
      ...init,
      components: {
        [base.id]: base,
        [shoulder.id]: shoulder,
        [carrier.id]: carrier,
        [m2020.id]: m2020,
        [ext.id]: ext,
        [carrierSh.id]: carrierSh,
      },
      joints: {
        ...init.joints,
        J1: {
          ...init.joints.J1,
          status: 'provisional',
          parentComponentId: base.id,
          childComponentId: shoulder.id,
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
    expect(init.ikSolverMode).toBe('analytical_2dof');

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

describe('Collision detection store integration (rev_A)', () => {
  const __dirname = path.dirname(fileURLToPath(import.meta.url));
  const revADir = path.resolve(__dirname, '../../public/models/current_assembly/rev_A');
  const manifestPath = path.join(revADir, 'manifest.json');
  const glbPath = path.join(revADir, 'model.glb');

  async function seedWithRealBounds() {
    const manifest = validateManifest(JSON.parse(fs.readFileSync(manifestPath, 'utf8')));
    const { placements, rootIds, childrenByParent } = buildPlacementsFromManifest(manifest);
    const io = new NodeIO();
    const doc = await io.read(glbPath);
    const localBounds: Record<string, PartLocalBounds> = {};
    for (const node of doc.getRoot().listNodes()) {
      const mesh = node.getMesh();
      if (!mesh) continue;
      let minX = Infinity, minY = Infinity, minZ = Infinity;
      let maxX = -Infinity, maxY = -Infinity, maxZ = -Infinity;
      for (const prim of mesh.listPrimitives()) {
        const pos = prim.getAttribute('POSITION');
        const arr = pos?.getArray();
        if (!arr) continue;
        for (let i = 0; i < arr.length; i += 3) {
          if (arr[i] < minX) minX = arr[i];
          if (arr[i] > maxX) maxX = arr[i];
          if (arr[i + 1] < minY) minY = arr[i + 1];
          if (arr[i + 1] > maxY) maxY = arr[i + 1];
          if (arr[i + 2] < minZ) minZ = arr[i + 2];
          if (arr[i + 2] > maxZ) maxZ = arr[i + 2];
        }
      }
      if (minX <= maxX) {
        localBounds[node.getName()] = {
          center: [(minX + maxX) * 0.5, (minY + maxY) * 0.5, (minZ + maxZ) * 0.5],
          halfExtents: [(maxX - minX) * 0.5, (maxY - minY) * 0.5, (maxZ - minZ) * 0.5],
        };
      }
    }

    const init = createInitialState();
    const defaults = createRevADefaultJoints(placements);
    useAppStore.setState({
      ...init,
      cadStatus: 'loaded',
      manifest,
      components: placements,
      partLocalBounds: localBounds,
      rootComponentIds: rootIds,
      childrenByParent,
      joints: { ...init.joints, ...defaults },
    });
    useAppStore.getState().recomputeCollisionBaseline();
  }

  it('blocks colliding FK moves and stops motor simulation in stop mode', async () => {
    const DEG = Math.PI / 180;
    await seedWithRealBounds();
    expect(useAppStore.getState().collisionReport.hasCollision).toBe(false);

    // Direct FK move to J2 = 90° (real self-collision with base) is blocked
    useAppStore.getState().setJointOutputAngleRad('J2', 90 * DEG);
    const afterDirect = useAppStore.getState();
    expect(afterDirect.collisionReport.hasCollision).toBe(true);
    expect(
      computeJointOutput(afterDirect.joints.J2, afterDirect.transmissions).outputAngleRad / DEG,
    ).toBeCloseTo(0, 4);
    expect(afterDirect.jointWarnings.J2).toMatch(/collision/i);

    // Start motor from J2 = 50° moving toward 90° -> stops on collision
    useAppStore.getState().setJointOutputAngleRad('J2', 40 * DEG);
    useAppStore.getState().setJointMotorVelocityRad('J2', 22 * 40 * DEG);
    useAppStore.getState().setJointRunning('J2', true);
    useAppStore.getState().stepSimulation(1.0); // would step to 80° (collides!)
    const afterStep = useAppStore.getState();
    expect(afterStep.runningJoints.J2).toBe(false);
    expect(afterStep.collisionReport.hasCollision).toBe(true);
  });

  it('allows warning-only motion and allows escaping out of collision in stop mode', async () => {
    const DEG = Math.PI / 180;
    await seedWithRealBounds();

    useAppStore.getState().setCollisionBehavior('warn');
    useAppStore.getState().setJointOutputAngleRad('J2', 90 * DEG);
    const warned = useAppStore.getState();
    expect(
      computeJointOutput(warned.joints.J2, warned.transmissions).outputAngleRad / DEG,
    ).toBeCloseTo(90, 4);
    expect(warned.collisionReport.hasCollision).toBe(true);

    // Switch back to stop mode and escape back to 0°
    useAppStore.getState().setCollisionBehavior('stop');
    useAppStore.getState().setJointOutputAngleRad('J2', 0);
    const escaped = useAppStore.getState();
    expect(
      computeJointOutput(escaped.joints.J2, escaped.transmissions).outputAngleRad / DEG,
    ).toBeCloseTo(0, 4);
    expect(escaped.collisionReport.hasCollision).toBe(false);
  });

  it('never blocks live hardware telemetry even in stop mode, while still flagging collision', async () => {
    const DEG = Math.PI / 180;
    await seedWithRealBounds();
    useAppStore.getState().setCollisionBehavior('stop');
    useAppStore.getState().setHardwareTargetJoint('J2');
    useAppStore.getState().setHardwareEncoderSide('output');
    useAppStore.getState().applyHardwareTelemetry({
      cumulative: 90,
      joint1: 90,
      timestamp: Date.now(),
    });
    const afterHw = useAppStore.getState();
    expect(
      computeJointOutput(afterHw.joints.J2, afterHw.transmissions).outputAngleRad / DEG,
    ).toBeCloseTo(90, 4);
    expect(afterHw.collisionReport.hasCollision).toBe(true);
  });
});
