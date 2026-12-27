import { beforeEach, describe, expect, it } from 'vitest';
import { eulerDegToQuat, localToWorldTransform } from '../core/assembly/transforms';
import { computeJointOutput } from '../core/kinematics/KinematicsEngine';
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
