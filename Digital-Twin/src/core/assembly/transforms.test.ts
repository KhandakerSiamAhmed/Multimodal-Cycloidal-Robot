import { describe, expect, it } from 'vitest';
import {
  computeReparentLocalTransform,
  eulerDegToQuat,
  isTransformModified,
  localToWorldTransform,
  quatToEulerDeg,
  worldToLocalTransform,
  wouldCreateCycle,
} from './transforms';
import type { ComponentPlacement, LocalTransform } from '../core/types';

function makeNode(
  id: string,
  parentId: string | null,
  local: LocalTransform,
): ComponentPlacement {
  return {
    id,
    name: id,
    parentId,
    assetNodeId: id,
    sourceType: 'manifest',
    localTransform: { position: [...local.position], rotation: [...local.rotation] },
    importedTransform: { position: [...local.position], rotation: [...local.rotation] },
    visible: true,
    locked: false,
  };
}

describe('assembly transforms', () => {
  it('round-trips euler degrees <-> quaternion', () => {
    const deg: [number, number, number] = [15, -30, 45];
    const q = eulerDegToQuat(deg);
    const back = quatToEulerDeg(q);
    for (let i = 0; i < 3; i++) {
      expect(back[i]).toBeCloseTo(deg[i], 4);
    }
  });

  it('round-trips local <-> world transform through a 3-level hierarchy', () => {
    const placements: Record<string, ComponentPlacement> = {
      root: makeNode('root', null, { position: [0.1, 0, 0.2], rotation: eulerDegToQuat([0, 0, 90]) }),
      mid: makeNode('mid', 'root', { position: [0.05, 0.02, 0], rotation: eulerDegToQuat([0, 45, 0]) }),
      leaf: makeNode('leaf', 'mid', { position: [0, 0, 0.1], rotation: eulerDegToQuat([30, 0, 0]) }),
    };

    const worldLeaf = localToWorldTransform('leaf', placements);
    const backLocal = worldToLocalTransform('mid', worldLeaf, placements);

    for (let i = 0; i < 3; i++) {
      expect(backLocal.position[i]).toBeCloseTo(placements.leaf.localTransform.position[i], 6);
    }
    const dot = backLocal.rotation.reduce(
      (sum, v, i) => sum + v * placements.leaf.localTransform.rotation[i],
      0,
    );
    expect(Math.abs(dot)).toBeCloseTo(1, 6);
  });

  it('preserves exact world pose when reparenting to a rotated/translated parent', () => {
    const placements: Record<string, ComponentPlacement> = {
      root: makeNode('root', null, { position: [0, 0, 0], rotation: [0, 0, 0, 1] }),
      a: makeNode('a', 'root', { position: [0.2, 0.1, 0], rotation: eulerDegToQuat([0, 0, 35]) }),
      b: makeNode('b', 'root', { position: [-0.15, 0.25, 0.1], rotation: eulerDegToQuat([20, -15, 70]) }),
      child: makeNode('child', 'a', { position: [0.05, 0, 0.08], rotation: eulerDegToQuat([10, 20, 0]) }),
    };

    const worldBefore = localToWorldTransform('child', placements);
    const newLocal = computeReparentLocalTransform('child', 'b', placements);
    placements.child = { ...placements.child, parentId: 'b', localTransform: newLocal };
    const worldAfter = localToWorldTransform('child', placements);

    for (let i = 0; i < 3; i++) {
      expect(worldAfter.position[i]).toBeCloseTo(worldBefore.position[i], 6);
    }
    const dot = worldAfter.rotation.reduce((s, v, i) => s + v * worldBefore.rotation[i], 0);
    expect(Math.abs(dot)).toBeCloseTo(1, 6);
  });

  it('detects self-parenting and descendant cycles', () => {
    const placements: Record<string, ComponentPlacement> = {
      root: makeNode('root', null, { position: [0, 0, 0], rotation: [0, 0, 0, 1] }),
      a: makeNode('a', 'root', { position: [0, 0, 0], rotation: [0, 0, 0, 1] }),
      b: makeNode('b', 'a', { position: [0, 0, 0], rotation: [0, 0, 0, 1] }),
      c: makeNode('c', 'root', { position: [0, 0, 0], rotation: [0, 0, 0, 1] }),
    };

    expect(wouldCreateCycle('a', 'a', placements)).toBe(true);
    expect(wouldCreateCycle('a', 'b', placements)).toBe(true);
    expect(wouldCreateCycle('root', 'b', placements)).toBe(true);
    expect(wouldCreateCycle('b', 'c', placements)).toBe(false);
    expect(wouldCreateCycle('a', null, placements)).toBe(false);
  });

  it('treats negated quaternion (q vs -q) as unmodified', () => {
    const q: [number, number, number, number] = [0.5, -0.5, 0.5, 0.5];
    const node = makeNode('p', null, { position: [1, 2, 3], rotation: q });
    expect(isTransformModified(node)).toBe(false);

    node.localTransform.rotation = [-q[0], -q[1], -q[2], -q[3]];
    expect(isTransformModified(node)).toBe(false);

    node.localTransform.position[0] += 0.001;
    expect(isTransformModified(node)).toBe(true);
  });
});
