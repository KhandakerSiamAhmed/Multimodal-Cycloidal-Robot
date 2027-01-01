import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { describe, expect, it } from 'vitest';
import { buildPlacementsFromManifest, validateManifest } from '../../cad/CadImportManager';
import { createInitialState } from '../../state/useAppStore';
import {
  computeEndEffectorWorldPose,
  computeForwardKinematics,
  createCadDefaultTransmissions,
  createDefaultJointsForAssembly,
} from '../kinematics/KinematicsEngine';
import {
  computeJ4GroundPitchRad,
  detectJ4AzimuthSide,
  solveJ4ForGroundPitch,
} from '../kinematics/J4OrientationLock';
import {
  DEFAULT_PICK_WORLD_M,
  DEFAULT_PLACE_WORLD_M,
  evaluatePickPlacePlan,
  planPickAndPlace,
} from './PickPlacePlanner';
import type { EndEffectorConfig, JointId, Vec3 } from '../types';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const REV_C_PATH = path.resolve(
  __dirname,
  '../../../public/models/current_assembly/rev_C/manifest.json',
);

const GRIPPER_EE: EndEffectorConfig = {
  componentId: 'current_assembly/gripper_holder/gripper_mg_996_r',
  localOffset: [0, 0, 0],
};

function loadRevC() {
  const manifest = validateManifest(JSON.parse(fs.readFileSync(REV_C_PATH, 'utf8')));
  const { placements } = buildPlacementsFromManifest(manifest);
  const init = createInitialState();
  const transmissions = { ...init.transmissions, ...createCadDefaultTransmissions(placements) };
  const joints = { ...init.joints, ...createDefaultJointsForAssembly(placements) };
  return { placements, joints, transmissions };
}

function getTcpAtMotors(
  scene: ReturnType<typeof loadRevC>,
  motors: Partial<Record<JointId, number>>,
): Vec3 {
  const nextJoints = { ...scene.joints };
  for (const [jid, m] of Object.entries(motors) as Array<[JointId, number | undefined]>) {
    if (m !== undefined) {
      nextJoints[jid] = { ...nextJoints[jid], motorAngleRad: m };
    }
  }
  const fk = computeForwardKinematics(scene.placements, nextJoints, scene.transmissions);
  const pose = computeEndEffectorWorldPose(
    scene.placements,
    fk.effectiveLocalTransforms,
    GRIPPER_EE,
  );
  return pose!.position;
}

describe('PickPlacePlanner (rev_C)', () => {
  it('plans a valid smooth Bezier pick-and-place trajectory hitting pick & place within < 1 mm with no sharp transit corner', () => {
    const scene = loadRevC();
    const plan = planPickAndPlace({
      placements: scene.placements,
      joints: scene.joints,
      transmissions: scene.transmissions,
      endEffector: GRIPPER_EE,
      pickWorld: DEFAULT_PICK_WORLD_M,
      placeWorld: DEFAULT_PLACE_WORLD_M,
      liftHeightM: 0.08,
      dwellSec: 0.35,
      returnToApproach: true,
      solverMode: 'analytical',
      pitchMode: 'auto',
      targetPitchRad: 0,
      branchPreference: 'auto',
    });

    expect(plan.valid).toBe(true);
    expect(plan.blocked).toBe(false);
    expect(plan.failedPhase).toBeNull();
    expect(plan.warning).toBeNull();
    expect(plan.segments.map((s) => s.phase)).toEqual([
      'approach_pick',
      'descend_pick',
      'pick_dwell',
      'transit',
      'place_dwell',
      'retreat_place',
    ]);
    expect(plan.totalDurationSec).toBeGreaterThan(2.0);
    expect(plan.totalTcpDistanceM).toBeGreaterThan(0.5);
    expect(plan.tcpPathSamples.length).toBeGreaterThan(20);
    expect(plan.peakOutputJerkRadPerSec3).toBeGreaterThan(0);
    expect(plan.peakOutputJerkRadPerSec3).toBeLessThanOrEqual(5.5);

    // Smooth curve check along Bezier transit (no sharp /\ tent vertex!)
    const transitPts = plan.tcpPathSamples
      .filter((s) => s.phase === 'transit')
      .map((s) => s.position);
    expect(transitPts.length).toBeGreaterThan(10);
    let maxTurnDeg = 0;
    for (let i = 1; i < transitPts.length - 1; i++) {
      const a = transitPts[i - 1];
      const b = transitPts[i];
      const c = transitPts[i + 1];
      const v1 = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
      const v2 = [c[0] - b[0], c[1] - b[1], c[2] - b[2]];
      const l1 = Math.hypot(v1[0], v1[1], v1[2]);
      const l2 = Math.hypot(v2[0], v2[1], v2[2]);
      if (l1 < 1e-4 || l2 < 1e-4) continue;
      const cos = Math.max(-1, Math.min(1, (v1[0] * v2[0] + v1[1] * v2[1] + v1[2] * v2[2]) / (l1 * l2)));
      const deg = (Math.acos(cos) * 180) / Math.PI;
      if (deg > maxTurnDeg) maxTurnDeg = deg;
    }
    expect(maxTurnDeg).toBeLessThan(20);

    const pickDwell = plan.segments.find((s) => s.phase === 'pick_dwell')!;
    const placeDwell = plan.segments.find((s) => s.phase === 'place_dwell')!;

    const atPick = evaluatePickPlacePlan(plan, pickDwell.startTimeSec + 0.1);
    const tcpPick = getTcpAtMotors(scene, atPick.motorAnglesRad);
    expect(
      Math.hypot(
        tcpPick[0] - DEFAULT_PICK_WORLD_M[0],
        tcpPick[1] - DEFAULT_PICK_WORLD_M[1],
        tcpPick[2] - DEFAULT_PICK_WORLD_M[2],
      ),
    ).toBeLessThan(0.001);

    const atPlace = evaluatePickPlacePlan(plan, placeDwell.startTimeSec + 0.1);
    const tcpPlace = getTcpAtMotors(scene, atPlace.motorAnglesRad);
    expect(
      Math.hypot(
        tcpPlace[0] - DEFAULT_PLACE_WORLD_M[0],
        tcpPlace[1] - DEFAULT_PLACE_WORLD_M[1],
        tcpPlace[2] - DEFAULT_PLACE_WORLD_M[2],
      ),
    ).toBeLessThan(0.001);

    // Continuity check across entire timeline (no sudden joint jumps)
    const dt = 0.02;
    let prev = evaluatePickPlacePlan(plan, 0).motorAnglesRad;
    for (let t = dt; t <= plan.totalDurationSec; t += dt) {
      const curr = evaluatePickPlacePlan(plan, t).motorAnglesRad;
      for (const jid of plan.activeJointIds) {
        const txId = scene.joints[jid].transmissionId!;
        const ratio = scene.transmissions[txId].ratio;
        const dOut = Math.abs((curr[jid] ?? 0) - (prev[jid] ?? 0)) / ratio;
        expect(dOut).toBeLessThan(0.06); // < 3.5 deg per 20 ms tick
      }
      prev = curr;
    }
  });

  it('plans a smooth singularity-free transit across the J1 base axis', () => {
    const scene = loadRevC();
    const pick: Vec3 = [0.2, 0.0, 0.08];
    const place: Vec3 = [-0.2, 0.0, 0.08];
    const plan = planPickAndPlace({
      placements: scene.placements,
      joints: scene.joints,
      transmissions: scene.transmissions,
      endEffector: GRIPPER_EE,
      pickWorld: pick,
      placeWorld: place,
      liftHeightM: 0.08,
      dwellSec: 0.2,
      returnToApproach: true,
      solverMode: 'analytical',
      pitchMode: 'auto',
      targetPitchRad: 0,
      branchPreference: 'auto',
    });

    expect(plan.valid).toBe(true);
    expect(plan.blocked).toBe(false);
    const transit = plan.segments.find((s) => s.phase === 'transit')!;
    expect(transit.pathType).toBe('joint_space');
  });

  it('preserves J4 ground-angle lock (-90°) along sampled trajectory poses', () => {
    const scene = loadRevC();
    const lockSol = solveJ4ForGroundPitch(
      scene.placements,
      scene.joints,
      scene.transmissions,
      (-90 * Math.PI) / 180,
    );
    expect(lockSol).not.toBeNull();
    const lockedStartJoints = {
      ...scene.joints,
      J4: { ...scene.joints.J4, motorAngleRad: lockSol!.motorAngleRad },
    };

    const plan = planPickAndPlace({
      placements: scene.placements,
      joints: lockedStartJoints,
      transmissions: scene.transmissions,
      endEffector: GRIPPER_EE,
      pickWorld: [0.18, -0.18, 0.14],
      placeWorld: [0.14, -0.22, 0.14],
      liftHeightM: 0.06,
      dwellSec: 0.2,
      returnToApproach: true,
      solverMode: 'analytical',
      pitchMode: 'fixed',
      targetPitchRad: (-90 * Math.PI) / 180,
      branchPreference: 'auto',
      j4LockEnabled: true,
      j4LockedAngleDeg: -90,
    });

    expect(plan.valid).toBe(true);
    for (let i = 0; i <= 20; i++) {
      const t = (plan.totalDurationSec * i) / 20;
      const pose = evaluatePickPlacePlan(plan, t);
      const nextJoints = { ...scene.joints };
      for (const jid of plan.activeJointIds) {
        const m = pose.motorAnglesRad[jid];
        if (m !== undefined) nextJoints[jid] = { ...nextJoints[jid], motorAngleRad: m };
      }
      const side = detectJ4AzimuthSide(scene.placements, nextJoints, scene.transmissions);
      const gndRad = computeJ4GroundPitchRad(
        scene.placements,
        nextJoints,
        scene.transmissions,
        undefined,
        side,
      )!;
      expect((gndRad * 180) / Math.PI).toBeCloseTo(-90, 0);
    }
  });

  it('blocks unreachable pick targets with a clear failedPhase and warning', () => {
    const scene = loadRevC();
    const plan = planPickAndPlace({
      placements: scene.placements,
      joints: scene.joints,
      transmissions: scene.transmissions,
      endEffector: GRIPPER_EE,
      pickWorld: [0.6, 0.0, 0.08],
      placeWorld: DEFAULT_PLACE_WORLD_M,
      liftHeightM: 0.08,
      dwellSec: 0.3,
      returnToApproach: true,
      solverMode: 'analytical',
      pitchMode: 'auto',
      targetPitchRad: 0,
      branchPreference: 'auto',
    });

    expect(plan.valid).toBe(false);
    expect(plan.blocked).toBe(true);
    expect(plan.failedPhase).toBe('approach_pick');
    expect(plan.warning).toBeTruthy();
    expect(plan.warning!.toLowerCase()).toContain('approach pick');
  });

  it('plans valid J4-locked trajectories across [0, -90, 90] deg (default) and [120, 180, -180] deg (interior) and overrides numerical_dls', () => {
    const scene = loadRevC();
    const wrapDiffDeg = (a: number, b: number) => {
      const r = ((a - b) * Math.PI) / 180;
      return Math.abs((Math.atan2(Math.sin(r), Math.cos(r)) * 180) / Math.PI);
    };

    const cases: Array<{ deg: number; pick: Vec3; place: Vec3; lift: number }> = [
      { deg: 0, pick: DEFAULT_PICK_WORLD_M, place: DEFAULT_PLACE_WORLD_M, lift: 0.08 },
      { deg: -90, pick: DEFAULT_PICK_WORLD_M, place: DEFAULT_PLACE_WORLD_M, lift: 0.08 },
      { deg: 90, pick: DEFAULT_PICK_WORLD_M, place: DEFAULT_PLACE_WORLD_M, lift: 0.08 },
      { deg: 120, pick: [0.15, -0.14, 0.12], place: [-0.14, -0.14, 0.12], lift: 0.06 },
      { deg: 180, pick: [0.15, -0.14, 0.12], place: [-0.14, -0.14, 0.12], lift: 0.06 },
      { deg: -180, pick: [0.15, -0.14, 0.12], place: [-0.14, -0.14, 0.12], lift: 0.06 },
    ];

    for (const c of cases) {
      const lockSol = solveJ4ForGroundPitch(
        scene.placements,
        scene.joints,
        scene.transmissions,
        (c.deg * Math.PI) / 180,
      );
      expect(lockSol).not.toBeNull();
      const lockedStartJoints = {
        ...scene.joints,
        J4: { ...scene.joints.J4, motorAngleRad: lockSol!.motorAngleRad },
      };

      const plan = planPickAndPlace({
        placements: scene.placements,
        joints: lockedStartJoints,
        transmissions: scene.transmissions,
        endEffector: GRIPPER_EE,
        pickWorld: c.pick,
        placeWorld: c.place,
        liftHeightM: c.lift,
        dwellSec: 0.25,
        returnToApproach: true,
        solverMode: 'numerical_dls',
        pitchMode: 'auto',
        targetPitchRad: 0,
        branchPreference: 'auto',
        j4LockEnabled: true,
        j4LockedAngleDeg: c.deg,
      });

      expect(plan.valid, `lock ${c.deg}° failed: ${plan.warning}`).toBe(true);
      expect(plan.blocked).toBe(false);

      const approachSeg = plan.segments.find((s) => s.phase === 'approach_pick')!;
      for (let i = 0; i <= 16; i++) {
        const t = (plan.totalDurationSec * i) / 16;
        // During front->back entry, ±90° is invariant; horizontal/tilted angles switch sign cleanly onto 'back'
        if (Math.abs(Math.abs(c.deg) - 90) > 1 && t < approachSeg.endTimeSec - 1e-4) {
          continue;
        }
        const pose = evaluatePickPlacePlan(plan, t);
        const nextJoints = { ...lockedStartJoints };
        for (const jid of plan.activeJointIds) {
          const m = pose.motorAnglesRad[jid];
          if (m !== undefined) nextJoints[jid] = { ...nextJoints[jid], motorAngleRad: m };
        }
        const side = detectJ4AzimuthSide(scene.placements, nextJoints, scene.transmissions);
        const gndDeg =
          (computeJ4GroundPitchRad(
            scene.placements,
            nextJoints,
            scene.transmissions,
            undefined,
            side,
          )! *
            180) /
          Math.PI;
        expect(wrapDiffDeg(gndDeg, c.deg), `lock ${c.deg}° at t=${t.toFixed(2)}`).toBeLessThan(0.5);
      }
    }
  });

  it('enforces J3 upside and J2 motor in back across auto, -90°, 0°, and +90° Pick & Place paths', async () => {
    const { computePostFkWorldMatrix } = await import('../kinematics/KinematicsEngine');
    const THREE = await import('three');
    const scene = loadRevC();

    for (const [label, lockDeg] of [
      ['auto', null],
      ['-90', -90],
      ['0', 0],
      ['90', 90],
    ] as const) {
      let startJoints = scene.joints;
      if (lockDeg !== null) {
        const ls = solveJ4ForGroundPitch(
          scene.placements,
          scene.joints,
          scene.transmissions,
          (lockDeg * Math.PI) / 180,
        )!;
        startJoints = {
          ...scene.joints,
          J4: { ...scene.joints.J4, motorAngleRad: ls.motorAngleRad },
        };
      }

      const plan = planPickAndPlace({
        placements: scene.placements,
        joints: startJoints,
        transmissions: scene.transmissions,
        endEffector: GRIPPER_EE,
        pickWorld: DEFAULT_PICK_WORLD_M,
        placeWorld: DEFAULT_PLACE_WORLD_M,
        liftHeightM: 0.08,
        dwellSec: 0.25,
        returnToApproach: true,
        solverMode: 'analytical',
        pitchMode: lockDeg !== null ? 'fixed' : 'auto',
        targetPitchRad: lockDeg !== null ? (lockDeg * Math.PI) / 180 : 0,
        branchPreference: 'auto',
        j4LockEnabled: lockDeg !== null,
        j4LockedAngleDeg: lockDeg ?? 0,
        enforceSafePosture: true,
      });

      expect(plan.valid, `${label}: ${plan.warning}`).toBe(true);

      // Check every sampled pose after leaving Home (approach_pick end onward)
      const approachSeg = plan.segments.find((s) => s.phase === 'approach_pick')!;
      for (let i = 0; i <= 24; i++) {
        const t = (plan.totalDurationSec * i) / 24;
        const pose = evaluatePickPlacePlan(plan, t);
        const nj = { ...startJoints };
        for (const jid of plan.activeJointIds) {
          const m = pose.motorAnglesRad[jid];
          if (m !== undefined) nj[jid] = { ...nj[jid], motorAngleRad: m };
        }
        const fk = computeForwardKinematics(scene.placements, nj, scene.transmissions);
        const p2 = new THREE.Vector3(...fk.jointWorldAxes.find((a) => a.jointId === 'J2')!.originWorld);
        const p3 = new THREE.Vector3(...fk.jointWorldAxes.find((a) => a.jointId === 'J3')!.originWorld);
        const p4 = new THREE.Vector3(...fk.jointWorldAxes.find((a) => a.jointId === 'J4')!.originWorld);
        const pJ2Mot = new THREE.Vector3().setFromMatrixPosition(
          computePostFkWorldMatrix('current_assembly/shoulder_assembly/motor_assembly', scene.placements, fk.effectiveLocalTransforms),
        );
        const pJ3Mot = new THREE.Vector3().setFromMatrixPosition(
          computePostFkWorldMatrix('current_assembly/j_3_motor', scene.placements, fk.effectiveLocalTransforms),
        );
        const pGrip = new THREE.Vector3().setFromMatrixPosition(
          computePostFkWorldMatrix('current_assembly/gripper_holder/gripper_mg_996_r', scene.placements, fk.effectiveLocalTransforms),
        );
        const pJ3Gear = new THREE.Vector3().setFromMatrixPosition(
          computePostFkWorldMatrix('current_assembly/j_3_gear/j_3_output_carrier', scene.placements, fk.effectiveLocalTransforms),
        );

        // J3 never dips near floor (even during Home -> Approach overhead arc)
        expect(p3.z, `${label} t=${t.toFixed(2)} J3 Z`).toBeGreaterThan(0.08);
        // J3 motor always clears J2 motor
        if (t >= approachSeg.endTimeSec - 1e-4) {
          expect(detectJ4AzimuthSide(scene.placements, nj, scene.transmissions)).toBe('back');
          expect(p3.z, `${label} t=${t.toFixed(2)} J3 above J4`).toBeGreaterThan(p4.z);
          expect(pJ3Mot.distanceTo(pJ2Mot), `${label} t=${t.toFixed(2)} d(J3m,J2m)`).toBeGreaterThan(0.12);
          const uTgt = new THREE.Vector3(p4.x, p4.y, 0).normalize();
          expect(pJ2Mot.clone().sub(p2).dot(uTgt), `${label} t=${t.toFixed(2)} J2 motor behind`).toBeLessThan(0);
          if (lockDeg !== 90) {
            expect(pGrip.distanceTo(pJ3Gear), `${label} t=${t.toFixed(2)} d(grip,J3)`).toBeGreaterThan(0.10);
          }
        }
      }
    }
  });

  it('plans trapezoidal Pick & Place trajectories and computes exact per-motor RPM stats for both profiles', () => {
    const scene = loadRevC();
    const sCurve = planPickAndPlace({
      placements: scene.placements,
      joints: scene.joints,
      transmissions: scene.transmissions,
      endEffector: GRIPPER_EE,
      pickWorld: DEFAULT_PICK_WORLD_M,
      placeWorld: DEFAULT_PLACE_WORLD_M,
      liftHeightM: 0.08,
      dwellSec: 0.3,
      returnToApproach: true,
      solverMode: 'analytical',
      pitchMode: 'auto',
      targetPitchRad: 0,
      branchPreference: 'auto',
      profileType: 'scurve',
    });

    const trap = planPickAndPlace({
      placements: scene.placements,
      joints: scene.joints,
      transmissions: scene.transmissions,
      endEffector: GRIPPER_EE,
      pickWorld: DEFAULT_PICK_WORLD_M,
      placeWorld: DEFAULT_PLACE_WORLD_M,
      liftHeightM: 0.08,
      dwellSec: 0.3,
      returnToApproach: true,
      solverMode: 'analytical',
      pitchMode: 'auto',
      targetPitchRad: 0,
      branchPreference: 'auto',
      profileType: 'trapezoidal',
    });

    expect(sCurve.valid).toBe(true);
    expect(trap.valid).toBe(true);
    expect(sCurve.profileType).toBe('scurve');
    expect(trap.profileType).toBe('trapezoidal');
    expect(trap.peakOutputJerkRadPerSec3).toBe(0);
    expect(Number.isFinite(trap.totalDurationSec)).toBe(true);
    expect(trap.totalDurationSec).toBeLessThan(sCurve.totalDurationSec);

    // Zero RPM at endpoints and during dwells
    expect(evaluatePickPlacePlan(trap, 0).motorRpm.J1).toBe(0);
    expect(evaluatePickPlacePlan(trap, trap.totalDurationSec).motorRpm.J2).toBe(0);
    const dwellSeg = trap.segments.find((s) => s.phase === 'pick_dwell')!;
    const dwellEval = evaluatePickPlacePlan(trap, dwellSeg.startTimeSec + 0.1);
    expect(dwellEval.motorRpm.J1).toBe(0);
    expect(dwellEval.motorRpm.J2).toBe(0);

    // Every active motor has valid finite min/max/peak RPM
    for (const plan of [sCurve, trap]) {
      for (const jid of ['J1', 'J2', 'J3', 'J4'] as const) {
        const st = plan.motorRpmStats[jid];
        expect(Number.isFinite(st.minRpm)).toBe(true);
        expect(Number.isFinite(st.maxRpm)).toBe(true);
        expect(st.minRpm).toBeLessThanOrEqual(st.maxRpm);
        expect(st.peakAbsRpm).toBeGreaterThan(0);
      }
      // 22:1 gearbox joints (J2/J3) show higher motor RPM than direct-drive 1:1 wrist (J4)
      expect(plan.motorRpmStats.J2.peakAbsRpm).toBeGreaterThan(plan.motorRpmStats.J4.peakAbsRpm);
    }
  });

  it('uses a smooth Bezier curve on return approach from Place and enforces per-motor RPM limits', () => {
    const scene = loadRevC();
    const first = planPickAndPlace({
      placements: scene.placements,
      joints: scene.joints,
      transmissions: scene.transmissions,
      endEffector: GRIPPER_EE,
      pickWorld: DEFAULT_PICK_WORLD_M,
      placeWorld: DEFAULT_PLACE_WORLD_M,
      liftHeightM: 0.08,
      dwellSec: 0.25,
      returnToApproach: true,
      solverMode: 'analytical',
      pitchMode: 'auto',
      targetPitchRad: 0,
      branchPreference: 'auto',
    });
    expect(first.valid).toBe(true);

    // Start second run from Place Retreat (already in back:dn posture)
    const endPose = evaluatePickPlacePlan(first, first.totalDurationSec);
    const placeJoints = { ...scene.joints };
    for (const jid of first.activeJointIds) {
      const m = endPose.motorAnglesRad[jid];
      if (m !== undefined) placeJoints[jid] = { ...placeJoints[jid], motorAngleRad: m };
    }

    const ret = planPickAndPlace({
      placements: scene.placements,
      joints: placeJoints,
      transmissions: scene.transmissions,
      endEffector: GRIPPER_EE,
      pickWorld: DEFAULT_PICK_WORLD_M,
      placeWorld: DEFAULT_PLACE_WORLD_M,
      liftHeightM: 0.08,
      dwellSec: 0.25,
      returnToApproach: true,
      solverMode: 'analytical',
      pitchMode: 'auto',
      targetPitchRad: 0,
      branchPreference: 'auto',
    });
    expect(ret.valid).toBe(true);
    expect(ret.segments.map((s) => s.phase)).toEqual([
      'approach_pick',
      'pick_dwell',
      'transit',
      'place_dwell',
      'retreat_place',
    ]);

    // Check smooth return approach curvature
    const appPts = ret.tcpPathSamples
      .filter((s) => s.phase === 'approach_pick')
      .map((s) => s.position);
    let maxTurn = 0;
    for (let i = 1; i < appPts.length - 1; i++) {
      const a = appPts[i - 1], b = appPts[i], c = appPts[i + 1];
      const v1 = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
      const v2 = [c[0] - b[0], c[1] - b[1], c[2] - b[2]];
      const l1 = Math.hypot(v1[0], v1[1], v1[2]);
      const l2 = Math.hypot(v2[0], v2[1], v2[2]);
      if (l1 < 1e-4 || l2 < 1e-4) continue;
      const cos = Math.max(-1, Math.min(1, (v1[0] * v2[0] + v1[1] * v2[1] + v1[2] * v2[2]) / (l1 * l2)));
      maxTurn = Math.max(maxTurn, (Math.acos(cos) * 180) / Math.PI);
    }
    expect(maxTurn).toBeLessThan(25);

    // Strict per-motor RPM limits enforced on BOTH S-Curve and Trapezoidal
    const tightLimits = { J1: 45, J2: 80, J3: 60, J4: 15 };
    for (const profileType of ['scurve', 'trapezoidal'] as const) {
      const limited = planPickAndPlace({
        placements: scene.placements,
        joints: scene.joints,
        transmissions: scene.transmissions,
        endEffector: GRIPPER_EE,
        pickWorld: DEFAULT_PICK_WORLD_M,
        placeWorld: DEFAULT_PLACE_WORLD_M,
        liftHeightM: 0.08,
        dwellSec: 0.25,
        returnToApproach: true,
        solverMode: 'analytical',
        pitchMode: 'auto',
        targetPitchRad: 0,
        branchPreference: 'auto',
        profileType,
        motorMaxRpmLimits: tightLimits,
      });
      expect(limited.valid).toBe(true);
      for (const jid of ['J1', 'J2', 'J3', 'J4'] as const) {
        expect(
          limited.motorRpmStats[jid].peakAbsRpm,
          `${profileType} ${jid} exceeded limit`,
        ).toBeLessThanOrEqual(tightLimits[jid] + 0.5);
      }
      expect(limited.totalDurationSec).toBeGreaterThan(first.totalDurationSec * 0.8);
    }
  });
});
