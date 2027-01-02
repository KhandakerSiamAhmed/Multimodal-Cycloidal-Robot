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
  applyJointAngleLimitPreview,
  DEFAULT_PICK_WORLD_M,
  DEFAULT_PLACE_WORLD_M,
  doMotorAnglesMatch,
  evaluatePickPlacePlan,
  planPickAndPlace,
} from './PickPlacePlanner';
import {
  assessArmObstacleClearance,
  DEFAULT_OBSTACLE_CUBE,
} from './ObstacleAvoidance';
import type { EndEffectorConfig, JointId, ObstacleCubeConfig, Vec3 } from '../types';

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
      // With wrist locked +90° (pointing straight UP), J4 hangs ~70.6 mm below TCP,
      // so Z = 120 mm keeps the servo_holder cleanly above the flat solid surface (-10 mm).
      { deg: 90, pick: [0.2, -0.18, 0.12], place: [-0.18, -0.18, 0.12], lift: 0.08 },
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

      const pickPt: Vec3 =
        lockDeg === 90 ? [0.2, -0.18, 0.12] : DEFAULT_PICK_WORLD_M;
      const placePt: Vec3 =
        lockDeg === 90 ? [-0.18, -0.18, 0.12] : DEFAULT_PLACE_WORLD_M;

      const plan = planPickAndPlace({
        placements: scene.placements,
        joints: startJoints,
        transmissions: scene.transmissions,
        endEffector: GRIPPER_EE,
        pickWorld: pickPt,
        placeWorld: placePt,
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

  it('enforces per-joint angle limits, reports swept jointAngleStats, and blocks infeasible or conflicting bounds', () => {
    const scene = loadRevC();
    const DEG = Math.PI / 180;

    // Wide limits around actual rev_C sweep succeed and keep every sample inside bounds
    const base = planPickAndPlace({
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
    expect(base.valid).toBe(true);
    for (const jid of ['J1', 'J2', 'J3', 'J4'] as const) {
      expect(base.jointAngleStats[jid].minDeg).toBeLessThanOrEqual(base.jointAngleStats[jid].maxDeg);
    }

    const paddedLimits = {
      J1: {
        min: (base.jointAngleStats.J1.minDeg - 5) * DEG,
        max: (base.jointAngleStats.J1.maxDeg + 5) * DEG,
      },
      J2: {
        min: (base.jointAngleStats.J2.minDeg - 5) * DEG,
        max: (base.jointAngleStats.J2.maxDeg + 5) * DEG,
      },
      J3: {
        min: (base.jointAngleStats.J3.minDeg - 5) * DEG,
        max: (base.jointAngleStats.J3.maxDeg + 5) * DEG,
      },
      J4: {
        min: (base.jointAngleStats.J4.minDeg - 5) * DEG,
        max: (base.jointAngleStats.J4.maxDeg + 5) * DEG,
      },
    };
    const bounded = planPickAndPlace({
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
      jointAngleLimits: paddedLimits,
    });
    expect(bounded.valid).toBe(true);
    for (let i = 0; i <= 24; i++) {
      const t = (bounded.totalDurationSec * i) / 24;
      const pose = evaluatePickPlacePlan(bounded, t);
      for (const jid of ['J1', 'J2', 'J3', 'J4'] as const) {
        const j = scene.joints[jid];
        const tx = scene.transmissions[j.transmissionId!];
        const outRad = (j.direction * (pose.motorAnglesRad[jid] ?? 0)) / tx.ratio + j.zeroOffset;
        expect(outRad).toBeGreaterThanOrEqual(paddedLimits[jid].min - 1e-3);
        expect(outRad).toBeLessThanOrEqual(paddedLimits[jid].max + 1e-3);
      }
    }

    // Tight J1 limit blocks the path cleanly
    const blocked = planPickAndPlace({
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
      jointAngleLimits: { J1: { min: -5 * DEG, max: 5 * DEG } },
    });
    expect(blocked.valid).toBe(false);
    expect(blocked.blocked).toBe(true);
    expect(blocked.warning).toBeTruthy();

    // Start pose outside configured path limit fails immediately with explicit warning
    const startFail = planPickAndPlace({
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
      jointAngleLimits: { J1: { min: 20 * DEG, max: 90 * DEG } },
    });
    expect(startFail.valid).toBe(false);
    expect(startFail.blocked).toBe(true);
    expect(startFail.warning).toContain('Start pose exceeds J1');

    // Disjoint Layer 4 + path limits fail cleanly
    const mechJoints = {
      ...scene.joints,
      J1: { ...scene.joints.J1, limits: { min: -30 * DEG, max: 30 * DEG } },
    };
    const conflict = planPickAndPlace({
      placements: scene.placements,
      joints: mechJoints,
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
      jointAngleLimits: { J1: { min: 60 * DEG, max: 120 * DEG } },
    });
    expect(conflict.valid).toBe(false);
    expect(conflict.warning).toContain('conflicts with joint mechanical limit');

    // Compatible intersection with Layer 4 limits passes
    const intersected = planPickAndPlace({
      placements: scene.placements,
      joints: {
        ...scene.joints,
        J1: { ...scene.joints.J1, limits: { min: -360 * DEG, max: 360 * DEG } },
      },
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
      jointAngleLimits: { J1: paddedLimits.J1 },
    });
    expect(intersected.valid).toBe(true);
  });

  it('applyJointAngleLimitPreview poses only the target joint accurately without mutating input or clamping to narrow Layer 4 limits', () => {
    const scene = loadRevC();
    const narrowed = {
      ...scene.joints,
      J2: {
        ...scene.joints.J2,
        direction: -1 as const,
        zeroOffset: (10 * Math.PI) / 180,
        limits: { min: (-15 * Math.PI) / 180, max: (15 * Math.PI) / 180 },
      },
    };
    const origJ1Motor = narrowed.J1.motorAngleRad;
    const origJ2Motor = narrowed.J2.motorAngleRad;

    // Null preview returns original reference
    expect(applyJointAngleLimitPreview(narrowed, scene.transmissions, null)).toBe(narrowed);

    // Unconfigured joint returns original reference
    const unconf = {
      ...narrowed,
      J4: { ...narrowed.J4, status: 'unconfigured' as const },
    };
    expect(
      applyJointAngleLimitPreview(unconf, scene.transmissions, {
        jointId: 'J4',
        bound: 'max',
        angleDeg: 45,
      }),
    ).toBe(unconf);

    // Previewing J2 at -90° bypasses [-15°, 15°] Layer 4 limit, respects direction/zeroOffset/ratio, leaves input untouched
    const previewed = applyJointAngleLimitPreview(narrowed, scene.transmissions, {
      jointId: 'J2',
      bound: 'min',
      angleDeg: -90,
    });
    expect(narrowed.J2.motorAngleRad).toBe(origJ2Motor);
    expect(previewed.J1.motorAngleRad).toBe(origJ1Motor);
    expect(previewed.J2.limits).toBeNull();
    const fk = computeForwardKinematics(scene.placements, previewed, scene.transmissions);
    expect((fk.jointStates.J2.outputAngleRad * 180) / Math.PI).toBeCloseTo(-90, 4);
  });

  it('doMotorAnglesMatch accounts for gearbox ratios and plans start cleanly from an IK-moved pose', () => {
    const scene = loadRevC();
    const target: Partial<Record<JointId, number>> = {
      J1: 0.5 * 11,
      J2: -0.4 * 22,
      J3: -0.3 * 22,
      J4: 0.2,
    };
    const movedJoints = {
      ...scene.joints,
      J1: { ...scene.joints.J1, motorAngleRad: target.J1! },
      J2: { ...scene.joints.J2, motorAngleRad: target.J2! },
      J3: { ...scene.joints.J3, motorAngleRad: target.J3! },
      J4: { ...scene.joints.J4, motorAngleRad: target.J4! },
    };

    expect(
      doMotorAnglesMatch(movedJoints, target, scene.transmissions, ['J1', 'J2', 'J3', 'J4']),
    ).toBe(true);

    // Slight motor drift still within 0.005 rad output tolerance (0.004 * 22 = 0.088 motor rad on J2)
    const slightDrift = {
      ...movedJoints,
      J2: { ...movedJoints.J2, motorAngleRad: target.J2! + 0.004 * 22 },
    };
    expect(
      doMotorAnglesMatch(slightDrift, target, scene.transmissions, ['J1', 'J2', 'J3', 'J4']),
    ).toBe(true);

    // Output drift > 0.005 rad fails
    const largerDrift = {
      ...movedJoints,
      J2: { ...movedJoints.J2, motorAngleRad: target.J2! + 0.02 * 22 },
    };
    expect(
      doMotorAnglesMatch(largerDrift, target, scene.transmissions, ['J1', 'J2', 'J3', 'J4']),
    ).toBe(false);

    // Plan starting from moved pose matches moved TCP at t=0, not Home [0,0,0,0]
    const movedTcp = getTcpAtMotors(scene, target);
    const plan = planPickAndPlace({
      placements: scene.placements,
      joints: movedJoints,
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
    expect(plan.valid).toBe(true);
    const t0Pose = evaluatePickPlacePlan(plan, 0);
    const t0Tcp = getTcpAtMotors(scene, t0Pose.motorAnglesRad);
    expect(
      Math.hypot(t0Tcp[0] - movedTcp[0], t0Tcp[1] - movedTcp[1], t0Tcp[2] - movedTcp[2]),
    ).toBeLessThan(0.0005);
  });

  it('modifies the trajectory to clear the default obstacle cube with full-arm safety margin', () => {
    const scene = loadRevC();
    const clearPlan = planPickAndPlace({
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
      obstacle: null,
    });
    expect(clearPlan.valid).toBe(true);
    expect(clearPlan.obstacleActive).toBe(false);
    expect(clearPlan.obstacleDetourStrategy).toBe('none');

    const obsPlan = planPickAndPlace({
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
      obstacle: DEFAULT_OBSTACLE_CUBE,
    });
    expect(obsPlan.valid).toBe(true);
    expect(obsPlan.obstacleActive).toBe(true);
    expect(obsPlan.obstacleDetourStrategy).not.toBe('none');
    expect(obsPlan.obstacleDetourStrategy).not.toBe('clear');
    expect(obsPlan.minObstacleClearanceM).not.toBeNull();
    expect(obsPlan.minObstacleClearanceM!).toBeGreaterThanOrEqual(-0.001);

    // Every evaluated trajectory sample preserves full-arm clearance from the cube
    const samples = 60;
    for (let i = 0; i <= samples; i++) {
      const ev = evaluatePickPlacePlan(obsPlan, (obsPlan.totalDurationSec * i) / samples);
      const nextJoints = { ...scene.joints };
      for (const [jid, m] of Object.entries(ev.motorAnglesRad) as Array<[JointId, number | undefined]>) {
        if (m !== undefined) nextJoints[jid] = { ...nextJoints[jid], motorAngleRad: m };
      }
      const clr = assessArmObstacleClearance(
        scene.placements,
        nextJoints,
        scene.transmissions,
        GRIPPER_EE,
        DEFAULT_OBSTACLE_CUBE,
      );
      expect(clr.armClearanceM).toBeGreaterThanOrEqual(-0.002);
    }

    // Obstacle-avoiding transit clearly diverges from unobstructed transit
    const clearTransit = clearPlan.tcpPathSamples.filter((s) => s.phase === 'transit');
    const obsTransit = obsPlan.tcpPathSamples.filter((s) => s.phase === 'transit');
    const clearMaxZ = Math.max(...clearTransit.map((s) => s.position[2]));
    const obsMaxZ = Math.max(...obsTransit.map((s) => s.position[2]));
    const clearMinY = Math.min(...clearTransit.map((s) => s.position[1]));
    const obsMinY = Math.min(...obsTransit.map((s) => s.position[1]));
    expect(Math.abs(obsMaxZ - clearMaxZ) > 0.015 || Math.abs(obsMinY - clearMinY) > 0.015).toBe(
      true,
    );
  });

  it('pushes path farther out when safetyRadiusM grows and adapts to tall side-detour cubes', () => {
    const scene = loadRevC();
    const obsSmall: ObstacleCubeConfig = {
      enabled: true,
      centerWorld: [0.01, -0.18, 0.11],
      sizeM: [0.07, 0.07, 0.07],
      safetyRadiusM: 0.015,
      linkCylinderRadiusM: 0.022,
    };
    const obsLarge: ObstacleCubeConfig = {
      enabled: true,
      centerWorld: [0.01, -0.18, 0.11],
      sizeM: [0.07, 0.07, 0.07],
      safetyRadiusM: 0.044,
      linkCylinderRadiusM: 0.022,
    };
    const pSmall = planPickAndPlace({
      placements: scene.placements,
      joints: scene.joints,
      transmissions: scene.transmissions,
      endEffector: GRIPPER_EE,
      pickWorld: DEFAULT_PICK_WORLD_M,
      placeWorld: DEFAULT_PLACE_WORLD_M,
      solverMode: 'analytical',
      pitchMode: 'auto',
      targetPitchRad: 0,
      branchPreference: 'auto',
      obstacle: obsSmall,
    });
    const pLarge = planPickAndPlace({
      placements: scene.placements,
      joints: scene.joints,
      transmissions: scene.transmissions,
      endEffector: GRIPPER_EE,
      pickWorld: DEFAULT_PICK_WORLD_M,
      placeWorld: DEFAULT_PLACE_WORLD_M,
      solverMode: 'analytical',
      pitchMode: 'auto',
      targetPitchRad: 0,
      branchPreference: 'auto',
      obstacle: obsLarge,
    });
    expect(pSmall.valid).toBe(true);
    expect(pLarge.valid).toBe(true);
    expect(pLarge.minObstacleClearanceM!).toBeGreaterThanOrEqual(-0.002);

    // 55 mm safety radius + 22 mm upper_arm cylinder genuinely intersects Home pose -> blocks cleanly
    const obsHomeHit: ObstacleCubeConfig = {
      ...obsLarge,
      safetyRadiusM: 0.055,
    };
    const pHomeHit = planPickAndPlace({
      placements: scene.placements,
      joints: scene.joints,
      transmissions: scene.transmissions,
      endEffector: GRIPPER_EE,
      pickWorld: DEFAULT_PICK_WORLD_M,
      placeWorld: DEFAULT_PLACE_WORLD_M,
      solverMode: 'analytical',
      pitchMode: 'auto',
      targetPitchRad: 0,
      branchPreference: 'auto',
      obstacle: obsHomeHit,
    });
    expect(pHomeHit.valid).toBe(false);
    expect(pHomeHit.warning).toMatch(/upper_arm.*intersects obstacle safety zone/i);

    // Tall obstacle forcing lateral swing
    const tallObstacle: ObstacleCubeConfig = {
      enabled: true,
      centerWorld: [0.01, -0.18, 0.16],
      sizeM: [0.06, 0.06, 0.24],
      safetyRadiusM: 0.025,
      linkCylinderRadiusM: 0.022,
    };
    const pTall = planPickAndPlace({
      placements: scene.placements,
      joints: scene.joints,
      transmissions: scene.transmissions,
      endEffector: GRIPPER_EE,
      pickWorld: DEFAULT_PICK_WORLD_M,
      placeWorld: DEFAULT_PLACE_WORLD_M,
      solverMode: 'analytical',
      pitchMode: 'auto',
      targetPitchRad: 0,
      branchPreference: 'auto',
      obstacle: tallObstacle,
    });
    expect(pTall.valid).toBe(true);
    expect(pTall.minObstacleClearanceM!).toBeGreaterThanOrEqual(-0.002);
  });

  it('blocks cleanly when obstacle overlaps Pick or Place and works with J4 lock & both profiles', () => {
    const scene = loadRevC();
    const onPick: ObstacleCubeConfig = {
      enabled: true,
      centerWorld: [...DEFAULT_PICK_WORLD_M],
      sizeM: [0.06, 0.06, 0.06],
      safetyRadiusM: 0.02,
      linkCylinderRadiusM: 0.022,
    };
    const pBlockedPick = planPickAndPlace({
      placements: scene.placements,
      joints: scene.joints,
      transmissions: scene.transmissions,
      endEffector: GRIPPER_EE,
      pickWorld: DEFAULT_PICK_WORLD_M,
      placeWorld: DEFAULT_PLACE_WORLD_M,
      solverMode: 'analytical',
      pitchMode: 'auto',
      targetPitchRad: 0,
      branchPreference: 'auto',
      obstacle: onPick,
    });
    expect(pBlockedPick.valid).toBe(false);
    expect(pBlockedPick.blocked).toBe(true);
    expect(pBlockedPick.warning).toMatch(/Pick point is inside obstacle safety zone/i);

    const onPlace: ObstacleCubeConfig = {
      enabled: true,
      centerWorld: [...DEFAULT_PLACE_WORLD_M],
      sizeM: [0.06, 0.06, 0.06],
      safetyRadiusM: 0.02,
      linkCylinderRadiusM: 0.022,
    };
    const pBlockedPlace = planPickAndPlace({
      placements: scene.placements,
      joints: scene.joints,
      transmissions: scene.transmissions,
      endEffector: GRIPPER_EE,
      pickWorld: DEFAULT_PICK_WORLD_M,
      placeWorld: DEFAULT_PLACE_WORLD_M,
      solverMode: 'analytical',
      pitchMode: 'auto',
      targetPitchRad: 0,
      branchPreference: 'auto',
      obstacle: onPlace,
    });
    expect(pBlockedPlace.valid).toBe(false);
    expect(pBlockedPlace.blocked).toBe(true);
    expect(pBlockedPlace.warning).toMatch(/Place point is inside obstacle safety zone/i);

    // Trapezoidal + J4 Lock 0°
    const pTrapLock = planPickAndPlace({
      placements: scene.placements,
      joints: scene.joints,
      transmissions: scene.transmissions,
      endEffector: GRIPPER_EE,
      pickWorld: DEFAULT_PICK_WORLD_M,
      placeWorld: DEFAULT_PLACE_WORLD_M,
      solverMode: 'analytical',
      pitchMode: 'fixed',
      targetPitchRad: 0,
      j4LockEnabled: true,
      j4LockedAngleDeg: 0,
      profileType: 'trapezoidal',
      branchPreference: 'auto',
      obstacle: DEFAULT_OBSTACLE_CUBE,
    });
    expect(pTrapLock.valid).toBe(true);
    expect(pTrapLock.minObstacleClearanceM!).toBeGreaterThanOrEqual(-0.002);
  });

  it('rejects Pick/Place outside safe 3D sphere or below solid floor and keeps every sampled pose above the floor', () => {
    const scene = loadRevC();

    // Outside 3D safe sphere
    const pFar = planPickAndPlace({
      placements: scene.placements,
      joints: scene.joints,
      transmissions: scene.transmissions,
      endEffector: GRIPPER_EE,
      pickWorld: [0.55, -0.18, 0.12],
      placeWorld: DEFAULT_PLACE_WORLD_M,
      solverMode: 'analytical',
      pitchMode: 'auto',
      targetPitchRad: 0,
      branchPreference: 'auto',
      floorSurfaceZM: -0.01,
    });
    expect(pFar.valid).toBe(false);
    expect(pFar.blocked).toBe(true);
    expect(pFar.warning).toMatch(/safe 3D range/i);

    // Below solid surface safe height
    const pLow = planPickAndPlace({
      placements: scene.placements,
      joints: scene.joints,
      transmissions: scene.transmissions,
      endEffector: GRIPPER_EE,
      pickWorld: DEFAULT_PICK_WORLD_M,
      placeWorld: [-0.18, -0.18, 0.01],
      solverMode: 'analytical',
      pitchMode: 'auto',
      targetPitchRad: 0,
      branchPreference: 'auto',
      floorSurfaceZM: -0.01,
    });
    expect(pLow.valid).toBe(false);
    expect(pLow.blocked).toBe(true);
    expect(pLow.warning).toMatch(/solid surface/i);

    // Valid low-level Pick & Place keeps TCP and every joint strictly above solid surface (-10 mm)
    const pValid = planPickAndPlace({
      placements: scene.placements,
      joints: scene.joints,
      transmissions: scene.transmissions,
      endEffector: GRIPPER_EE,
      pickWorld: [0.2, -0.18, 0.05],
      placeWorld: [-0.18, -0.18, 0.05],
      solverMode: 'analytical',
      pitchMode: 'auto',
      targetPitchRad: 0,
      branchPreference: 'auto',
      floorSurfaceZM: -0.01,
    });
    expect(pValid.valid).toBe(true);
    for (const s of pValid.tcpPathSamples) {
      expect(s.position[2]).toBeGreaterThanOrEqual(0.029);
      const ev = evaluatePickPlacePlan(pValid, s.timeSec);
      const posed = { ...scene.joints };
      for (const jid of pValid.activeJointIds) {
        if (ev.motorAnglesRad[jid] !== undefined) {
          posed[jid] = { ...posed[jid], motorAngleRad: ev.motorAnglesRad[jid]! };
        }
      }
      const fk = computeForwardKinematics(scene.placements, posed, scene.transmissions);
      const j3 = fk.jointWorldAxes.find((a) => a.jointId === 'J3');
      const j4 = fk.jointWorldAxes.find((a) => a.jointId === 'J4');
      if (j3) expect(j3.originWorld[2]).toBeGreaterThanOrEqual(0.049);
      if (j4) expect(j4.originWorld[2]).toBeGreaterThanOrEqual(0.027);
    }
  });
});
