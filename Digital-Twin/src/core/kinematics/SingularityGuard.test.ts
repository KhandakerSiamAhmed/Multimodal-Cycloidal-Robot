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
} from './KinematicsEngine';
import { computeJacobianSingularValues } from './InverseKinematicsSolver';
import {
  assessPoseSingularity,
  isEscapingSingularity,
  planSmoothIkMotion,
} from './SingularityGuard';
import type { EndEffectorConfig, JointId, Vec3 } from '../types';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const REV_B_PATH = path.resolve(__dirname, '../../../public/models/current_assembly/rev_B/manifest.json');
const REV_C_PATH = path.resolve(__dirname, '../../../public/models/current_assembly/rev_C/manifest.json');
const DEG = Math.PI / 180;

const GRIPPER_EE: EndEffectorConfig = {
  componentId: 'current_assembly/gripper_holder/gripper_mg_996_r',
  localOffset: [0, 0, 0],
};

function loadAssembly(manifestPath: string) {
  const manifest = validateManifest(JSON.parse(fs.readFileSync(manifestPath, 'utf8')));
  const { placements } = buildPlacementsFromManifest(manifest);
  const init = createInitialState();
  const transmissions = { ...init.transmissions, ...createCadDefaultTransmissions(placements) };
  const joints = { ...init.joints, ...createDefaultJointsForAssembly(placements) };
  return { placements, joints, transmissions };
}

function withMotors(
  joints: ReturnType<typeof loadAssembly>['joints'],
  motors: Partial<Record<JointId, number>>,
) {
  const next = { ...joints };
  for (const [jid, m] of Object.entries(motors) as Array<[JointId, number | undefined]>) {
    if (m !== undefined) {
      next[jid] = { ...next[jid], motorAngleRad: m };
    }
  }
  return next;
}

describe('SingularityGuard', () => {
  it('computes exact Jacobian singular values on diagonal and rank-deficient matrices', () => {
    const diag = [
      [0.3, 0, 0, 0],
      [0, 0.05, 0, 0],
      [0, 0, 0.4, 0],
    ];
    const sDiag = computeJacobianSingularValues(diag);
    expect(sDiag[0]).toBeCloseTo(0.05, 8);
    expect(sDiag[1]).toBeCloseTo(0.3, 8);
    expect(sDiag[2]).toBeCloseTo(0.4, 8);

    const rankDeficient = [
      [1, 0, 0],
      [0, 2, 0],
      [0, 0, 0],
    ];
    const sDef = computeJacobianSingularValues(rankDeficient);
    expect(sDef[0]).toBeCloseTo(0, 8);
    expect(sDef[1]).toBeCloseTo(1, 8);
    expect(sDef[2]).toBeCloseTo(2, 8);
  });

  it('classifies healthy, elbow-extension, and J1 base-axis singularities accurately on rev_C', () => {
    const { placements, joints, transmissions } = loadAssembly(REV_C_PATH);

    // Home pose on rev_C sits at elbow full extension (β = 0.00°)
    const homeAssess = assessPoseSingularity({
      placements,
      joints,
      transmissions,
      endEffector: GRIPPER_EE,
      activeJointIds: ['J1', 'J2', 'J3', 'J4'],
      lateralOffsetM: -0.00718,
    });
    expect(homeAssess.isSingular).toBe(true);
    expect(homeAssess.kind).toBe('elbow_extension');

    // Healthy bent-elbow pose is non-singular
    const healthyPlan = planSmoothIkMotion({
      placements,
      joints,
      transmissions,
      endEffector: GRIPPER_EE,
      targetPositionWorld: [0.20, -0.18, 0.24],
      solverMode: 'analytical',
      pitchMode: 'auto',
      targetPitchRad: 0,
      branchPreference: 'auto',
      preferredBranchKey: null,
      isLiveDrag: false,
    });
    expect(healthyPlan.blocked).toBe(false);
    const healthyJoints = withMotors(joints, healthyPlan.finalMotorAnglesRad!);
    const healthyAssess = assessPoseSingularity({
      placements,
      joints: healthyJoints,
      transmissions,
      endEffector: GRIPPER_EE,
      activeJointIds: ['J1', 'J2', 'J3', 'J4'],
      lateralOffsetM: -0.00718,
    });
    expect(healthyAssess.isSingular).toBe(false);
    expect(healthyAssess.kind).toBe('none');
    expect(isEscapingSingularity(homeAssess, healthyAssess)).toBe(true);

    // Base-axis singularity: TCP directly above J1 origin
    const baseAxisPlan = planSmoothIkMotion({
      placements,
      joints: healthyJoints,
      transmissions,
      endEffector: GRIPPER_EE,
      targetPositionWorld: [0.0, 0.0, 0.30],
      solverMode: 'analytical',
      pitchMode: 'auto',
      targetPitchRad: 0,
      branchPreference: 'auto',
      preferredBranchKey: healthyPlan.chosenBranchKey,
      isLiveDrag: true,
    });
    expect(baseAxisPlan.blocked).toBe(true);
    expect(baseAxisPlan.result.status).toBe('singularity_blocked');
    expect(baseAxisPlan.result.singularityKind).toBe('base_axis');
  });

  it('escapes rev_C Home (β = 0°) inward smoothly while blocking outward past max reach', () => {
    const { placements, joints, transmissions } = loadAssembly(REV_C_PATH);

    // Inward move escapes Home elbow extension smoothly
    const inward = planSmoothIkMotion({
      placements,
      joints,
      transmissions,
      endEffector: GRIPPER_EE,
      targetPositionWorld: [0.18, -0.22, 0.22],
      solverMode: 'analytical',
      pitchMode: 'auto',
      targetPitchRad: 0,
      branchPreference: 'auto',
      preferredBranchKey: null,
      isLiveDrag: false,
    });
    expect(inward.blocked).toBe(false);
    expect(inward.result.status).toBe('reached');

    // Outward move beyond max reach is blocked with warning
    const outward = planSmoothIkMotion({
      placements,
      joints,
      transmissions,
      endEffector: GRIPPER_EE,
      targetPositionWorld: [0.40, -0.50, 0.18],
      solverMode: 'analytical',
      pitchMode: 'auto',
      targetPitchRad: 0,
      branchPreference: 'auto',
      preferredBranchKey: null,
      isLiveDrag: true,
    });
    expect(outward.blocked).toBe(true);
    expect(outward.warning).toBeTruthy();
    expect(outward.finalMotorAnglesRad).toBeNull();
  });

  it('keeps auto-pitch vertical and inner-deadzone drags smooth without snapping or branch flips', () => {
    const { placements, joints, transmissions } = loadAssembly(REV_C_PATH);

    const runLiveDrag = (start: Vec3, end: Vec3, steps: number) => {
      let curJoints = joints;
      let prefKey: string | null = null;
      let maxJumpDeg = 0;
      let flips = 0;
      let blockedCount = 0;

      for (let i = 0; i <= steps; i++) {
        const f = i / steps;
        const tgt: Vec3 = [
          start[0] + (end[0] - start[0]) * f,
          start[1] + (end[1] - start[1]) * f,
          start[2] + (end[2] - start[2]) * f,
        ];
        const plan = planSmoothIkMotion({
          placements,
          joints: curJoints,
          transmissions,
          endEffector: GRIPPER_EE,
          targetPositionWorld: tgt,
          solverMode: 'analytical',
          pitchMode: 'auto',
          targetPitchRad: 0,
          branchPreference: 'auto',
          preferredBranchKey: prefKey,
          isLiveDrag: true,
        });
        if (plan.blocked) {
          blockedCount++;
          continue;
        }
        const prevFk = computeForwardKinematics(placements, curJoints, transmissions);
        const nextJoints = withMotors(curJoints, plan.finalMotorAnglesRad!);
        const nextFk = computeForwardKinematics(placements, nextJoints, transmissions);
        if (i > 0) {
          for (const jid of plan.result.activeJointIds) {
            const d = Math.abs(
              Math.atan2(
                Math.sin(nextFk.jointStates[jid].outputAngleRad - prevFk.jointStates[jid].outputAngleRad),
                Math.cos(nextFk.jointStates[jid].outputAngleRad - prevFk.jointStates[jid].outputAngleRad),
              ),
            );
            maxJumpDeg = Math.max(maxJumpDeg, d / DEG);
          }
          if (prefKey && plan.chosenBranchKey && plan.chosenBranchKey !== prefKey) {
            flips++;
          }
        }
        prefKey = plan.chosenBranchKey ?? prefKey;
        curJoints = nextJoints;
      }
      return { maxJumpDeg, flips, blockedCount };
    };

    // Vertical overhead sweep: previously snapped 36.5° -> now completely smooth & 0 flips
    const vertical = runLiveDrag([0.05, -0.05, 0.20], [0.05, -0.05, 0.58], 30);
    expect(vertical.flips).toBe(0);
    expect(vertical.maxJumpDeg).toBeLessThan(15);

    // Inner dead-zone drag: previously snapped 26.9° & hit σ=0 -> now smooth then blocks cleanly
    const inner = runLiveDrag([0.18, -0.10, 0.20], [0.01, -0.01, 0.20], 30);
    expect(inner.flips).toBe(0);
    expect(inner.maxJumpDeg).toBeLessThan(15);
    expect(inner.blockedCount).toBeGreaterThan(0);

    // Straight drag through J1 axis: previously whipped J1 90.7° -> now 0 flips & blocks
    const throughAxis = runLiveDrag([0.15, -0.002, 0.25], [-0.15, -0.002, 0.25], 30);
    expect(throughAxis.flips).toBe(0);
    expect(throughAxis.maxJumpDeg).toBeLessThan(15);
    expect(throughAxis.blockedCount).toBeGreaterThan(0);
  });

  it('finds a smooth joint-space arc when a discrete move crosses the J1 base axis', () => {
    const { placements, joints, transmissions } = loadAssembly(REV_C_PATH);
    const startPlan = planSmoothIkMotion({
      placements,
      joints,
      transmissions,
      endEffector: GRIPPER_EE,
      targetPositionWorld: [0.18, -0.02, 0.25],
      solverMode: 'analytical',
      pitchMode: 'auto',
      targetPitchRad: 0,
      branchPreference: 'auto',
      preferredBranchKey: null,
      isLiveDrag: false,
    });
    expect(startPlan.blocked).toBe(false);
    const startJoints = withMotors(joints, startPlan.finalMotorAnglesRad!);

    const arcPlan = planSmoothIkMotion({
      placements,
      joints: startJoints,
      transmissions,
      endEffector: GRIPPER_EE,
      targetPositionWorld: [-0.18, -0.02, 0.25],
      solverMode: 'analytical',
      pitchMode: 'auto',
      targetPitchRad: 0,
      branchPreference: 'auto',
      preferredBranchKey: startPlan.chosenBranchKey,
      isLiveDrag: false,
    });
    expect(arcPlan.blocked).toBe(false);
    expect(arcPlan.result.status).toBe('reached');
    expect(arcPlan.result.pathType).toBe('joint_space');
    expect(arcPlan.motorWaypoints.length).toBeGreaterThan(2);

    // Every single waypoint on the joint-space arc must be non-singular
    for (const wp of arcPlan.motorWaypoints) {
      const wpJoints = withMotors(startJoints, wp);
      const assess = assessPoseSingularity({
        placements,
        joints: wpJoints,
        transmissions,
        endEffector: GRIPPER_EE,
        activeJointIds: ['J1', 'J2', 'J3', 'J4'],
        lateralOffsetM: -0.00718,
      });
      expect(assess.isSingular).toBe(false);
    }

    const finalFk = computeForwardKinematics(
      placements,
      withMotors(startJoints, arcPlan.finalMotorAnglesRad!),
      transmissions,
    );
    const finalTcp = computeEndEffectorWorldPose(
      placements,
      finalFk.effectiveLocalTransforms,
      GRIPPER_EE,
    )!.position;
    expect(
      Math.hypot(finalTcp[0] + 0.18, finalTcp[1] + 0.02, finalTcp[2] - 0.25),
    ).toBeLessThan(0.001);
  });

  it('guards 3-DOF rev_B against singularities during live drag', () => {
    const { placements, joints, transmissions } = loadAssembly(REV_B_PATH);
    const eeB: EndEffectorConfig = { componentId: 'current_assembly/servo_horn', localOffset: [0, 0, 0] };
    const blocked = planSmoothIkMotion({
      placements,
      joints,
      transmissions,
      endEffector: eeB,
      targetPositionWorld: [0.0, 0.0, 0.30],
      solverMode: 'analytical',
      pitchMode: 'auto',
      targetPitchRad: 0,
      branchPreference: 'auto',
      preferredBranchKey: null,
      isLiveDrag: true,
    });
    expect(blocked.blocked).toBe(true);
    expect(blocked.result.status).toBe('singularity_blocked');
  });

  it('blocks IK targets below the flat solid surface safe height', () => {
    const { placements, joints, transmissions } = loadAssembly(REV_C_PATH);
    const blocked = planSmoothIkMotion({
      placements,
      joints,
      transmissions,
      endEffector: GRIPPER_EE,
      targetPositionWorld: [0.2, -0.18, 0.01],
      solverMode: 'analytical',
      pitchMode: 'auto',
      targetPitchRad: 0,
      branchPreference: 'auto',
      preferredBranchKey: null,
      isLiveDrag: false,
      floorSurfaceZM: -0.01,
    });
    expect(blocked.blocked).toBe(true);
    expect(blocked.warning).toMatch(/flat solid surface/i);
  });
});
