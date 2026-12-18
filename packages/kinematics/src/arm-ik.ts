import { forwardKinematics, type SerialChain } from './fk.js';
import { clamp, wrapAngle, type Vec3 } from './math.js';

export interface ArticulatedArmDims {
  readonly baseHeight: number;
  readonly upperArm: number;
  readonly forearm: number;
  readonly toolLength: number;
}

export interface ScaraDims {
  readonly baseHeight: number;
  readonly link1: number;
  readonly link2: number;
}

export interface ArmIkResult {
  readonly angles: readonly number[];
  readonly reachable: boolean;
}

export function create4DofArmChain(dims: ArticulatedArmDims): SerialChain {
  return {
    name: 'arm_4dof',
    joints: [
      {
        name: 'base_yaw',
        type: 'revolute',
        originXyz: { x: 0, y: 0, z: dims.baseHeight },
        originRpy: { x: 0, y: 0, z: 0 },
        axis: { x: 0, y: 0, z: 1 },
        limit: { lower: -Math.PI, upper: Math.PI, velocity: 3.0, effort: 20 },
      },
      {
        name: 'shoulder_pitch',
        type: 'revolute',
        originXyz: { x: 0, y: 0, z: 0 },
        originRpy: { x: 0, y: 0, z: 0 },
        axis: { x: 0, y: 1, z: 0 },
        limit: { lower: -1.8, upper: 1.8, velocity: 3.0, effort: 20 },
      },
      {
        name: 'elbow_pitch',
        type: 'revolute',
        originXyz: { x: dims.upperArm, y: 0, z: 0 },
        originRpy: { x: 0, y: 0, z: 0 },
        axis: { x: 0, y: 1, z: 0 },
        limit: { lower: -2.4, upper: 2.4, velocity: 3.5, effort: 15 },
      },
      {
        name: 'wrist_pitch',
        type: 'revolute',
        originXyz: { x: dims.forearm, y: 0, z: 0 },
        originRpy: { x: 0, y: 0, z: 0 },
        axis: { x: 0, y: 1, z: 0 },
        limit: { lower: -2.2, upper: 2.2, velocity: 4.0, effort: 10 },
      },
    ],
    toolOffset: { x: dims.toolLength, y: 0, z: 0 },
  };
}

export function create5DofArmChain(dims: ArticulatedArmDims): SerialChain {
  const base = create4DofArmChain(dims);
  return {
    name: 'arm_5dof',
    joints: [
      ...base.joints,
      {
        name: 'wrist_roll',
        type: 'revolute',
        originXyz: { x: 0, y: 0, z: 0 },
        originRpy: { x: 0, y: 0, z: 0 },
        axis: { x: 1, y: 0, z: 0 },
        limit: { lower: -Math.PI, upper: Math.PI, velocity: 5.0, effort: 8 },
      },
    ],
    toolOffset: base.toolOffset,
  };
}

export function create6DofArmChain(dims: ArticulatedArmDims): SerialChain {
  const base = create5DofArmChain(dims);
  return {
    name: 'arm_6dof',
    joints: [
      ...base.joints,
      {
        name: 'wrist_yaw',
        type: 'revolute',
        originXyz: { x: 0, y: 0, z: 0 },
        originRpy: { x: 0, y: 0, z: 0 },
        axis: { x: 0, y: 0, z: 1 },
        limit: { lower: -Math.PI, upper: Math.PI, velocity: 5.0, effort: 8 },
      },
    ],
    toolOffset: base.toolOffset,
  };
}

export function createScaraChain(dims: ScaraDims): SerialChain {
  return {
    name: 'scara',
    joints: [
      {
        name: 'shoulder_yaw',
        type: 'revolute',
        originXyz: { x: 0, y: 0, z: dims.baseHeight },
        originRpy: { x: 0, y: 0, z: 0 },
        axis: { x: 0, y: 0, z: 1 },
        limit: { lower: -2.6, upper: 2.6, velocity: 4.0, effort: 20 },
      },
      {
        name: 'elbow_yaw',
        type: 'revolute',
        originXyz: { x: dims.link1, y: 0, z: 0 },
        originRpy: { x: 0, y: 0, z: 0 },
        axis: { x: 0, y: 0, z: 1 },
        limit: { lower: -2.6, upper: 2.6, velocity: 4.0, effort: 15 },
      },
      {
        name: 'z_slide',
        type: 'prismatic',
        originXyz: { x: dims.link2, y: 0, z: 0 },
        originRpy: { x: 0, y: 0, z: 0 },
        axis: { x: 0, y: 0, z: 1 },
        limit: { lower: -0.25, upper: 0.05, velocity: 0.5, effort: 30 },
      },
      {
        name: 'tool_yaw',
        type: 'revolute',
        originXyz: { x: 0, y: 0, z: 0 },
        originRpy: { x: 0, y: 0, z: 0 },
        axis: { x: 0, y: 0, z: 1 },
        limit: { lower: -Math.PI, upper: Math.PI, velocity: 6.0, effort: 8 },
      },
    ],
    toolOffset: { x: 0, y: 0, z: 0 },
  };
}

/**
 * Closed-form IK for the 4-DOF articulated arm given target position and
 * desired tool pitch `pitchRad` (0 = horizontal, +pi/2 = pointing down).
 */
export function solve4DofArmIk(
  target: Vec3,
  pitchRad: number,
  dims: ArticulatedArmDims,
  elbowUp = true,
): ArmIkResult {
  const q1 = Math.atan2(target.y, target.x);
  const rTotal = Math.hypot(target.x, target.y);
  const zRel = target.z - dims.baseHeight;

  // In Y-pitch chain, tool +X points along (cos(phi), 0, -sin(phi))
  const rw = rTotal - dims.toolLength * Math.cos(pitchRad);
  const zwDown = -zRel - dims.toolLength * Math.sin(pitchRad);

  const minReach = Math.abs(dims.upperArm - dims.forearm) + 1e-6;
  const maxReach = dims.upperArm + dims.forearm - 1e-6;
  const dRaw = Math.hypot(rw, zwDown);
  const reachable2Link = dRaw >= minReach && dRaw <= maxReach;
  const d = clamp(dRaw, minReach, maxReach);

  const scale = dRaw > 1e-9 ? d / dRaw : 1;
  const rwClamped = rw * scale;
  const zwClamped = zwDown * scale;

  const cosElbow = clamp(
    (d * d - dims.upperArm * dims.upperArm - dims.forearm * dims.forearm) /
      (2 * dims.upperArm * dims.forearm),
    -1,
    1,
  );
  const q3 = (elbowUp ? 1 : -1) * Math.acos(cosElbow);
  const alpha = Math.atan2(zwClamped, rwClamped);
  const beta = Math.atan2(
    dims.forearm * Math.sin(q3),
    dims.upperArm + dims.forearm * Math.cos(q3),
  );
  const q2 = alpha - beta;
  const q4 = wrapAngle(pitchRad - (q2 + q3));

  const chain = create4DofArmChain(dims);
  const j0 = chain.joints[0]?.limit ?? { lower: -Math.PI, upper: Math.PI };
  const j1 = chain.joints[1]?.limit ?? { lower: -Math.PI, upper: Math.PI };
  const j2 = chain.joints[2]?.limit ?? { lower: -Math.PI, upper: Math.PI };
  const j3 = chain.joints[3]?.limit ?? { lower: -Math.PI, upper: Math.PI };

  const inLimits =
    q1 >= j0.lower &&
    q1 <= j0.upper &&
    q2 >= j1.lower &&
    q2 <= j1.upper &&
    q3 >= j2.lower &&
    q3 <= j2.upper &&
    q4 >= j3.lower &&
    q4 <= j3.upper;

  return {
    angles: [
      clamp(q1, j0.lower, j0.upper),
      clamp(q2, j1.lower, j1.upper),
      clamp(q3, j2.lower, j2.upper),
      clamp(q4, j3.lower, j3.upper),
    ],
    reachable: reachable2Link && inLimits,
  };
}

/** Closed-form IK for the 5-DOF articulated arm (4-DOF + wrist roll). */
export function solve5DofArmIk(
  target: Vec3,
  pitchRad: number,
  rollRad: number,
  dims: ArticulatedArmDims,
  elbowUp = true,
): ArmIkResult {
  const four = solve4DofArmIk(target, pitchRad, dims, elbowUp);
  const q5 = wrapAngle(rollRad);
  return {
    angles: [...four.angles, q5],
    reachable: four.reachable,
  };
}

/** Closed-form IK for the 4-DOF SCARA arm (XY + Z slide + tool yaw). */
export function solveScaraIk(
  target: Vec3,
  toolYawRad: number,
  dims: ScaraDims,
  elbowRight = true,
): ArmIkResult {
  const minReach = Math.abs(dims.link1 - dims.link2) + 1e-6;
  const maxReach = dims.link1 + dims.link2 - 1e-6;
  const dRaw = Math.hypot(target.x, target.y);
  const xyReachable = dRaw >= minReach && dRaw <= maxReach;
  const d = clamp(dRaw, minReach, maxReach);

  const scale = dRaw > 1e-9 ? d / dRaw : 1;
  const xC = target.x * scale;
  const yC = target.y * scale;

  const cosQ2 = clamp(
    (d * d - dims.link1 * dims.link1 - dims.link2 * dims.link2) / (2 * dims.link1 * dims.link2),
    -1,
    1,
  );
  const q2 = (elbowRight ? 1 : -1) * Math.acos(cosQ2);
  const q1 =
    Math.atan2(yC, xC) -
    Math.atan2(dims.link2 * Math.sin(q2), dims.link1 + dims.link2 * Math.cos(q2));
  const q3Raw = target.z - dims.baseHeight;
  const q4 = wrapAngle(toolYawRad - (q1 + q2));

  const chain = createScaraChain(dims);
  const j0 = chain.joints[0]?.limit ?? { lower: -2.6, upper: 2.6 };
  const j1 = chain.joints[1]?.limit ?? { lower: -2.6, upper: 2.6 };
  const j2 = chain.joints[2]?.limit ?? { lower: -0.25, upper: 0.05 };
  const j3 = chain.joints[3]?.limit ?? { lower: -Math.PI, upper: Math.PI };

  const q1c = clamp(q1, j0.lower, j0.upper);
  const q2c = clamp(q2, j1.lower, j1.upper);
  const q3c = clamp(q3Raw, j2.lower, j2.upper);
  const q4c = clamp(q4, j3.lower, j3.upper);

  const zReachable = q3Raw >= j2.lower - 1e-6 && q3Raw <= j2.upper + 1e-6;
  const j1Ok = Math.abs(q1c - q1) < 1e-6;
  const j2Ok = Math.abs(q2c - q2) < 1e-6;

  // Verify FK consistency if needed
  void forwardKinematics;

  return {
    angles: [q1c, q2c, q3c, q4c],
    reachable: xyReachable && zReachable && j1Ok && j2Ok,
  };
}
