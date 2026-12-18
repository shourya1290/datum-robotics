import { forwardKinematics, type SerialChain } from './fk.js';
import { clamp, type Vec3 } from './math.js';

export interface HexapodLegDims {
  readonly coxa: number;
  readonly femur: number;
  readonly tibia: number;
}

export interface QuadrupedLegDims {
  readonly hipOffsetY: number;
  readonly thigh: number;
  readonly shin: number;
}

export interface LegIkResult {
  readonly angles: readonly [number, number, number];
  readonly reachable: boolean;
  readonly clampedTarget: Vec3;
}

export function createHexapodLegChain(dims: HexapodLegDims, name = 'hexapod_leg'): SerialChain {
  return {
    name,
    joints: [
      {
        name: 'coxa',
        type: 'revolute',
        originXyz: { x: 0, y: 0, z: 0 },
        originRpy: { x: 0, y: 0, z: 0 },
        axis: { x: 0, y: 0, z: 1 },
        limit: { lower: -1.4, upper: 1.4, velocity: 6, effort: 12 },
      },
      {
        name: 'femur',
        type: 'revolute',
        originXyz: { x: dims.coxa, y: 0, z: 0 },
        originRpy: { x: 0, y: 0, z: 0 },
        axis: { x: 0, y: 1, z: 0 },
        limit: { lower: -1.6, upper: 1.6, velocity: 6, effort: 12 },
      },
      {
        name: 'tibia',
        type: 'revolute',
        originXyz: { x: dims.femur, y: 0, z: 0 },
        originRpy: { x: 0, y: 0, z: 0 },
        axis: { x: 0, y: 1, z: 0 },
        limit: { lower: -2.4, upper: 2.4, velocity: 6, effort: 12 },
      },
    ],
    toolOffset: { x: dims.tibia, y: 0, z: 0 },
  };
}

/**
 * Closed-form 3-joint hexapod leg IK (coxa yaw, femur pitch, tibia pitch)
 * using the law of cosines. Uses elbow-up configuration (knee above foot).
 */
export function solveHexapodLegIk(
  target: Vec3,
  dims: HexapodLegDims,
  elbowUp = true,
): LegIkResult {
  const q1 = Math.atan2(target.y, target.x);
  const rTotal = Math.hypot(target.x, target.y);
  const r = rTotal - dims.coxa;
  // Positive rotation around +Y pitches +X downward (-Z)
  const zDown = -target.z;

  const minReach = Math.abs(dims.femur - dims.tibia) + 1e-6;
  const maxReach = dims.femur + dims.tibia - 1e-6;
  const dRaw = Math.hypot(r, zDown);
  const reachable = dRaw >= minReach && dRaw <= maxReach && rTotal >= 1e-6;
  const d = clamp(dRaw, minReach, maxReach);

  const scale = dRaw > 1e-9 ? d / dRaw : 1;
  const rClamped = r * scale;
  const zClamped = zDown * scale;

  const cosKnee = clamp(
    (d * d - dims.femur * dims.femur - dims.tibia * dims.tibia) /
      (2 * dims.femur * dims.tibia),
    -1,
    1,
  );
  const kneeSign = elbowUp ? 1 : -1;
  const q3 = kneeSign * Math.acos(cosKnee);

  const alpha = Math.atan2(zClamped, rClamped);
  const beta = Math.atan2(
    dims.tibia * Math.sin(q3),
    dims.femur + dims.tibia * Math.cos(q3),
  );
  const q2 = alpha - beta;

  const chain = createHexapodLegChain(dims);
  const clampedTarget = forwardKinematics(chain, [q1, q2, q3]).toolPosition;

  return {
    angles: [q1, q2, q3],
    reachable,
    clampedTarget,
  };
}

export function createQuadrupedLegChain(dims: QuadrupedLegDims, name = 'quadruped_leg'): SerialChain {
  return {
    name,
    joints: [
      {
        name: 'abduction',
        type: 'revolute',
        originXyz: { x: 0, y: 0, z: 0 },
        originRpy: { x: 0, y: 0, z: 0 },
        axis: { x: 1, y: 0, z: 0 },
        limit: { lower: -0.9, upper: 0.9, velocity: 6, effort: 20 },
      },
      {
        name: 'hip',
        type: 'revolute',
        originXyz: { x: 0, y: dims.hipOffsetY, z: 0 },
        originRpy: { x: 0, y: 0, z: 0 },
        axis: { x: 0, y: 1, z: 0 },
        limit: { lower: -1.8, upper: 1.8, velocity: 6, effort: 20 },
      },
      {
        name: 'knee',
        type: 'revolute',
        originXyz: { x: 0, y: 0, z: -dims.thigh },
        originRpy: { x: 0, y: 0, z: 0 },
        axis: { x: 0, y: 1, z: 0 },
        limit: { lower: -2.6, upper: 2.6, velocity: 6, effort: 20 },
      },
    ],
    toolOffset: { x: 0, y: 0, z: -dims.shin },
  };
}

/**
 * Closed-form 3-joint quadruped leg IK (abduction roll, hip pitch, knee pitch)
 * using the law of cosines. At q = [0, 0, 0], the leg hangs along -Z.
 */
export function solveQuadrupedLegIk(
  target: Vec3,
  dims: QuadrupedLegDims,
  kneeBack = true,
): LegIkResult {
  const yzDistSq = target.y * target.y + target.z * target.z;
  const h = dims.hipOffsetY;
  const yzReachable = yzDistSq >= h * h + 1e-8;
  const lYz = Math.sqrt(Math.max(1e-8, yzDistSq - h * h));

  // Solve abduction angle q1 so the rotated hip-offset lies at `h` along local Y
  // In YZ: y = h*cos(q1) + lYz*sin(q1), z = h*sin(q1) - lYz*cos(q1)
  const q1 = Math.atan2(target.y, -target.z) - Math.atan2(h, lYz);

  const x = target.x;
  const zDown = lYz;

  const minReach = Math.abs(dims.thigh - dims.shin) + 1e-6;
  const maxReach = dims.thigh + dims.shin - 1e-6;
  const dRaw = Math.hypot(x, zDown);
  const reachable = yzReachable && dRaw >= minReach && dRaw <= maxReach;
  const d = clamp(dRaw, minReach, maxReach);

  const cosKnee = clamp(
    (d * d - dims.thigh * dims.thigh - dims.shin * dims.shin) /
      (2 * dims.thigh * dims.shin),
    -1,
    1,
  );
  const kneeSign = kneeBack ? 1 : -1;
  const q3 = kneeSign * Math.acos(cosKnee);

  // In the XZ plane of a -Z hanging leg, +Y rotation swings -Z toward -X:
  // x = -L1*sin(q2) - L2*sin(q2 + q3), z = -L1*cos(q2) - L2*cos(q2 + q3)
  const scale = dRaw > 1e-9 ? d / dRaw : 1;
  const xClamped = x * scale;
  const zClamped = zDown * scale;

  const alpha = Math.atan2(-xClamped, zClamped);
  const beta = Math.atan2(
    dims.shin * Math.sin(q3),
    dims.thigh + dims.shin * Math.cos(q3),
  );
  const q2 = alpha - beta;

  const chain = createQuadrupedLegChain(dims);
  const clampedTarget = forwardKinematics(chain, [q1, q2, q3]).toolPosition;

  return {
    angles: [q1, q2, q3],
    reachable,
    clampedTarget,
  };
}
