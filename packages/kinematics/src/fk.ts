import { clamp, type JointLimit, type Vec3 } from './math.js';
import {
  mat4FromAxisAngle,
  mat4FromRpyXyz,
  mat4FromTranslation,
  mat4Identity,
  mat4Mul,
  mat4Position,
  mat4TransformVector,
  type Mat4,
} from './transform.js';

export type JointType = 'revolute' | 'prismatic' | 'fixed';

export interface ChainJoint {
  readonly name: string;
  readonly type: JointType;
  readonly originXyz: Vec3;
  readonly originRpy: Vec3;
  readonly axis: Vec3;
  readonly limit: JointLimit;
}

export interface SerialChain {
  readonly name: string;
  readonly joints: readonly ChainJoint[];
  readonly toolOffset: Vec3;
}

export interface FkFrame {
  readonly transform: Mat4;
  readonly origin: Vec3;
  readonly worldAxis: Vec3;
}

export interface FkResult {
  readonly frames: readonly FkFrame[];
  readonly toolTransform: Mat4;
  readonly toolPosition: Vec3;
}

export function clampJointAngles(chain: SerialChain, q: readonly number[]): number[] {
  return chain.joints.map((j, i) => {
    const val = q[i] ?? 0;
    if (j.type === 'fixed') return 0;
    return clamp(val, j.limit.lower, j.limit.upper);
  });
}

/**
 * Compute forward kinematics for a serial kinematic chain, returning every
 * joint frame (for Jacobian construction and 3D skeleton overlays) and the
 * end-effector tool transform.
 */
export function forwardKinematics(chain: SerialChain, q: readonly number[]): FkResult {
  let current = mat4Identity();
  const frames: FkFrame[] = [];

  for (let i = 0; i < chain.joints.length; i++) {
    const joint = chain.joints[i];
    if (!joint) continue;

    const originTf = mat4FromRpyXyz(
      joint.originXyz.x,
      joint.originXyz.y,
      joint.originXyz.z,
      joint.originRpy.x,
      joint.originRpy.y,
      joint.originRpy.z,
    );
    current = mat4Mul(current, originTf);

    const qi = q[i] ?? 0;
    let motionTf = mat4Identity();
    if (joint.type === 'revolute') {
      motionTf = mat4FromAxisAngle(joint.axis, qi);
    } else if (joint.type === 'prismatic') {
      motionTf = mat4FromTranslation(
        joint.axis.x * qi,
        joint.axis.y * qi,
        joint.axis.z * qi,
      );
    }
    current = mat4Mul(current, motionTf);

    frames.push({
      transform: current,
      origin: mat4Position(current),
      worldAxis: mat4TransformVector(current, joint.axis),
    });
  }

  const toolTf = mat4Mul(
    current,
    mat4FromTranslation(chain.toolOffset.x, chain.toolOffset.y, chain.toolOffset.z),
  );

  return {
    frames,
    toolTransform: toolTf,
    toolPosition: mat4Position(toolTf),
  };
}
