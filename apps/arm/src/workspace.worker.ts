import {
  computeJacobian,
  create4DofArmChain,
  create5DofArmChain,
  create6DofArmChain,
  createScaraChain,
  type ArticulatedArmDims,
  type ScaraDims,
} from '@datum/kinematics';

export interface WorkspaceWorkerRequest {
  readonly kind: '4dof' | '5dof' | '6dof' | 'scara';
  readonly samples: number;
}

export interface WorkspaceWorkerResponse {
  readonly positions: Float32Array;
  readonly manipulability: Float32Array;
}

const ARM_DIMS: ArticulatedArmDims = {
  baseHeight: 0.12,
  upperArm: 0.26,
  forearm: 0.22,
  toolLength: 0.08,
};
const SCARA_DIMS: ScaraDims = { baseHeight: 0.28, link1: 0.24, link2: 0.2 };

self.onmessage = (event: MessageEvent<WorkspaceWorkerRequest>) => {
  const { kind, samples } = event.data;
  const chain =
    kind === '4dof'
      ? create4DofArmChain(ARM_DIMS)
      : kind === '5dof'
        ? create5DofArmChain(ARM_DIMS)
        : kind === '6dof'
          ? create6DofArmChain(ARM_DIMS)
          : createScaraChain(SCARA_DIMS);

  let s = 1337;
  const rng = () => {
    s = (s + 0x6d2b79f5) | 0;
    let t = Math.imul(s ^ (s >>> 15), 1 | s);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };

  const positions = new Float32Array(samples * 3);
  const manipulability = new Float32Array(samples);

  for (let i = 0; i < samples; i++) {
    const q = chain.joints.map((j) => j.limit.lower + rng() * (j.limit.upper - j.limit.lower));
    const jac = computeJacobian(chain, q);
    const p = jac.fk.toolPosition;
    // URDF Z-up -> Three.js Y-up
    positions[i * 3] = p.x;
    positions[i * 3 + 1] = p.z;
    positions[i * 3 + 2] = -p.y;
    manipulability[i] = jac.manipulability;
  }

  const response: WorkspaceWorkerResponse = { positions, manipulability };
  self.postMessage(response, { transfer: [positions.buffer, manipulability.buffer] });
};
