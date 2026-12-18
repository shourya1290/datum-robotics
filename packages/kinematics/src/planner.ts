import { solveDampedLeastSquares } from './dls.js';
import { forwardKinematics, type SerialChain } from './fk.js';
import { clamp, type Vec3 } from './math.js';
import { mat4FromTranslation, type Mat4 } from './transform.js';

export type PathType = 'joint_quintic' | 'cartesian_line';

export interface PlannedTrajectory {
  readonly waypoints: readonly (readonly number[])[];
  readonly toolPoints: readonly Vec3[];
  readonly duration: number;
  readonly totalJointTravel: number;
}

function quinticS(tau: number): number {
  const t = clamp(tau, 0, 1);
  return t * t * t * (10 + t * (-15 + 6 * t));
}

function computeTotalTravel(waypoints: readonly (readonly number[])[]): number {
  let total = 0;
  for (let i = 1; i < waypoints.length; i++) {
    const a = waypoints[i - 1] ?? [];
    const b = waypoints[i] ?? [];
    for (let j = 0; j < a.length; j++) {
      total += Math.abs((b[j] ?? 0) - (a[j] ?? 0));
    }
  }
  return total;
}

/**
 * Plan a minimum-jerk quintic joint-space trajectory respecting max joint
 * velocity (rad/s) and max joint acceleration (rad/s^2).
 */
export function planJointQuinticPath(
  chain: SerialChain,
  qStart: readonly number[],
  qGoal: readonly number[],
  maxVel: number,
  maxAcc: number,
  dt: number,
): PlannedTrajectory {
  const vLim = Math.max(0.1, maxVel);
  const aLim = Math.max(0.2, maxAcc);
  let duration = 0.25;

  for (let i = 0; i < qStart.length; i++) {
    const dq = Math.abs((qGoal[i] ?? 0) - (qStart[i] ?? 0));
    if (dq < 1e-6) continue;
    const tVel = (1.875 * dq) / vLim;
    const tAcc = Math.sqrt((5.7735 * dq) / aLim);
    duration = Math.max(duration, tVel, tAcc);
  }

  const steps = Math.max(2, Math.ceil(duration / dt));
  const waypoints: number[][] = [];
  const toolPoints: Vec3[] = [];

  for (let s = 0; s <= steps; s++) {
    const u = quinticS(s / steps);
    const q = qStart.map((a, i) => a + ((qGoal[i] ?? a) - a) * u);
    waypoints.push(q);
    toolPoints.push(forwardKinematics(chain, q).toolPosition);
  }

  return {
    waypoints,
    toolPoints,
    duration,
    totalJointTravel: computeTotalTravel(waypoints),
  };
}

/**
 * Plan a Cartesian straight-line trajectory using quintic time scaling and
 * continuous IK at each sample.
 */
export function planCartesianLinePath(
  chain: SerialChain,
  qStart: readonly number[],
  targetTransform: Mat4,
  maxVel: number,
  maxAcc: number,
  dt: number,
  solveOrientation = true,
): PlannedTrajectory {
  const pStart = forwardKinematics(chain, qStart).toolPosition;
  const pGoal: Vec3 = { x: targetTransform[3], y: targetTransform[7], z: targetTransform[11] };
  const dist = Math.hypot(pGoal.x - pStart.x, pGoal.y - pStart.y, pGoal.z - pStart.z);

  const vCart = Math.max(0.05, maxVel * 0.25);
  const aCart = Math.max(0.1, maxAcc * 0.25);
  const duration = Math.max(
    0.25,
    (1.875 * dist) / vCart,
    Math.sqrt((5.7735 * dist) / aCart),
  );

  const steps = Math.max(2, Math.ceil(duration / dt));
  const waypoints: number[][] = [[...qStart]];
  const toolPoints: Vec3[] = [pStart];
  let qCur = [...qStart];

  for (let s = 1; s <= steps; s++) {
    const u = quinticS(s / steps);
    const px = pStart.x + (pGoal.x - pStart.x) * u;
    const py = pStart.y + (pGoal.y - pStart.y) * u;
    const pz = pStart.z + (pGoal.z - pStart.z) * u;

    const sampleTf = solveOrientation
      ? [
          targetTransform[0], targetTransform[1], targetTransform[2], px,
          targetTransform[4], targetTransform[5], targetTransform[6], py,
          targetTransform[8], targetTransform[9], targetTransform[10], pz,
          0, 0, 0, 1,
        ] as const
      : mat4FromTranslation(px, py, pz);

    const ik = solveDampedLeastSquares(chain, sampleTf, qCur, {
      maxIterations: 40,
      solveOrientation,
    });
    qCur = [...ik.angles];
    waypoints.push(qCur);
    toolPoints.push(forwardKinematics(chain, qCur).toolPosition);
  }

  return {
    waypoints,
    toolPoints,
    duration,
    totalJointTravel: computeTotalTravel(waypoints),
  };
}
