import { clampJointAngles, forwardKinematics, type SerialChain } from './fk.js';
import { computeJacobian } from './jacobian.js';
import { clamp } from './math.js';
import { rotationErrorVec, type Mat4 } from './transform.js';

/**
 * Named orientation error weight so 0.1 rad of orientation error counts
 * as much as 1 cm (0.01 m) of position error.
 */
export const ORIENTATION_ERROR_WEIGHT = 0.1;

export const SINGULARITY_MANIPULABILITY_THRESHOLD = 0.01;

export interface DlsOptions {
  readonly maxIterations?: number;
  readonly maxStepRad?: number;
  readonly positionTolerance?: number;
  readonly orientationTolerance?: number;
  readonly minDamping?: number;
  readonly maxDamping?: number;
  readonly manipulabilityThreshold?: number;
  /** Set false for position-only (e.g. 3-DOF) or partial-DOF targets. */
  readonly solveOrientation?: boolean;
}

export interface DlsResult {
  readonly angles: readonly number[];
  readonly converged: boolean;
  readonly reachable: boolean;
  readonly nearSingularity: boolean;
  readonly manipulability: number;
  readonly conditionNumber: number;
  readonly positionError: number;
  readonly orientationError: number;
  readonly iterations: number;
}

/**
 * Solve inverse kinematics via Damped Least Squares:
 *   Delta_theta = J^T (J J^T + lambda^2 I)^-1 e
 * Raising lambda smoothly as manipulability falls prevents whipping near singularities.
 */
export function solveDampedLeastSquares(
  chain: SerialChain,
  targetTransform: Mat4,
  initialAngles: readonly number[],
  options: DlsOptions = {},
): DlsResult {
  const maxIter = options.maxIterations ?? 20;
  const maxStep = options.maxStepRad ?? 0.25;
  const posTol = options.positionTolerance ?? 1e-5;
  const rotTol = options.orientationTolerance ?? 1e-4;
  const minLambda = options.minDamping ?? 1e-3;
  const maxLambda = options.maxDamping ?? 0.25;
  const wThresh = options.manipulabilityThreshold ?? SINGULARITY_MANIPULABILITY_THRESHOLD;
  const solveRot = options.solveOrientation ?? true;

  let q = clampJointAngles(chain, initialAngles);
  const targetPos = { x: targetTransform[3], y: targetTransform[7], z: targetTransform[11] };

  let lastManip = 0;
  let lastCond = Infinity;
  let posErrNorm = Infinity;
  let rotErrNorm = Infinity;
  let iter = 0;

  for (; iter < maxIter; iter++) {
    const jac = computeJacobian(chain, q);
    lastManip = jac.manipulability;
    lastCond = jac.conditionNumber;

    const curPos = jac.fk.toolPosition;
    const ex = targetPos.x - curPos.x;
    const ey = targetPos.y - curPos.y;
    const ez = targetPos.z - curPos.z;
    posErrNorm = Math.hypot(ex, ey, ez);

    const rotVec = solveRot
      ? rotationErrorVec(jac.fk.toolTransform, targetTransform)
      : { x: 0, y: 0, z: 0 };
    rotErrNorm = Math.hypot(rotVec.x, rotVec.y, rotVec.z);

    if (posErrNorm <= posTol && (!solveRot || rotErrNorm <= rotTol)) {
      break;
    }

    const e = new Float64Array([
      ex,
      ey,
      ez,
      rotVec.x * ORIENTATION_ERROR_WEIGHT,
      rotVec.y * ORIENTATION_ERROR_WEIGHT,
      rotVec.z * ORIENTATION_ERROR_WEIGHT,
    ]);

    const J = jac.matrix;
    const n = jac.cols;
    const Jw = J.map((row, r) => {
      if (r < 3) return row;
      const scaled = new Float64Array(n);
      for (let k = 0; k < n; k++) scaled[k] = (row[k] ?? 0) * ORIENTATION_ERROR_WEIGHT;
      return scaled;
    });

    const ratio = lastManip < wThresh ? 1 - lastManip / wThresh : 0;
    const lambda = minLambda + (maxLambda - minLambda) * ratio * ratio;
    const lambdaSq = lambda * lambda;

    // Build A = Jw * Jw^T + lambda^2 * I (6x6 flat row-major)
    const A = new Float64Array(36);
    for (let r = 0; r < 6; r++) {
      const rowR = Jw[r] as Float64Array;
      for (let c = 0; c < 6; c++) {
        const rowC = Jw[c] as Float64Array;
        let sum = r === c ? lambdaSq : 0;
        for (let k = 0; k < n; k++) {
          sum += (rowR[k] ?? 0) * (rowC[k] ?? 0);
        }
        A[r * 6 + c] = sum;
      }
    }

    const y = solveLinear6x6(A, e);
    const nextQ = [...q];
    for (let i = 0; i < n; i++) {
      let dq = 0;
      for (let r = 0; r < 6; r++) {
        const rowR = Jw[r] as Float64Array;
        dq += (rowR[i] ?? 0) * (y[r] ?? 0);
      }
      nextQ[i] = (nextQ[i] ?? 0) + clamp(dq, -maxStep, maxStep);
    }
    q = clampJointAngles(chain, nextQ);
  }

  const finalFk = forwardKinematics(chain, q);
  const fp = finalFk.toolPosition;
  posErrNorm = Math.hypot(targetPos.x - fp.x, targetPos.y - fp.y, targetPos.z - fp.z);
  const finalRot = solveRot
    ? rotationErrorVec(finalFk.toolTransform, targetTransform)
    : { x: 0, y: 0, z: 0 };
  rotErrNorm = Math.hypot(finalRot.x, finalRot.y, finalRot.z);

  const converged = posErrNorm <= posTol && (!solveRot || rotErrNorm <= rotTol);
  const reachable = posErrNorm <= Math.max(posTol, 1e-3);

  return {
    angles: q,
    converged,
    reachable,
    nearSingularity: lastManip < wThresh,
    manipulability: lastManip,
    conditionNumber: lastCond,
    positionError: posErrNorm,
    orientationError: rotErrNorm,
    iterations: iter,
  };
}

/** Gaussian elimination with partial pivoting for a 6x6 system A x = b. */
function solveLinear6x6(a: Float64Array, b: Float64Array): Float64Array {
  for (let col = 0; col < 6; col++) {
    let pivotRow = col;
    let maxAbs = Math.abs(a[col * 6 + col] ?? 0);
    for (let r = col + 1; r < 6; r++) {
      const val = Math.abs(a[r * 6 + col] ?? 0);
      if (val > maxAbs) {
        maxAbs = val;
        pivotRow = r;
      }
    }

    if (pivotRow !== col) {
      for (let c = 0; c < 6; c++) {
        const tmp = a[col * 6 + c] ?? 0;
        a[col * 6 + c] = a[pivotRow * 6 + c] ?? 0;
        a[pivotRow * 6 + c] = tmp;
      }
      const tmpB = b[col] ?? 0;
      b[col] = b[pivotRow] ?? 0;
      b[pivotRow] = tmpB;
    }

    const diag = a[col * 6 + col] ?? 0;
    if (Math.abs(diag) < 1e-12) continue;

    for (let r = col + 1; r < 6; r++) {
      const factor = (a[r * 6 + col] ?? 0) / diag;
      for (let c = col; c < 6; c++) {
        a[r * 6 + c] = (a[r * 6 + c] ?? 0) - factor * (a[col * 6 + c] ?? 0);
      }
      b[r] = (b[r] ?? 0) - factor * (b[col] ?? 0);
    }
  }

  const x = new Float64Array(6);
  for (let r = 5; r >= 0; r--) {
    let sum = b[r] ?? 0;
    for (let c = r + 1; c < 6; c++) {
      sum -= (a[r * 6 + c] ?? 0) * (x[c] ?? 0);
    }
    const diag = a[r * 6 + r] ?? 0;
    x[r] = Math.abs(diag) > 1e-12 ? sum / diag : 0;
  }
  return x;
}
