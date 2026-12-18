import { forwardKinematics, type FkResult, type SerialChain } from './fk.js';

export interface JacobianMetrics {
  /** 6 x n Jacobian stored row-major (rows 0..2 linear, rows 3..5 angular). */
  readonly matrix: readonly Float64Array[];
  readonly rows: 6;
  readonly cols: number;
  readonly manipulability: number;
  readonly conditionNumber: number;
  readonly fk: FkResult;
}

/**
 * Compute the 6 x n geometric Jacobian in base frame, plus Yoshikawa
 * manipulability sqrt(det(J J^T)) and condition number via Jacobi eigenvalues.
 */
export function computeJacobian(chain: SerialChain, q: readonly number[]): JacobianMetrics {
  const fk = forwardKinematics(chain, q);
  const n = chain.joints.length;
  const J = Array.from({ length: 6 }, () => new Float64Array(n));
  const pTool = fk.toolPosition;

  const r0 = J[0] as Float64Array;
  const r1 = J[1] as Float64Array;
  const r2 = J[2] as Float64Array;
  const r3 = J[3] as Float64Array;
  const r4 = J[4] as Float64Array;
  const r5 = J[5] as Float64Array;

  for (let i = 0; i < n; i++) {
    const joint = chain.joints[i];
    const frame = fk.frames[i];
    if (!joint || !frame || joint.type === 'fixed') continue;

    const ax = frame.worldAxis;
    if (joint.type === 'prismatic') {
      r0[i] = ax.x;
      r1[i] = ax.y;
      r2[i] = ax.z;
    } else {
      const rx = pTool.x - frame.origin.x;
      const ry = pTool.y - frame.origin.y;
      const rz = pTool.z - frame.origin.z;
      r0[i] = ax.y * rz - ax.z * ry;
      r1[i] = ax.z * rx - ax.x * rz;
      r2[i] = ax.x * ry - ax.y * rx;
      r3[i] = ax.x;
      r4[i] = ax.y;
      r5[i] = ax.z;
    }
  }

  // A = J * J^T (6x6 symmetric positive semidefinite, flat row-major)
  const a = new Float64Array(36);
  for (let r = 0; r < 6; r++) {
    const rowR = J[r] as Float64Array;
    for (let c = r; c < 6; c++) {
      const rowC = J[c] as Float64Array;
      let sum = 0;
      for (let k = 0; k < n; k++) {
        sum += (rowR[k] ?? 0) * (rowC[k] ?? 0);
      }
      a[r * 6 + c] = sum;
      a[c * 6 + r] = sum;
    }
  }

  const eigenvalues = symmetric6x6Eigenvalues(a);
  let det = 1;
  let maxEig = 0;
  let minEig = Infinity;
  for (const eig of eigenvalues) {
    const clamped = Math.max(0, eig);
    det *= clamped;
    if (clamped > maxEig) maxEig = clamped;
    if (clamped < minEig) minEig = clamped;
  }

  const manipulability = Math.sqrt(Math.max(0, det));
  const conditionNumber =
    minEig > 1e-12 ? Math.sqrt(maxEig / minEig) : Number.POSITIVE_INFINITY;

  return {
    matrix: J,
    rows: 6,
    cols: n,
    manipulability,
    conditionNumber,
    fk,
  };
}

/** Jacobi eigenvalue algorithm for a 6x6 real symmetric matrix (flat row-major). */
function symmetric6x6Eigenvalues(a: Float64Array): number[] {
  for (let iter = 0; iter < 50; iter++) {
    let p = 0;
    let q = 1;
    let maxOff = 0;
    for (let i = 0; i < 6; i++) {
      for (let j = i + 1; j < 6; j++) {
        const val = Math.abs(a[i * 6 + j] ?? 0);
        if (val > maxOff) {
          maxOff = val;
          p = i;
          q = j;
        }
      }
    }
    if (maxOff < 1e-12) break;

    const app = a[p * 6 + p] ?? 0;
    const aqq = a[q * 6 + q] ?? 0;
    const apq = a[p * 6 + q] ?? 0;
    const tau = (aqq - app) / (2 * apq);
    const t =
      tau >= 0
        ? 1 / (tau + Math.sqrt(1 + tau * tau))
        : -1 / (-tau + Math.sqrt(1 + tau * tau));
    const c = 1 / Math.sqrt(1 + t * t);
    const s = t * c;

    a[p * 6 + p] = app - t * apq;
    a[q * 6 + q] = aqq + t * apq;
    a[p * 6 + q] = 0;
    a[q * 6 + p] = 0;

    for (let k = 0; k < 6; k++) {
      if (k === p || k === q) continue;
      const akp = a[k * 6 + p] ?? 0;
      const akq = a[k * 6 + q] ?? 0;
      const nkp = c * akp - s * akq;
      const nkq = s * akp + c * akq;
      a[k * 6 + p] = nkp;
      a[p * 6 + k] = nkp;
      a[k * 6 + q] = nkq;
      a[q * 6 + k] = nkq;
    }
  }
  return [0, 1, 2, 3, 4, 5].map((i) => a[i * 6 + i] ?? 0);
}
