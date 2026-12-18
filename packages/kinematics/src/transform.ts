import type { Quat, Vec3 } from './math.js';

/** 4x4 homogeneous transform stored in column-major or row-major? Row-major 16-element tuple. */
export type Mat4 = readonly [
  number, number, number, number,
  number, number, number, number,
  number, number, number, number,
  number, number, number, number,
];

export function mat4Identity(): Mat4 {
  return [
    1, 0, 0, 0,
    0, 1, 0, 0,
    0, 0, 1, 0,
    0, 0, 0, 1,
  ];
}

export function mat4Mul(a: Mat4, b: Mat4): Mat4 {
  const out = new Array<number>(16);
  for (let r = 0; r < 4; r++) {
    const r4 = r * 4;
    for (let c = 0; c < 4; c++) {
      out[r4 + c] =
        (a[r4] ?? 0) * (b[c] ?? 0) +
        (a[r4 + 1] ?? 0) * (b[4 + c] ?? 0) +
        (a[r4 + 2] ?? 0) * (b[8 + c] ?? 0) +
        (a[r4 + 3] ?? 0) * (b[12 + c] ?? 0);
    }
  }
  return out as unknown as Mat4;
}

export function mat4FromTranslation(x: number, y: number, z: number): Mat4 {
  return [
    1, 0, 0, x,
    0, 1, 0, y,
    0, 0, 1, z,
    0, 0, 0, 1,
  ];
}

/** Rotation matrix around unit axis `axis` by `angle` radians (Rodrigues). */
export function mat4FromAxisAngle(axis: Vec3, angle: number): Mat4 {
  const len = Math.hypot(axis.x, axis.y, axis.z);
  if (len < 1e-12 || Math.abs(angle) < 1e-15) return mat4Identity();
  const x = axis.x / len;
  const y = axis.y / len;
  const z = axis.z / len;
  const c = Math.cos(angle);
  const s = Math.sin(angle);
  const t = 1 - c;

  return [
    t * x * x + c, t * x * y - z * s, t * x * z + y * s, 0,
    t * x * y + z * s, t * y * y + c, t * y * z - x * s, 0,
    t * x * z - y * s, t * y * z + x * s, t * z * z + c, 0,
    0, 0, 0, 1,
  ];
}

/** Intrinsic XYZ / extrinsic ZYX RPY rotation + translation. */
export function mat4FromRpyXyz(
  x: number,
  y: number,
  z: number,
  roll: number,
  pitch: number,
  yaw: number,
): Mat4 {
  const cr = Math.cos(roll);
  const sr = Math.sin(roll);
  const cp = Math.cos(pitch);
  const sp = Math.sin(pitch);
  const cy = Math.cos(yaw);
  const sy = Math.sin(yaw);

  return [
    cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, x,
    sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, y,
    -sp, cp * sr, cp * cr, z,
    0, 0, 0, 1,
  ];
}

export function mat4Position(m: Mat4): Vec3 {
  return { x: m[3], y: m[7], z: m[11] };
}

export function mat4TransformPoint(m: Mat4, p: Vec3): Vec3 {
  return {
    x: m[0] * p.x + m[1] * p.y + m[2] * p.z + m[3],
    y: m[4] * p.x + m[5] * p.y + m[6] * p.z + m[7],
    z: m[8] * p.x + m[9] * p.y + m[10] * p.z + m[11],
  };
}

export function mat4TransformVector(m: Mat4, v: Vec3): Vec3 {
  return {
    x: m[0] * v.x + m[1] * v.y + m[2] * v.z,
    y: m[4] * v.x + m[5] * v.y + m[6] * v.z,
    z: m[8] * v.x + m[9] * v.y + m[10] * v.z,
  };
}

export function mat4ToQuat(m: Mat4): Quat {
  const trace = m[0] + m[5] + m[10];
  if (trace > 0) {
    const s = 0.5 / Math.sqrt(trace + 1);
    return {
      w: 0.25 / s,
      x: (m[9] - m[6]) * s,
      y: (m[2] - m[8]) * s,
      z: (m[4] - m[1]) * s,
    };
  }
  if (m[0] > m[5] && m[0] > m[10]) {
    const s = 2 * Math.sqrt(1 + m[0] - m[5] - m[10]);
    return {
      w: (m[9] - m[6]) / s,
      x: 0.25 * s,
      y: (m[1] + m[4]) / s,
      z: (m[2] + m[8]) / s,
    };
  }
  if (m[5] > m[10]) {
    const s = 2 * Math.sqrt(1 + m[5] - m[0] - m[10]);
    return {
      w: (m[2] - m[8]) / s,
      x: (m[1] + m[4]) / s,
      y: 0.25 * s,
      z: (m[6] + m[9]) / s,
    };
  }
  const s = 2 * Math.sqrt(1 + m[10] - m[0] - m[5]);
  return {
    w: (m[4] - m[1]) / s,
    x: (m[2] + m[8]) / s,
    y: (m[6] + m[9]) / s,
    z: 0.25 * s,
  };
}

/**
 * Compute orientation error vector `e_rot` (axis * angle) that rotates
 * current frame `R_cur` into target frame `R_des`, using the skew-symmetric
 * cross-product of basis columns for smooth, singularity-free small errors
 * and exact axis-angle for larger rotations.
 */
export function rotationErrorVec(current: Mat4, target: Mat4): Vec3 {
  // R_err = R_target * R_current^T
  const r00 = target[0] * current[0] + target[1] * current[1] + target[2] * current[2];
  const r01 = target[0] * current[4] + target[1] * current[5] + target[2] * current[6];
  const r02 = target[0] * current[8] + target[1] * current[9] + target[2] * current[10];

  const r10 = target[4] * current[0] + target[5] * current[1] + target[6] * current[2];
  const r11 = target[4] * current[4] + target[5] * current[5] + target[6] * current[6];
  const r12 = target[4] * current[8] + target[5] * current[9] + target[6] * current[10];

  const r20 = target[8] * current[0] + target[9] * current[1] + target[10] * current[2];
  const r21 = target[8] * current[4] + target[9] * current[5] + target[10] * current[6];
  const r22 = target[8] * current[8] + target[9] * current[9] + target[10] * current[10];

  const trace = r00 + r11 + r22;
  const cosTheta = Math.min(1, Math.max(-1, (trace - 1) * 0.5));
  const theta = Math.acos(cosTheta);

  if (theta < 1e-6) {
    return {
      x: 0.5 * (r21 - r12),
      y: 0.5 * (r02 - r20),
      z: 0.5 * (r10 - r01),
    };
  }

  const sinTheta = Math.sin(theta);
  if (Math.abs(sinTheta) > 1e-5) {
    const scale = theta / (2 * sinTheta);
    return {
      x: scale * (r21 - r12),
      y: scale * (r02 - r20),
      z: scale * (r10 - r01),
    };
  }

  // Near pi: extract dominant axis from diagonal
  const ax = Math.sqrt(Math.max(0, (r00 + 1) * 0.5));
  const ay = Math.sqrt(Math.max(0, (r11 + 1) * 0.5)) * (r01 >= 0 ? 1 : -1);
  const az = Math.sqrt(Math.max(0, (r22 + 1) * 0.5)) * (r02 >= 0 ? 1 : -1);
  return { x: ax * theta, y: ay * theta, z: az * theta };
}
