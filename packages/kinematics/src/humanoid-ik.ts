import { clamp, wrapAngle, type Vec3 } from './math.js';

export interface HumanoidLegAngles {
  readonly hipYaw: number;
  readonly hipRoll: number;
  readonly hipPitch: number;
  readonly kneePitch: number;
  readonly anklePitch: number;
  readonly ankleRoll: number;
}

export interface HumanoidLegIkResult {
  readonly angles: HumanoidLegAngles;
  readonly reachable: boolean;
}

/**
 * Closed-form 6-DOF humanoid leg IK (hip_yaw, hip_roll, hip_pitch, knee_pitch,
 * ankle_pitch, ankle_roll) for a level foot at `ankleWorldPos` with `footYaw`.
 */
export function solveHumanoidLegIk(
  hipWorldPos: Vec3,
  pelvisYaw: number,
  ankleWorldPos: Vec3,
  footYaw: number,
  thighLen = 0.26,
  shinLen = 0.26,
): HumanoidLegIkResult {
  const hipYaw = clamp(wrapAngle(footYaw - pelvisYaw), -0.8, 0.8);

  // Vector from hip to ankle expressed in the hip_yaw frame
  const wx = ankleWorldPos.x - hipWorldPos.x;
  const wy = ankleWorldPos.y - hipWorldPos.y;
  const wz = ankleWorldPos.z - hipWorldPos.z;
  const totalYaw = pelvisYaw + hipYaw;
  const c = Math.cos(-totalYaw);
  const s = Math.sin(-totalYaw);
  const dx = c * wx - s * wy;
  const dy = s * wx + c * wy;
  const dz = wz;

  const hipRoll = clamp(Math.atan2(dy, -dz), -0.6, 0.6);
  const yzDist = Math.hypot(dy, dz);

  const minReach = Math.abs(thighLen - shinLen) + 1e-4;
  const maxReach = thighLen + shinLen - 1e-4;
  const dRaw = Math.hypot(dx, yzDist);
  const reachable = dRaw >= minReach && dRaw <= maxReach && dz < -0.05;
  const d = clamp(dRaw, minReach, maxReach);

  const cosKnee = clamp(
    (d * d - thighLen * thighLen - shinLen * shinLen) / (2 * thighLen * shinLen),
    -1,
    1,
  );
  // Positive knee_pitch bends knee forward / shin backward
  const kneePitch = clamp(Math.acos(cosKnee), 0, 2.4);

  const alpha = Math.atan2(-dx, yzDist);
  const beta = Math.atan2(shinLen * Math.sin(kneePitch), thighLen + shinLen * Math.cos(kneePitch));
  const hipPitch = clamp(alpha - beta, -1.6, 1.6);

  const anklePitch = clamp(-(hipPitch + kneePitch), -1.0, 1.0);
  const ankleRoll = clamp(-hipRoll, -0.6, 0.6);

  return {
    angles: { hipYaw, hipRoll, hipPitch, kneePitch, anklePitch, ankleRoll },
    reachable,
  };
}
