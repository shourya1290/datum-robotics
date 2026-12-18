import { clamp } from '@datum/kinematics';

export interface GaitTimingResult {
  readonly speed: number;
  readonly stepLength: number;
  readonly stepHeight: number;
  readonly dutyFactor: number;
  readonly periodSeconds: number;
  readonly limitHit: string | null;
}

export interface GaitLimits {
  readonly maxStepLength: number;
  readonly maxStepHeight: number;
  readonly maxJointVelocityRadPerSec: number;
  readonly effectiveLegLeverM: number;
}

export const DEFAULT_HEXAPOD_LIMITS: GaitLimits = {
  maxStepLength: 0.22,
  maxStepHeight: 0.11,
  maxJointVelocityRadPerSec: 6.0,
  effectiveLegLeverM: 0.14,
};

/**
 * Derive gait period T = L / (beta * v) and explicitly report any reach or
 * joint-speed limit hit rather than clamping silently.
 */
export function computeGaitTiming(
  requestedSpeed: number,
  requestedStepLength: number,
  requestedStepHeight: number,
  dutyFactor: number,
  limits: GaitLimits = DEFAULT_HEXAPOD_LIMITS,
): GaitTimingResult {
  const beta = clamp(dutyFactor, 0.2, 0.9);
  const hitReasons: string[] = [];

  let stepLength = Math.max(0.02, requestedStepLength);
  if (stepLength > limits.maxStepLength) {
    stepLength = limits.maxStepLength;
    hitReasons.push(`Leg reach limit: step length clamped to ${limits.maxStepLength.toFixed(2)} m`);
  }

  let stepHeight = Math.max(0.01, requestedStepHeight);
  if (stepHeight > limits.maxStepHeight) {
    stepHeight = limits.maxStepHeight;
    hitReasons.push(`Leg clearance limit: step height clamped to ${limits.maxStepHeight.toFixed(2)} m`);
  }

  let speed = Math.max(0, requestedSpeed);
  const maxFootSwingSpeed = limits.maxJointVelocityRadPerSec * limits.effectiveLegLeverM;
  // Peak swing horizontal speed of our degree-8 Bezier is ~1.8 * L / ((1 - beta) * T)
  // Substituting T = L / (beta * v) gives v_max = (1 - beta) * maxFootSwingSpeed / (1.8 * beta)
  const maxBodySpeed = ((1 - beta) * maxFootSwingSpeed) / (1.8 * beta);
  if (speed > maxBodySpeed) {
    speed = maxBodySpeed;
    hitReasons.push(
      `Joint speed limit (${limits.maxJointVelocityRadPerSec.toFixed(1)} rad/s): speed clamped to ${maxBodySpeed.toFixed(2)} m/s`,
    );
  }

  const periodSeconds = speed > 1e-5 ? stepLength / (beta * speed) : Infinity;

  return {
    speed,
    stepLength,
    stepHeight,
    dutyFactor: beta,
    periodSeconds,
    limitHit: hitReasons.length > 0 ? hitReasons[0] ?? null : null,
  };
}

const BINOMIAL_8 = [1, 8, 28, 56, 70, 56, 28, 8, 1] as const;
// Sum of weights at u = 0.5 for k = 3,4,5 is (56 + 70 + 56) / 256 = 182 / 256
const APEX_SCALE_8 = 256 / 182;

function evalBezier8(pts: readonly number[], u: number): number {
  const t = clamp(u, 0, 1);
  const omt = 1 - t;
  let sum = 0;
  for (let k = 0; k <= 8; k++) {
    const b = (BINOMIAL_8[k] ?? 0) * Math.pow(t, k) * Math.pow(omt, 8 - k);
    sum += b * (pts[k] ?? 0);
  }
  return sum;
}

/**
 * 9-control-point (degree-8) Bezier swing trajectory with repeated endpoints
 * (P0 = P1 and P7 = P8) so velocity at lift-off and touchdown is zero, and
 * apex height at u = 0.5 equals `stepHeight`.
 */
export function evaluateSwingBezier(
  u: number,
  startX: number,
  endX: number,
  stepHeight: number,
): { readonly x: number; readonly z: number } {
  const dx = endX - startX;
  const xPts = [
    startX,
    startX,
    startX + 0.1 * dx,
    startX + 0.3 * dx,
    startX + 0.5 * dx,
    endX - 0.3 * dx,
    endX - 0.1 * dx,
    endX,
    endX,
  ];
  const hCtrl = stepHeight * APEX_SCALE_8;
  const zPts = [0, 0, 0, hCtrl, hCtrl, hCtrl, 0, 0, 0];

  return {
    x: evalBezier8(xPts, u),
    z: evalBezier8(zPts, u),
  };
}

/** Straight-line stance trajectory at constant speed against body motion. */
export function evaluateStanceLine(
  u: number,
  startX: number,
  endX: number,
): { readonly x: number; readonly z: number } {
  const t = clamp(u, 0, 1);
  return {
    x: startX + (endX - startX) * t,
    z: 0,
  };
}
