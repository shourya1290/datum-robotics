import { clamp, solveHumanoidLegIk, type HumanoidLegAngles, type Vec3 } from '@datum/kinematics';
import { FIXED_TIMESTEP } from './loop.js';
import { computeSupportStability, type Point2D, type SupportStability } from './stability.js';
import { DEFAULT_TERRAIN_CONFIG, sampleTerrain, type TerrainConfig } from './terrain.js';

const GRAVITY = 9.81;
const COM_HEIGHT = 0.48;
const PELVIS_Z_OFFSET = 0.04;
const FOOT_SOLE_HEIGHT = 0.035;
const HIP_Y_OFFSET = 0.09;
const STEP_DURATION_S = 0.55;
const DOUBLE_SUPPORT_RATIO = 0.16;
const PREVIEW_STEPS = 144; // 1.2 s at 120 Hz
const ZMP_OUTSIDE_LIMIT_M = 0.02;
const ZMP_FALL_TIME_S = 0.3;

interface PreviewGains {
  readonly gi: number;
  readonly gx: readonly [number, number, number];
  readonly gp: Float64Array;
}

let cachedGains: PreviewGains | null = null;
let cachedGainsDt: number | null = null;

/**
 * Precompute Kajita et al. (2003) discrete ZMP preview control gains
 * for the 3-state Linear Inverted Pendulum Model via augmented LQR Riccati iteration.
 */
function getPreviewGains(dt = FIXED_TIMESTEP): PreviewGains {
  const effectiveDt = dt > 0 ? dt : FIXED_TIMESTEP;
  if (cachedGains && cachedGainsDt === effectiveDt) return cachedGains;

  const zcOverG = COM_HEIGHT / GRAVITY;
  // Augmented state: [e, c, c_dot, c_ddot] (4x4)
  // A_tilde = [[1, 1, dt, dt^2/2 - zc/g], [0, 1, dt, dt^2/2], [0, 0, 1, dt], [0, 0, 0, 1]]
  const dt2 = 0.5 * effectiveDt * effectiveDt;
  const dt3 = (effectiveDt * effectiveDt * effectiveDt) / 6;
  const A = [
    [1, 1, effectiveDt, dt2 - zcOverG],
    [0, 1, effectiveDt, dt2],
    [0, 0, 1, effectiveDt],
    [0, 0, 0, 1],
  ];
  const B = [dt3 - effectiveDt * zcOverG, dt3, dt2, effectiveDt];

  const Qe = 1.0;
  const R = 1e-6;
  // Riccati iteration for 4x4 P (flat row-major)
  let P = new Float64Array(16);
  P[0] = Qe;

  for (let iter = 0; iter < 400; iter++) {
    let btpb = R;
    for (let i = 0; i < 4; i++) {
      let s = 0;
      for (let j = 0; j < 4; j++) s += (P[i * 4 + j] ?? 0) * (B[j] ?? 0);
      btpb += (B[i] ?? 0) * s;
    }

    const PA = new Float64Array(16);
    for (let i = 0; i < 4; i++) {
      for (let j = 0; j < 4; j++) {
        let s = 0;
        for (let k = 0; k < 4; k++) s += (P[i * 4 + k] ?? 0) * (A[k]?.[j] ?? 0);
        PA[i * 4 + j] = s;
      }
    }

    const BtPA = [0, 0, 0, 0];
    for (let j = 0; j < 4; j++) {
      let s = 0;
      for (let i = 0; i < 4; i++) s += (B[i] ?? 0) * (PA[i * 4 + j] ?? 0);
      BtPA[j] = s;
    }

    const nextP = new Float64Array(16);
    for (let i = 0; i < 4; i++) {
      for (let j = 0; j < 4; j++) {
        let atpa = 0;
        for (let k = 0; k < 4; k++) atpa += (A[k]?.[i] ?? 0) * (PA[k * 4 + j] ?? 0);
        nextP[i * 4 + j] = atpa - ((BtPA[i] ?? 0) * (BtPA[j] ?? 0)) / btpb;
      }
    }
    nextP[0] = (nextP[0] ?? 0) + Qe;
    P = nextP;
  }

  let btpb = R;
  for (let i = 0; i < 4; i++) {
    let s = 0;
    for (let j = 0; j < 4; j++) s += (P[i * 4 + j] ?? 0) * (B[j] ?? 0);
    btpb += (B[i] ?? 0) * s;
  }
  const K = [0, 0, 0, 0];
  for (let j = 0; j < 4; j++) {
    let s = 0;
    for (let i = 0; i < 4; i++) {
      let pa = 0;
      for (let k = 0; k < 4; k++) pa += (P[i * 4 + k] ?? 0) * (A[k]?.[j] ?? 0);
      s += (B[i] ?? 0) * pa;
    }
    K[j] = s / btpb;
  }

  // Ac = A - B * K
  const Ac = Array.from({ length: 4 }, (_, i) =>
    Array.from({ length: 4 }, (_, j) => (A[i]?.[j] ?? 0) - (B[i] ?? 0) * (K[j] ?? 0)),
  );

  const gp = new Float64Array(PREVIEW_STEPS);
  let X = [-(P[0] ?? 0), -(P[4] ?? 0), -(P[8] ?? 0), -(P[12] ?? 0)];
  for (let j = 0; j < PREVIEW_STEPS; j++) {
    let bx = 0;
    for (let i = 0; i < 4; i++) bx += (B[i] ?? 0) * (X[i] ?? 0);
    gp[j] = bx / btpb;

    const nextX = [0, 0, 0, 0];
    for (let i = 0; i < 4; i++) {
      let s = 0;
      for (let k = 0; k < 4; k++) s += (Ac[k]?.[i] ?? 0) * (X[k] ?? 0);
      nextX[i] = s;
    }
    X = nextX;
  }

  cachedGains = {
    gi: K[0] ?? 0,
    gx: [K[1] ?? 0, K[2] ?? 0, K[3] ?? 0],
    gp,
  };
  cachedGainsDt = effectiveDt;
  return cachedGains;
}

export interface Footstep {
  readonly x: number;
  readonly y: number;
  readonly z: number;
  readonly yaw: number;
  readonly foot: 'l' | 'r';
}

export interface HumanoidControlParams {
  readonly speed: number;
  readonly turnRateRad: number;
  readonly stepLength: number;
  readonly stepHeight: number;
  readonly terrain?: TerrainConfig;
}

export interface HumanoidState {
  // LIPM state in X and Y
  cx: number;
  vx: number;
  ax: number;
  errSumX: number;
  cy: number;
  vy: number;
  ay: number;
  errSumY: number;
  pelvisZ: number;
  pelvisYaw: number;

  stepTimer: number;
  swingFoot: 'l' | 'r';
  leftFoot: Footstep;
  rightFoot: Footstep;
  swingStart: Footstep;
  swingTarget: Footstep;
  futureSteps: Footstep[];

  zmpOutsideTimer: number;
  fallen: boolean;
}

export interface HumanoidStepOutput {
  readonly leftLeg: HumanoidLegAngles;
  readonly rightLeg: HumanoidLegAngles;
  readonly leftArmPitch: number;
  readonly rightArmPitch: number;
  readonly pelvisPos: Vec3;
  readonly pelvisYaw: number;
  readonly zmp: Point2D;
  readonly stability: SupportStability;
  readonly fallen: boolean;
  readonly leftFootWorld: Vec3;
  readonly rightFootWorld: Vec3;
}

export function createHumanoidState(): HumanoidState {
  const leftFoot: Footstep = { x: 0, y: HIP_Y_OFFSET, z: 0, yaw: 0, foot: 'l' };
  const rightFoot: Footstep = { x: 0, y: -HIP_Y_OFFSET, z: 0, yaw: 0, foot: 'r' };
  return {
    cx: 0,
    vx: 0,
    ax: 0,
    errSumX: 0,
    cy: 0,
    vy: 0,
    ay: 0,
    errSumY: 0,
    pelvisZ: COM_HEIGHT + PELVIS_Z_OFFSET,
    pelvisYaw: 0,
    stepTimer: 0,
    swingFoot: 'l',
    leftFoot,
    rightFoot,
    swingStart: leftFoot,
    swingTarget: leftFoot,
    futureSteps: [],
    zmpOutsideTimer: 0,
    fallen: false,
  };
}

export function pushHumanoid(state: HumanoidState, impulseVx: number, impulseVy: number): void {
  state.vx += impulseVx;
  state.vy += impulseVy;
}

function quintic(s: number): number {
  const t = clamp(s, 0, 1);
  return t * t * t * (10 + t * (-15 + 6 * t));
}

function planNextFootstep(
  prev: Footstep,
  foot: 'l' | 'r',
  stepLen: number,
  turnDelta: number,
  terrain: TerrainConfig,
): Footstep {
  const yaw = prev.yaw + turnDelta;
  const sideSign = foot === 'l' ? 1 : -1;
  // Advance from midpoint between feet
  const c = Math.cos(yaw);
  const s = Math.sin(yaw);
  const cx = prev.x + c * stepLen;
  const cy = prev.y + s * stepLen;
  // Offset laterally from previous opposite foot by 2 * HIP_Y_OFFSET
  const x = cx - s * (2 * HIP_Y_OFFSET * sideSign);
  const y = cy + c * (2 * HIP_Y_OFFSET * sideSign);
  const z = sampleTerrain(x, y, terrain).height;
  return { x, y, z, yaw, foot };
}

export function stepHumanoid(
  state: HumanoidState,
  params: HumanoidControlParams,
  dt: number = FIXED_TIMESTEP,
): HumanoidStepOutput {
  const terrain = params.terrain ?? DEFAULT_TERRAIN_CONFIG;
  const gains = getPreviewGains(dt);

  const effectiveStepLen = clamp(params.speed * STEP_DURATION_S, 0, Math.min(0.28, params.stepLength));
  const turnPerStep = params.turnRateRad * STEP_DURATION_S;

  // Ensure rolling horizon of 5 future footsteps
  if (state.futureSteps.length === 0) {
    let prev = state.rightFoot;
    let nextFoot: 'l' | 'r' = 'l';
    for (let i = 0; i < 6; i++) {
      const next = planNextFootstep(prev, nextFoot, effectiveStepLen, turnPerStep, terrain);
      state.futureSteps.push(next);
      prev = next;
      nextFoot = nextFoot === 'l' ? 'r' : 'l';
    }
    state.swingStart = state.leftFoot;
    state.swingTarget = state.futureSteps[0] ?? state.leftFoot;
  }

  state.stepTimer += dt;
  if (state.stepTimer >= STEP_DURATION_S) {
    state.stepTimer -= STEP_DURATION_S;
    if (state.swingFoot === 'l') {
      state.leftFoot = state.swingTarget;
      state.swingFoot = 'r';
      state.swingStart = state.rightFoot;
    } else {
      state.rightFoot = state.swingTarget;
      state.swingFoot = 'l';
      state.swingStart = state.leftFoot;
    }
    state.futureSteps.shift();
    const last = state.futureSteps[state.futureSteps.length - 1] ?? state.swingStart;
    const tailFoot: 'l' | 'r' = last.foot === 'l' ? 'r' : 'l';
    state.futureSteps.push(planNextFootstep(last, tailFoot, effectiveStepLen, turnPerStep, terrain));
    state.swingTarget = state.futureSteps[0] ?? state.swingStart;
  }

  const stanceFoot = state.swingFoot === 'l' ? state.rightFoot : state.leftFoot;

  // Build preview ZMP reference horizon from current stance + future footsteps
  const zmpPx = state.cx - (COM_HEIGHT / GRAVITY) * state.ax;
  const zmpPy = state.cy - (COM_HEIGHT / GRAVITY) * state.ay;
  const errX = zmpPx - stanceFoot.x;
  const errY = zmpPy - stanceFoot.y;
  state.errSumX += errX;
  state.errSumY += errY;

  let prevSumX = 0;
  let prevSumY = 0;
  const stepIdxOffset = state.stepTimer;
  for (let j = 0; j < PREVIEW_STEPS; j++) {
    const tFuture = stepIdxOffset + (j + 1) * dt;
    const futureStepIdx = Math.floor(tFuture / STEP_DURATION_S);
    const refFoot =
      futureStepIdx === 0
        ? stanceFoot
        : (state.futureSteps[Math.min(futureStepIdx - 1, state.futureSteps.length - 1)] ?? stanceFoot);
    const g = gains.gp[j] ?? 0;
    prevSumX += g * refFoot.x;
    prevSumY += g * refFoot.y;
  }

  const ux =
    -gains.gi * state.errSumX -
    (gains.gx[0] * state.cx + gains.gx[1] * state.vx + gains.gx[2] * state.ax) -
    prevSumX;
  const uy =
    -gains.gi * state.errSumY -
    (gains.gx[0] * state.cy + gains.gx[1] * state.vy + gains.gx[2] * state.ay) -
    prevSumY;

  const dt2 = 0.5 * dt * dt;
  const dt3 = (dt * dt * dt) / 6;
  state.cx += state.vx * dt + state.ax * dt2 + ux * dt3;
  state.vx += state.ax * dt + ux * dt2;
  state.ax += ux * dt;

  state.cy += state.vy * dt + state.ay * dt2 + uy * dt3;
  state.vy += state.ay * dt + uy * dt2;
  state.ay += uy * dt;

  // Compute swing foot pose with quintic polynomial and double-support dwell
  const phase = state.stepTimer / STEP_DURATION_S;
  const inDoubleSupport = phase < DOUBLE_SUPPORT_RATIO;
  const swingS = inDoubleSupport ? 0 : (phase - DOUBLE_SUPPORT_RATIO) / (1 - DOUBLE_SUPPORT_RATIO);
  const qS = quintic(swingS);
  const liftZ = Math.sin(Math.PI * swingS) * params.stepHeight;

  const swingPos: Footstep = {
    x: state.swingStart.x + (state.swingTarget.x - state.swingStart.x) * qS,
    y: state.swingStart.y + (state.swingTarget.y - state.swingStart.y) * qS,
    z: state.swingStart.z + (state.swingTarget.z - state.swingStart.z) * qS + liftZ,
    yaw: state.swingStart.yaw + (state.swingTarget.yaw - state.swingStart.yaw) * qS,
    foot: state.swingFoot,
  };

  const leftWorld = state.swingFoot === 'l' ? swingPos : state.leftFoot;
  const rightWorld = state.swingFoot === 'r' ? swingPos : state.rightFoot;

  const targetPelvisZ = Math.min(leftWorld.z, rightWorld.z) + COM_HEIGHT + PELVIS_Z_OFFSET;
  state.pelvisZ += (targetPelvisZ - state.pelvisZ) * Math.min(1, dt * 8);
  const targetYaw = 0.5 * (leftWorld.yaw + rightWorld.yaw);
  state.pelvisYaw += (targetYaw - state.pelvisYaw) * Math.min(1, dt * 8);

  const pelvisPos: Vec3 = { x: state.cx, y: state.cy, z: state.pelvisZ };
  const c = Math.cos(state.pelvisYaw);
  const s = Math.sin(state.pelvisYaw);

  const leftHip: Vec3 = {
    x: pelvisPos.x - s * HIP_Y_OFFSET,
    y: pelvisPos.y + c * HIP_Y_OFFSET,
    z: pelvisPos.z - 0.04,
  };
  const rightHip: Vec3 = {
    x: pelvisPos.x + s * HIP_Y_OFFSET,
    y: pelvisPos.y - c * HIP_Y_OFFSET,
    z: pelvisPos.z - 0.04,
  };

  const leftLeg = solveHumanoidLegIk(
    leftHip,
    state.pelvisYaw,
    { x: leftWorld.x, y: leftWorld.y, z: leftWorld.z + FOOT_SOLE_HEIGHT },
    leftWorld.yaw,
  ).angles;
  const rightLeg = solveHumanoidLegIk(
    rightHip,
    state.pelvisYaw,
    { x: rightWorld.x, y: rightWorld.y, z: rightWorld.z + FOOT_SOLE_HEIGHT },
    rightWorld.yaw,
  ).angles;

  // Support polygon from stance foot rectangle (or both feet during double support)
  const supportPts: Point2D[] = [];
  const addFootHull = (f: Footstep) => {
    const fc = Math.cos(f.yaw);
    const fs = Math.sin(f.yaw);
    for (const [lx, ly] of [[-0.06, -0.04], [0.1, -0.04], [0.1, 0.04], [-0.06, 0.04]] as const) {
      supportPts.push({ x: f.x + fc * lx - fs * ly, y: f.y + fs * lx + fc * ly });
    }
  };
  addFootHull(stanceFoot);
  if (inDoubleSupport || params.speed < 1e-3) {
    addFootHull(state.swingFoot === 'l' ? state.leftFoot : state.rightFoot);
  }

  const zmp: Point2D = {
    x: state.cx - (COM_HEIGHT / GRAVITY) * state.ax,
    y: state.cy - (COM_HEIGHT / GRAVITY) * state.ay,
  };
  const stability = computeSupportStability(supportPts, zmp);

  if (stability.marginMetres < -ZMP_OUTSIDE_LIMIT_M) {
    state.zmpOutsideTimer += dt;
    if (state.zmpOutsideTimer >= ZMP_FALL_TIME_S) {
      state.fallen = true;
    }
  } else {
    state.zmpOutsideTimer = Math.max(0, state.zmpOutsideTimer - dt * 2);
  }

  // Counter-phase arm swing proportional to stride
  const armAmp = clamp(params.speed * 1.2, 0, 0.45);
  const swingArm = Math.cos(Math.PI * swingS) * armAmp;
  const leftArmPitch = state.swingFoot === 'l' ? swingArm : -swingArm;
  const rightArmPitch = -leftArmPitch;

  return {
    leftLeg,
    rightLeg,
    leftArmPitch,
    rightArmPitch,
    pelvisPos,
    pelvisYaw: state.pelvisYaw,
    zmp,
    stability,
    fallen: state.fallen,
    leftFootWorld: leftWorld,
    rightFootWorld: rightWorld,
  };
}
