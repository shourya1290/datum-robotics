import {
  solveQuadrupedLegIk,
  type QuadrupedLegDims,
  type Vec3,
} from '@datum/kinematics';
import {
  DEFAULT_TERRAIN_CONFIG,
  fitPlaneToFeet,
  generateTerrainBlocks,
  sampleTerrain,
  type TerrainBlock,
  type TerrainConfig,
} from './terrain.js';
import {
  computeGaitTiming,
  evaluateStanceLine,
  evaluateSwingBezier,
  type GaitLimits,
  type GaitTimingResult,
} from './trajectory.js';

export type QuadLegId = 'fl' | 'fr' | 'rl' | 'rr';
export type QuadGaitName = 'walk' | 'trot' | 'custom';

export interface QuadLegMount {
  readonly id: QuadLegId;
  readonly hipX: number;
  readonly hipY: number;
  readonly sideSign: 1 | -1;
}

export const QUADRUPED_LEG_DIMS: QuadrupedLegDims = {
  hipOffsetY: 0.06,
  thigh: 0.18,
  shin: 0.18,
};

export const QUADRUPED_LIMITS: GaitLimits = {
  maxStepLength: 0.24,
  maxStepHeight: 0.12,
  maxJointVelocityRadPerSec: 6.0,
  effectiveLegLeverM: 0.18,
};

export const QUADRUPED_MOUNTS: readonly QuadLegMount[] = [
  { id: 'fl', hipX: 0.18, hipY: 0.08, sideSign: 1 },
  { id: 'fr', hipX: 0.18, hipY: -0.08, sideSign: -1 },
  { id: 'rl', hipX: -0.18, hipY: 0.08, sideSign: 1 },
  { id: 'rr', hipX: -0.18, hipY: -0.08, sideSign: -1 },
];

/**
 * Quadruped Walk (duty = 3/4): rear-left, front-left, rear-right, front-right,
 * a quarter cycle apart so no two swings overlap.
 */
export const QUAD_WALK_PHASES: Record<QuadLegId, number> = {
  rl: 0.0,
  fl: 0.25,
  rr: 0.5,
  fr: 0.75,
};

/**
 * Quadruped Trot (duty = 1/2): diagonal pairs move together, half a cycle apart.
 */
export const QUAD_TROT_PHASES: Record<QuadLegId, number> = {
  fl: 0.0,
  rr: 0.0,
  fr: 0.5,
  rl: 0.5,
};

export const QUAD_GAIT_PRESETS: Record<Exclude<QuadGaitName, 'custom'>, {
  readonly dutyFactor: number;
  readonly phases: Readonly<Record<QuadLegId, number>>;
}> = {
  walk: { dutyFactor: 0.75, phases: QUAD_WALK_PHASES },
  trot: { dutyFactor: 0.5, phases: QUAD_TROT_PHASES },
};

export interface QuadrupedControlParams {
  readonly speed: number;
  readonly turnRateRad: number;
  readonly stepLength: number;
  readonly stepHeight: number;
  readonly dutyFactor: number;
  readonly bodyHeight: number;
  readonly bodyPitchLeanRad?: number;
  readonly bodyRollLeanRad?: number;
  readonly terrain?: TerrainConfig;
  readonly phaseOffsets: Readonly<Record<QuadLegId, number>>;
}

export interface QuadrupedLegOutput {
  readonly id: QuadLegId;
  readonly angles: readonly [number, number, number];
  readonly reachable: boolean;
  readonly inStance: boolean;
  readonly worldFoot: Vec3;
}

export interface QuadrupedState {
  worldX: number;
  worldY: number;
  worldZ: number;
  worldYaw: number;
  bodyPitch: number;
  bodyRoll: number;
  cyclePhase: number;
  cachedSeed?: number;
  cachedBlocks?: TerrainBlock[];
}

export interface QuadrupedStepOutput {
  readonly timing: GaitTimingResult;
  readonly legs: readonly QuadrupedLegOutput[];
  readonly allReachable: boolean;
  readonly minFriction: number;
}

export function createQuadrupedState(): QuadrupedState {
  return {
    worldX: 0,
    worldY: 0,
    worldZ: 0.26,
    worldYaw: 0,
    bodyPitch: 0,
    bodyRoll: 0,
    cyclePhase: 0,
  };
}

export function stepQuadruped(
  state: QuadrupedState,
  params: QuadrupedControlParams,
  dt: number,
): QuadrupedStepOutput {
  const timing = computeGaitTiming(
    params.speed,
    params.stepLength,
    params.stepHeight,
    params.dutyFactor,
    QUADRUPED_LIMITS,
  );

  const terrain = params.terrain ?? DEFAULT_TERRAIN_CONFIG;
  if (terrain.kind === 'blocks' && state.cachedSeed !== terrain.seed) {
    state.cachedSeed = terrain.seed;
    state.cachedBlocks = generateTerrainBlocks(terrain.seed);
  }

  const cosYaw = Math.cos(state.worldYaw);
  const sinYaw = Math.sin(state.worldYaw);
  state.worldX += timing.speed * cosYaw * dt;
  state.worldY += timing.speed * sinYaw * dt;
  state.worldYaw += params.turnRateRad * dt;

  if (Number.isFinite(timing.periodSeconds) && timing.periodSeconds > 0) {
    state.cyclePhase = (state.cyclePhase + dt / timing.periodSeconds) % 1;
  }

  const halfStroke = timing.stepLength * 0.5;
  const beta = timing.dutyFactor;
  const wc = Math.cos(state.worldYaw);
  const ws = Math.sin(state.worldYaw);

  let allReachable = true;
  let minFriction = 1.0;
  const stanceWorldFeet: Vec3[] = [];

  // First pass: ray-cast terrain under each foot to determine landing height
  const footTargets = QUADRUPED_MOUNTS.map((mount) => {
    const offset = params.phaseOffsets[mount.id] ?? 0;
    const legPhase = (state.cyclePhase + offset + 1) % 1;
    const inStance = legPhase < beta;

    const traj = inStance
      ? evaluateStanceLine(legPhase / beta, halfStroke, -halfStroke)
      : evaluateSwingBezier(
          (legPhase - beta) / (1 - beta),
          -halfStroke,
          halfStroke,
          timing.stepHeight,
        );

    const turnStrokeY =
      Number.isFinite(timing.periodSeconds) && timing.periodSeconds > 0
        ? params.turnRateRad * mount.hipX * timing.periodSeconds * beta * 0.5
        : 0;
    const yOffset = inStance
      ? turnStrokeY * (1 - 2 * (legPhase / beta))
      : turnStrokeY * (-1 + 2 * ((legPhase - beta) / (1 - beta)));

    const bx = mount.hipX + traj.x;
    const by = mount.hipY + mount.sideSign * QUADRUPED_LEG_DIMS.hipOffsetY + yOffset;
    const wx = state.worldX + wc * bx - ws * by;
    const wy = state.worldY + ws * bx + wc * by;

    const sample = sampleTerrain(wx, wy, terrain, state.cachedBlocks);
    if (inStance && sample.friction < minFriction) minFriction = sample.friction;

    const worldZ = sample.height + traj.z;
    const worldFoot: Vec3 = { x: wx, y: wy, z: worldZ };
    if (inStance) stanceWorldFeet.push(worldFoot);

    return { mount, inStance, bx, by, worldFoot };
  });

  // Fit plane through stance feet and smooth body height, pitch, and roll
  if (stanceWorldFeet.length > 0) {
    const plane = fitPlaneToFeet(stanceWorldFeet);
    const targetZ = plane.meanZ + params.bodyHeight;
    const targetPitch = plane.pitchRad + (params.bodyPitchLeanRad ?? 0);
    const targetRoll = plane.rollRad + (params.bodyRollLeanRad ?? 0);
    const alpha = Math.min(1, dt * 8);
    state.worldZ += (targetZ - state.worldZ) * alpha;
    state.bodyPitch += (targetPitch - state.bodyPitch) * alpha;
    state.bodyRoll += (targetRoll - state.bodyRoll) * alpha;
  }

  const legs: QuadrupedLegOutput[] = footTargets.map(({ mount, inStance, bx, by, worldFoot }) => {
    // Express foot relative to hip in body-tilted frame
    const localZ =
      worldFoot.z -
      state.worldZ +
      bx * Math.sin(state.bodyPitch) -
      by * Math.sin(state.bodyRoll);
    const hipFoot: Vec3 = {
      x: bx - mount.hipX,
      y: by - mount.hipY,
      z: localZ,
    };

    const dims: QuadrupedLegDims = {
      hipOffsetY: mount.sideSign * QUADRUPED_LEG_DIMS.hipOffsetY,
      thigh: QUADRUPED_LEG_DIMS.thigh,
      shin: QUADRUPED_LEG_DIMS.shin,
    };
    const ik = solveQuadrupedLegIk(hipFoot, dims, true);
    if (!ik.reachable) allReachable = false;

    return {
      id: mount.id,
      angles: ik.angles,
      reachable: ik.reachable,
      inStance,
      worldFoot,
    };
  });

  return { timing, legs, allReachable, minFriction };
}
