import {
  solveHexapodLegIk,
  type HexapodLegDims,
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
  type GaitTimingResult,
} from './trajectory.js';

export type HexLegId = 'fl' | 'ml' | 'rl' | 'fr' | 'mr' | 'rr';

export interface HexLegMount {
  readonly id: HexLegId;
  readonly hipX: number;
  readonly hipY: number;
  readonly mountYaw: number;
  readonly neutralBodyFoot: Vec3;
}

export const HEXAPOD_LEG_DIMS: HexapodLegDims = {
  coxa: 0.06,
  femur: 0.14,
  tibia: 0.2,
};

export const HEXAPOD_MOUNTS: readonly HexLegMount[] = [
  {
    id: 'fl',
    hipX: 0.14,
    hipY: 0.09,
    mountYaw: Math.PI / 4,
    neutralBodyFoot: { x: 0.28, y: 0.23, z: -0.14 },
  },
  {
    id: 'ml',
    hipX: 0.0,
    hipY: 0.11,
    mountYaw: Math.PI / 2,
    neutralBodyFoot: { x: 0.0, y: 0.31, z: -0.14 },
  },
  {
    id: 'rl',
    hipX: -0.14,
    hipY: 0.09,
    mountYaw: (3 * Math.PI) / 4,
    neutralBodyFoot: { x: -0.28, y: 0.23, z: -0.14 },
  },
  {
    id: 'fr',
    hipX: 0.14,
    hipY: -0.09,
    mountYaw: -Math.PI / 4,
    neutralBodyFoot: { x: 0.28, y: -0.23, z: -0.14 },
  },
  {
    id: 'mr',
    hipX: 0.0,
    hipY: -0.11,
    mountYaw: -Math.PI / 2,
    neutralBodyFoot: { x: 0.0, y: -0.31, z: -0.14 },
  },
  {
    id: 'rr',
    hipX: -0.14,
    hipY: -0.09,
    mountYaw: (-3 * Math.PI) / 4,
    neutralBodyFoot: { x: -0.28, y: -0.23, z: -0.14 },
  },
];

export type HexGaitName = 'tripod' | 'ripple' | 'wave' | 'custom';

export const TRIPOD_PHASES: Record<HexLegId, number> = {
  fl: 0.0,
  mr: 0.0,
  rl: 0.0,
  fr: 0.5,
  ml: 0.5,
  rr: 0.5,
};

/**
 * Ripple gait (duty = 2/3): each leg on a side starts swing when the previous
 * leg on that side finishes; opposite side runs half a cycle later.
 */
export const RIPPLE_PHASES: Record<HexLegId, number> = {
  rl: 0.0,
  ml: 1 / 3,
  fl: 2 / 3,
  rr: 0.5,
  mr: (0.5 + 1 / 3) % 1,
  fr: (0.5 + 2 / 3) % 1,
};

/**
 * Wave gait (duty = 5/6): one leg swings at a time in sequence,
 * opposite side half a cycle later.
 */
export const WAVE_PHASES: Record<HexLegId, number> = {
  rl: 0.0,
  ml: 1 / 6,
  fl: 2 / 6,
  rr: 0.5,
  mr: 4 / 6,
  fr: 5 / 6,
};

export const HEX_GAIT_PRESETS: Record<Exclude<HexGaitName, 'custom'>, {
  readonly dutyFactor: number;
  readonly phases: Readonly<Record<HexLegId, number>>;
}> = {
  tripod: { dutyFactor: 0.5, phases: TRIPOD_PHASES },
  ripple: { dutyFactor: 2 / 3, phases: RIPPLE_PHASES },
  wave: { dutyFactor: 5 / 6, phases: WAVE_PHASES },
};

export interface HexapodControlParams {
  readonly speed: number;
  readonly turnRateRad: number;
  readonly stepLength: number;
  readonly stepHeight: number;
  readonly dutyFactor: number;
  readonly bodyHeight: number;
  readonly bodyPitchLeanRad?: number;
  readonly bodyRollLeanRad?: number;
  readonly terrain?: TerrainConfig;
  readonly phaseOffsets: Readonly<Record<HexLegId, number>>;
}

export interface HexapodLegOutput {
  readonly id: HexLegId;
  readonly angles: readonly [number, number, number];
  readonly reachable: boolean;
  readonly inStance: boolean;
  readonly localFoot: Vec3;
  readonly worldFoot: Vec3;
}

export interface HexapodState {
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

export interface HexapodStepOutput {
  readonly timing: GaitTimingResult;
  readonly legs: readonly HexapodLegOutput[];
  readonly allReachable: boolean;
  readonly minFriction: number;
}

export function createHexapodState(): HexapodState {
  return {
    worldX: 0,
    worldY: 0,
    worldZ: 0.14,
    worldYaw: 0,
    bodyPitch: 0,
    bodyRoll: 0,
    cyclePhase: 0,
  };
}

export function stepHexapod(
  state: HexapodState,
  params: HexapodControlParams,
  dt: number,
): HexapodStepOutput {
  const timing = computeGaitTiming(
    params.speed,
    params.stepLength,
    params.stepHeight,
    params.dutyFactor,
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

  const footTargets = HEXAPOD_MOUNTS.map((mount) => {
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
        ? params.turnRateRad * mount.neutralBodyFoot.x * timing.periodSeconds * beta * 0.5
        : 0;
    const yOffset = inStance
      ? turnStrokeY * (1 - 2 * (legPhase / beta))
      : turnStrokeY * (-1 + 2 * ((legPhase - beta) / (1 - beta)));

    const bx = mount.neutralBodyFoot.x + traj.x;
    const by = mount.neutralBodyFoot.y + yOffset;
    const wx = state.worldX + wc * bx - ws * by;
    const wy = state.worldY + ws * bx + wc * by;

    const sample = sampleTerrain(wx, wy, terrain, state.cachedBlocks);
    if (inStance && sample.friction < minFriction) minFriction = sample.friction;

    const worldFoot: Vec3 = { x: wx, y: wy, z: sample.height + traj.z };
    if (inStance) stanceWorldFeet.push(worldFoot);

    return { mount, inStance, bx, by, worldFoot };
  });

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

  const legs: HexapodLegOutput[] = footTargets.map(({ mount, inStance, bx, by, worldFoot }) => {
    const localZ =
      worldFoot.z -
      state.worldZ +
      bx * Math.sin(state.bodyPitch) -
      by * Math.sin(state.bodyRoll);
    const bodyFoot: Vec3 = { x: bx, y: by, z: localZ };

    const dx = bodyFoot.x - mount.hipX;
    const dy = bodyFoot.y - mount.hipY;
    const c = Math.cos(-mount.mountYaw);
    const s = Math.sin(-mount.mountYaw);
    const hipFoot: Vec3 = {
      x: c * dx - s * dy,
      y: s * dx + c * dy,
      z: bodyFoot.z,
    };

    const ik = solveHexapodLegIk(hipFoot, HEXAPOD_LEG_DIMS, true);
    if (!ik.reachable) allReachable = false;

    return {
      id: mount.id,
      angles: ik.angles,
      reachable: ik.reachable,
      inStance,
      localFoot: bodyFoot,
      worldFoot,
    };
  });

  return { timing, legs, allReachable, minFriction };
}
