import { clamp, degToRad, type Vec3 } from '@datum/kinematics';
import { createSeededRng } from './prng.js';

export type TerrainKind =
  | 'flat'
  | 'blocks'
  | 'stairs'
  | 'rocks'
  | 'slope'
  | 'low_friction';

export interface TerrainConfig {
  readonly kind: TerrainKind;
  readonly seed: number;
  readonly stairRise: number;
  readonly stairRun: number;
  readonly slopeAngleDeg: number;
  readonly rockHeight: number;
  readonly stream?: TerrainStreamState;
}

export const DEFAULT_TERRAIN_CONFIG: TerrainConfig = {
  kind: 'flat',
  seed: 42,
  stairRise: 0.035,
  stairRun: 0.26,
  slopeAngleDeg: 10,
  rockHeight: 0.045,
};

/** Configurable streaming parameters (in metres) for progressive terrain generation. */
export const TERRAIN_STREAM_CONFIG = {
  startClearanceM: 0.6,
  chunkLengthM: 4.0,
  lookaheadM: 12.0,
  cleanupBehindM: 8.0,
  stairsStepCount: 10,
  chunkWidthM: 2.2,
} as const;

export interface TerrainSample {
  readonly height: number;
  readonly friction: number;
}

function hash2D(ix: number, iy: number, seed: number): number {
  let h = (ix * 374761393 + iy * 668265263 + seed * 1442695041) | 0;
  h = (h ^ (h >>> 13)) * 1274126177;
  h = h ^ (h >>> 16);
  return (h >>> 0) / 4294967296;
}

function valueNoise2D(x: number, y: number, seed: number): number {
  const ix = Math.floor(x);
  const iy = Math.floor(y);
  const fx = x - ix;
  const fy = y - iy;
  const ux = fx * fx * (3 - 2 * fx);
  const uy = fy * fy * (3 - 2 * fy);

  const v00 = hash2D(ix, iy, seed);
  const v10 = hash2D(ix + 1, iy, seed);
  const v01 = hash2D(ix, iy + 1, seed);
  const v11 = hash2D(ix + 1, iy + 1, seed);

  const a = v00 + (v10 - v00) * ux;
  const b = v01 + (v11 - v01) * ux;
  return a + (b - a) * uy;
}

export interface TerrainBlock {
  readonly cx: number;
  readonly cy: number;
  readonly sx: number;
  readonly sy: number;
  readonly height: number;
}

export function generateTerrainBlocks(
  seed: number,
  startX = 0.5,
  lengthM = 3.5,
  count = 28,
): TerrainBlock[] {
  const rng = createSeededRng(seed);
  const blocks: TerrainBlock[] = [];
  for (let i = 0; i < count; i++) {
    const cx = startX + rng() * lengthM;
    const cy = (rng() - 0.5) * 1.6;
    const sx = 0.16 + rng() * 0.24;
    const sy = 0.16 + rng() * 0.24;
    const height = 0.02 + rng() * 0.045;
    blocks.push({ cx, cy, sx, sy, height });
  }
  return blocks;
}

export interface TerrainChunk {
  readonly index: number;
  readonly startX: number;
  readonly endX: number;
  readonly kind: TerrainKind;
  readonly baseZ: number;
  readonly endZ: number;
  readonly blocks: readonly TerrainBlock[];
}

export interface TerrainStreamState {
  readonly anchorX: number;
  readonly config: TerrainConfig;
  readonly chunks: Map<number, TerrainChunk>;
}

function chunkSeed(baseSeed: number, index: number): number {
  return (baseSeed ^ Math.imul(index + 1, 2654435761)) >>> 0;
}

function buildChunk(index: number, anchorX: number, config: TerrainConfig): TerrainChunk {
  const len = TERRAIN_STREAM_CONFIG.chunkLengthM;
  const startX = anchorX + index * len;
  const endX = startX + len;

  let baseZ = 0;
  let endZ = 0;
  if (config.kind === 'stairs') {
    const stepH = TERRAIN_STREAM_CONFIG.stairsStepCount * config.stairRise;
    // Alternate climbing and descending/plateau chunks so height stays bounded over 50m+
    const isUp = index % 2 === 0;
    baseZ = isUp ? 0 : stepH;
    endZ = isUp ? stepH : 0;
  } else if (config.kind === 'slope') {
    const rad = degToRad(clamp(config.slopeAngleDeg, -25, 25));
    const rampRise = (len * 0.5) * Math.tan(rad);
    const isUp = index % 2 === 0;
    baseZ = isUp ? 0 : rampRise;
    endZ = isUp ? rampRise : 0;
  }

  const blocks =
    config.kind === 'blocks'
      ? generateTerrainBlocks(chunkSeed(config.seed, index), startX + 0.25, len - 0.5, 22)
      : [];

  return {
    index,
    startX,
    endX,
    kind: config.kind,
    baseZ,
    endZ,
    blocks,
  };
}

/**
 * Create a progressive terrain stream anchored just ahead of `robotX`.
 * Decoupled from robot type (works identically for Hex, Quad, and Humanoid).
 */
export function createTerrainStream(config: TerrainConfig, robotX = 0): TerrainStreamState {
  const stream: TerrainStreamState = {
    anchorX: robotX + TERRAIN_STREAM_CONFIG.startClearanceM,
    config,
    chunks: new Map(),
  };
  updateTerrainStream(stream, robotX);
  return stream;
}

/**
 * Stream in chunks ahead of `robotX` up to `lookaheadM` and remove chunks
 * farther than `cleanupBehindM` behind `robotX`.
 */
export function updateTerrainStream(
  stream: TerrainStreamState,
  robotX: number,
): { added: TerrainChunk[]; removedIndices: number[] } {
  if (stream.config.kind === 'flat') {
    const removedIndices = Array.from(stream.chunks.keys());
    stream.chunks.clear();
    return { added: [], removedIndices };
  }

  const len = TERRAIN_STREAM_CONFIG.chunkLengthM;
  const minKeepX = robotX - TERRAIN_STREAM_CONFIG.cleanupBehindM;
  const maxLoadX = robotX + TERRAIN_STREAM_CONFIG.lookaheadM;

  const removedIndices: number[] = [];
  for (const [idx, chunk] of stream.chunks) {
    if (chunk.endX < minKeepX) {
      stream.chunks.delete(idx);
      removedIndices.push(idx);
    }
  }

  const minIdx = Math.max(0, Math.floor((minKeepX - stream.anchorX) / len));
  const maxIdx = Math.max(-1, Math.floor((maxLoadX - stream.anchorX) / len));

  const added: TerrainChunk[] = [];
  for (let idx = minIdx; idx <= maxIdx; idx++) {
    if (!stream.chunks.has(idx)) {
      const ch = buildChunk(idx, stream.anchorX, stream.config);
      stream.chunks.set(idx, ch);
      added.push(ch);
    }
  }

  return { added, removedIndices };
}

function sampleChunk(x: number, y: number, chunk: TerrainChunk, config: TerrainConfig): TerrainSample {
  const localX = x - chunk.startX;
  const len = chunk.endX - chunk.startX;

  switch (chunk.kind) {
    case 'flat':
      return { height: 0, friction: 0.9 };

    case 'low_friction': {
      const onPatch = localX >= 0.4 && localX <= len - 0.4 && Math.abs(y) <= 0.65;
      return { height: 0, friction: onPatch ? 0.15 : 0.9 };
    }

    case 'stairs': {
      const run = Math.max(0.12, config.stairRun);
      const nSteps = TERRAIN_STREAM_CONFIG.stairsStepCount;
      const stairLen = nSteps * run;
      if (chunk.index % 2 === 0) {
        // Ascending stairs, then flat top landing to end of chunk
        if (localX >= stairLen) return { height: chunk.endZ, friction: 0.9 };
        const stepIdx = Math.min(nSteps, Math.floor(localX / run) + 1);
        return { height: stepIdx * config.stairRise, friction: 0.9 };
      } else {
        // Descending stairs from baseZ down to 0, then flat landing
        if (localX >= stairLen) return { height: 0, friction: 0.9 };
        const stepIdx = Math.min(nSteps, Math.floor(localX / run) + 1);
        return { height: Math.max(0, chunk.baseZ - stepIdx * config.stairRise), friction: 0.9 };
      }
    }

    case 'slope': {
      const half = len * 0.5;
      const rad = degToRad(clamp(config.slopeAngleDeg, -25, 25));
      if (chunk.index % 2 === 0) {
        return {
          height: localX < half ? localX * Math.tan(rad) : chunk.endZ,
          friction: 0.9,
        };
      }
      return {
        height: localX < half ? Math.max(0, chunk.baseZ - localX * Math.tan(rad)) : 0,
        friction: 0.9,
      };
    }

    case 'rocks': {
      const blend = chunk.index === 0 ? clamp(localX / 0.3, 0, 1) : 1;
      const n1 = valueNoise2D(x * 2.5, y * 2.5, config.seed);
      const n2 = valueNoise2D(x * 6.0, y * 6.0, config.seed + 17) * 0.4;
      return { height: blend * config.rockHeight * (n1 * 0.75 + n2 * 0.35), friction: 0.9 };
    }

    case 'blocks': {
      let maxH = 0;
      for (const b of chunk.blocks) {
        if (Math.abs(x - b.cx) <= b.sx * 0.5 && Math.abs(y - b.cy) <= b.sy * 0.5) {
          if (b.height > maxH) maxH = b.height;
        }
      }
      return { height: maxH, friction: 0.9 };
    }
  }
}

/** Sample terrain height and friction from a streaming terrain state. */
export function sampleTerrainStream(
  x: number,
  y: number,
  stream: TerrainStreamState,
): TerrainSample {
  if (stream.config.kind === 'flat' || x < stream.anchorX) {
    return { height: 0, friction: 0.9 };
  }
  const idx = Math.floor((x - stream.anchorX) / TERRAIN_STREAM_CONFIG.chunkLengthM);
  let chunk = stream.chunks.get(idx);
  if (!chunk && idx >= 0) {
    chunk = buildChunk(idx, stream.anchorX, stream.config);
  }
  return chunk ? sampleChunk(x, y, chunk, stream.config) : { height: 0, friction: 0.9 };
}

/** Legacy/stateless helper: samples terrain anchored at x=0.4 m. */
export function sampleTerrain(
  x: number,
  y: number,
  config: TerrainConfig,
  cachedBlocks?: readonly TerrainBlock[],
): TerrainSample {
  if (config.stream) return sampleTerrainStream(x, y, config.stream);
  if (config.kind === 'flat') return { height: 0, friction: 0.9 };
  if (config.kind === 'blocks' && cachedBlocks) {
    let maxH = 0;
    for (const b of cachedBlocks) {
      if (Math.abs(x - b.cx) <= b.sx * 0.5 && Math.abs(y - b.cy) <= b.sy * 0.5) {
        if (b.height > maxH) maxH = b.height;
      }
    }
    return { height: maxH, friction: 0.9 };
  }
  if (x < 0.4) return { height: 0, friction: 0.9 };
  const idx = Math.floor((x - 0.4) / TERRAIN_STREAM_CONFIG.chunkLengthM);
  const chunk = buildChunk(idx, 0.4, config);
  return sampleChunk(x, y, chunk, config);
}

export interface FittedBodyPlane {
  readonly meanZ: number;
  readonly pitchRad: number;
  readonly rollRad: number;
}

/**
 * Fit a plane z = a*x + b*y + c through stance feet in world frame to obtain
 * smooth target body height, pitch, and roll.
 */
export function fitPlaneToFeet(feet: readonly Vec3[]): FittedBodyPlane {
  if (feet.length === 0) return { meanZ: 0, pitchRad: 0, rollRad: 0 };

  let mx = 0;
  let my = 0;
  let mz = 0;
  for (const f of feet) {
    mx += f.x;
    my += f.y;
    mz += f.z;
  }
  const n = feet.length;
  mx /= n;
  my /= n;
  mz /= n;

  if (n < 3) return { meanZ: mz, pitchRad: 0, rollRad: 0 };

  let sxx = 0;
  let sxy = 0;
  let syy = 0;
  let sxz = 0;
  let syz = 0;
  for (const f of feet) {
    const dx = f.x - mx;
    const dy = f.y - my;
    const dz = f.z - mz;
    sxx += dx * dx;
    sxy += dx * dy;
    syy += dy * dy;
    sxz += dx * dz;
    syz += dy * dz;
  }

  const det = sxx * syy - sxy * sxy;
  if (Math.abs(det) < 1e-8) return { meanZ: mz, pitchRad: 0, rollRad: 0 };

  const a = (syy * sxz - sxy * syz) / det;
  const b = (sxx * syz - sxy * sxz) / det;

  return {
    meanZ: mz,
    pitchRad: clamp(Math.atan(-a), -0.45, 0.45),
    rollRad: clamp(Math.atan(b), -0.45, 0.45),
  };
}
