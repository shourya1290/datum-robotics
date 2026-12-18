import { describe, expect, it } from 'vitest';
import { createHexapodState, stepHexapod, TRIPOD_PHASES } from './hexapod.js';
import { FIXED_TIMESTEP } from './loop.js';
import { createQuadrupedState, QUAD_TROT_PHASES, stepQuadruped } from './quadruped.js';
import {
  createTerrainStream,
  DEFAULT_TERRAIN_CONFIG,
  fitPlaneToFeet,
  sampleTerrain,
  sampleTerrainStream,
  TERRAIN_STREAM_CONFIG,
  updateTerrainStream,
} from './terrain.js';

describe('Phase 4 Terrain & plane fit', () => {
  it('samples stairs, slope, and deterministic rocks', () => {
    const stairs = sampleTerrain(0.7, 0, { ...DEFAULT_TERRAIN_CONFIG, kind: 'stairs', stairRise: 0.04, stairRun: 0.25 });
    expect(stairs.height).toBeCloseTo(0.08, 6);

    const slope = sampleTerrain(1.4, 0, { ...DEFAULT_TERRAIN_CONFIG, kind: 'slope', slopeAngleDeg: 15 });
    expect(slope.height).toBeCloseTo(Math.tan((15 * Math.PI) / 180), 5);

    const rockA = sampleTerrain(1.2, 0.3, { ...DEFAULT_TERRAIN_CONFIG, kind: 'rocks', seed: 99 });
    const rockB = sampleTerrain(1.2, 0.3, { ...DEFAULT_TERRAIN_CONFIG, kind: 'rocks', seed: 99 });
    expect(rockA.height).toBe(rockB.height);
    expect(rockA.height).toBeGreaterThan(0);
  });

  it('fits plane pitch and roll through tilted stance feet', () => {
    const slope = 0.2; // dz/dx = 0.2
    const feet = [
      { x: 0.2, y: 0.2, z: 0.2 * slope },
      { x: 0.2, y: -0.2, z: 0.2 * slope },
      { x: -0.2, y: 0.2, z: -0.2 * slope },
      { x: -0.2, y: -0.2, z: -0.2 * slope },
    ];
    const plane = fitPlaneToFeet(feet);
    expect(plane.meanZ).toBeCloseTo(0, 6);
    expect(plane.pitchRad).toBeCloseTo(-Math.atan(slope), 5);
    expect(plane.rollRad).toBeCloseTo(0, 5);
  });

  it('streams terrain relative to robot position with lookahead and cleanup', () => {
    const cfg = { ...DEFAULT_TERRAIN_CONFIG, kind: 'stairs' as const };
    const stream = createTerrainStream(cfg, 10.0);

    // Flat start zone at robot position (10.0 m)
    expect(stream.anchorX).toBeCloseTo(10.0 + TERRAIN_STREAM_CONFIG.startClearanceM, 6);
    expect(sampleTerrainStream(10.0, 0, stream).height).toBe(0);
    // Stairs begin just ahead of starting edge
    expect(sampleTerrainStream(10.8, 0, stream).height).toBeGreaterThan(0);

    // Chunks extend at least lookaheadM ahead of 10 m
    const maxEndX = Math.max(...Array.from(stream.chunks.values()).map((c) => c.endX));
    expect(maxEndX).toBeGreaterThanOrEqual(10.0 + TERRAIN_STREAM_CONFIG.lookaheadM);

    // Advance robot to 55 m and verify old chunks behind cleanupBehindM are removed
    const { removedIndices } = updateTerrainStream(stream, 55.0);
    expect(removedIndices.length).toBeGreaterThan(0);
    for (const ch of stream.chunks.values()) {
      expect(ch.endX).toBeGreaterThanOrEqual(55.0 - TERRAIN_STREAM_CONFIG.cleanupBehindM);
    }
    // Ground remains valid and bounded at 55 m+
    const sample55 = sampleTerrainStream(55.0, 0, stream);
    expect(Number.isFinite(sample55.height)).toBe(true);
    expect(sample55.height).toBeGreaterThanOrEqual(0);
  });

  it('produces deterministic blocks and rocks for the same seed', () => {
    const s1 = createTerrainStream({ ...DEFAULT_TERRAIN_CONFIG, kind: 'blocks', seed: 1234 }, 0);
    const s2 = createTerrainStream({ ...DEFAULT_TERRAIN_CONFIG, kind: 'blocks', seed: 1234 }, 0);
    expect(s1.chunks.get(0)?.blocks).toEqual(s2.chunks.get(0)?.blocks);
  });

  it('keeps Hexapod and Quadruped grounded over 50 m+ on streaming stairs and rocks', () => {
    const hex = createHexapodState();
    const hexStream = createTerrainStream({ ...DEFAULT_TERRAIN_CONFIG, kind: 'stairs' }, 0);
    const hexCfg = { ...DEFAULT_TERRAIN_CONFIG, kind: 'stairs' as const, stream: hexStream };
    // 90s at 0.6 m/s > 50 m
    for (let s = 0; s < 115 * 120; s++) {
      updateTerrainStream(hexStream, hex.worldX);
      stepHexapod(hex, {
        speed: 0.6,
        turnRateRad: 0,
        stepLength: 0.14,
        stepHeight: 0.055,
        dutyFactor: 0.5,
        bodyHeight: 0.14,
        terrain: hexCfg,
        phaseOffsets: TRIPOD_PHASES,
      }, FIXED_TIMESTEP);
      if (s % 600 === 0) {
        const groundZ = sampleTerrainStream(hex.worldX, hex.worldY, hexStream).height;
        expect(Math.abs(hex.worldZ - (groundZ + 0.14))).toBeLessThan(0.15);
      }
    }
    expect(hex.worldX).toBeGreaterThan(50);

    const quad = createQuadrupedState();
    const quadStream = createTerrainStream({ ...DEFAULT_TERRAIN_CONFIG, kind: 'rocks', seed: 77 }, 0);
    const quadCfg = { ...DEFAULT_TERRAIN_CONFIG, kind: 'rocks' as const, seed: 77, stream: quadStream };
    for (let s = 0; s < 115 * 120; s++) {
      updateTerrainStream(quadStream, quad.worldX);
      stepQuadruped(quad, {
        speed: 0.6,
        turnRateRad: 0,
        stepLength: 0.14,
        stepHeight: 0.055,
        dutyFactor: 0.5,
        bodyHeight: 0.26,
        terrain: quadCfg,
        phaseOffsets: QUAD_TROT_PHASES,
      }, FIXED_TIMESTEP);
      if (s % 600 === 0) {
        const groundZ = sampleTerrainStream(quad.worldX, quad.worldY, quadStream).height;
        expect(Math.abs(quad.worldZ - (groundZ + 0.26))).toBeLessThan(0.15);
      }
    }
    expect(quad.worldX).toBeGreaterThan(50);
  });
});
