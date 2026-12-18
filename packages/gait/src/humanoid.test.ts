import { describe, expect, it } from 'vitest';
import { FIXED_TIMESTEP } from './loop.js';
import { createHumanoidState, pushHumanoid, stepHumanoid } from './humanoid.js';
import { DEFAULT_TERRAIN_CONFIG } from './terrain.js';

describe('Phase 5 Humanoid ZMP preview control & fall detection', () => {
  it('walks 10 m stably without falling', () => {
    const state = createHumanoidState();
    const params = {
      speed: 0.35,
      turnRateRad: 0,
      stepLength: 0.22,
      stepHeight: 0.045,
      terrain: DEFAULT_TERRAIN_CONFIG,
    };

    // 32 seconds at 0.35 m/s > 10 m
    for (let s = 0; s < 32 * 120; s++) {
      const out = stepHumanoid(state, params, FIXED_TIMESTEP);
      expect(out.fallen).toBe(false);
    }
    expect(state.cx).toBeGreaterThan(10.0);
  });

  it('climbs low stairs and turns without falling', () => {
    const state = createHumanoidState();
    const params = {
      speed: 0.28,
      turnRateRad: 0.15,
      stepLength: 0.2,
      stepHeight: 0.055,
      terrain: { ...DEFAULT_TERRAIN_CONFIG, kind: 'stairs' as const, stairRise: 0.025, stairRun: 0.28 },
    };

    for (let s = 0; s < 10 * 120; s++) {
      const out = stepHumanoid(state, params, FIXED_TIMESTEP);
      expect(out.fallen).toBe(false);
    }
    expect(state.pelvisYaw).toBeGreaterThan(0.5);
  });

  it('does not poison ZMP preview gains when initialized with dt = 0', () => {
    const initState = createHumanoidState();
    const params = {
      speed: 0.28,
      turnRateRad: 0,
      stepLength: 0.2,
      stepHeight: 0.055,
      terrain: DEFAULT_TERRAIN_CONFIG,
    };
    // Simulate startup call with dt = 0 (as done in apps/legs/src/main.ts)
    stepHumanoid(initState, params, 0);

    const walkState = createHumanoidState();
    for (let s = 0; s < 5 * 120; s++) {
      const out = stepHumanoid(walkState, params, FIXED_TIMESTEP);
      expect(out.fallen).toBe(false);
    }
    expect(walkState.cx).toBeGreaterThan(1.0);
  });

  it('falls when pushed past ZMP support limit for 0.3 s', () => {
    const state = createHumanoidState();
    const params = {
      speed: 0.2,
      turnRateRad: 0,
      stepLength: 0.18,
      stepHeight: 0.04,
      terrain: DEFAULT_TERRAIN_CONFIG,
    };

    for (let s = 0; s < 60; s++) stepHumanoid(state, params, FIXED_TIMESTEP);
    pushHumanoid(state, 0, 1.8);

    let fell = false;
    for (let s = 0; s < 120; s++) {
      const out = stepHumanoid(state, params, FIXED_TIMESTEP);
      if (out.fallen) {
        fell = true;
        break;
      }
    }
    expect(fell).toBe(true);
  });
});
