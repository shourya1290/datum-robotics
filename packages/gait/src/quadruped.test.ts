import { describe, expect, it } from 'vitest';
import { FIXED_TIMESTEP } from './loop.js';
import {
  QUAD_TROT_PHASES,
  QUAD_WALK_PHASES,
  createQuadrupedState,
  stepQuadruped,
} from './quadruped.js';
import { DEFAULT_TERRAIN_CONFIG } from './terrain.js';

describe('Phase 4 Quadruped walk & trot', () => {
  it('quadruped walk never overlaps two swings', () => {
    const state = createQuadrupedState();
    const params = {
      speed: 0.18,
      turnRateRad: 0,
      stepLength: 0.12,
      stepHeight: 0.05,
      dutyFactor: 0.75,
      bodyHeight: 0.26,
      phaseOffsets: QUAD_WALK_PHASES,
    };

    for (let s = 0; s < 300; s++) {
      const out = stepQuadruped(state, params, FIXED_TIMESTEP);
      const swinging = out.legs.filter((l) => !l.inStance);
      expect(swinging.length).toBeLessThanOrEqual(1);
    }
  });

  it('quadruped trot keeps diagonal pairs in phase and crosses stairs without clipping', () => {
    const state = createQuadrupedState();
    const params = {
      speed: 0.22,
      turnRateRad: 0,
      stepLength: 0.14,
      stepHeight: 0.06,
      dutyFactor: 0.5,
      bodyHeight: 0.26,
      terrain: { ...DEFAULT_TERRAIN_CONFIG, kind: 'stairs' as const, stairRise: 0.03, stairRun: 0.26 },
      phaseOffsets: QUAD_TROT_PHASES,
    };

    for (let s = 0; s < 600; s++) {
      const out = stepQuadruped(state, params, FIXED_TIMESTEP);
      const fl = out.legs.find((l) => l.id === 'fl');
      const rr = out.legs.find((l) => l.id === 'rr');
      const fr = out.legs.find((l) => l.id === 'fr');
      const rl = out.legs.find((l) => l.id === 'rl');
      expect(fl?.inStance).toBe(rr?.inStance);
      expect(fr?.inStance).toBe(rl?.inStance);
      expect(fl?.inStance).not.toBe(fr?.inStance);
      expect(out.allReachable).toBe(true);
    }

    expect(state.worldX).toBeGreaterThan(1.0);
    expect(state.worldZ).toBeGreaterThan(0.26 + 0.05);
  });
});
