import { describe, expect, it } from 'vitest';
import { FIXED_TIMESTEP } from './loop.js';
import {
  TRIPOD_PHASES,
  createHexapodState,
  stepHexapod,
  type HexapodControlParams,
} from './hexapod.js';
import { computeGaitTiming, evaluateSwingBezier } from './trajectory.js';

describe('Phase 2 Hexapod gait & foot trajectories', () => {
  it('Bezier swing trajectory has zero velocity at lift-off/touchdown and hits apex stepHeight', () => {
    const H = 0.06;
    const startX = -0.05;
    const endX = 0.05;
    const eps = 1e-4;

    const p0 = evaluateSwingBezier(0, startX, endX, H);
    const pEps = evaluateSwingBezier(eps, startX, endX, H);
    const p1 = evaluateSwingBezier(1, startX, endX, H);
    const p1Eps = evaluateSwingBezier(1 - eps, startX, endX, H);

    // Zero velocity at u=0 and u=1
    expect(Math.abs(pEps.x - p0.x) / eps).toBeLessThan(1e-3);
    expect(Math.abs(pEps.z - p0.z) / eps).toBeLessThan(1e-3);
    expect(Math.abs(p1.x - p1Eps.x) / eps).toBeLessThan(1e-3);
    expect(Math.abs(p1.z - p1Eps.z) / eps).toBeLessThan(1e-3);

    // Apex at u = 0.5 equals stepHeight
    const apex = evaluateSwingBezier(0.5, startX, endX, H);
    expect(apex.z).toBeCloseTo(H, 6);
  });

  it('reports explicit limit when speed or step length exceeds bounds', () => {
    const reach = computeGaitTiming(0.2, 0.5, 0.04, 0.5);
    expect(reach.limitHit).toContain('Leg reach limit');
    expect(reach.stepLength).toBeLessThan(0.5);

    const fast = computeGaitTiming(5.0, 0.1, 0.04, 0.5);
    expect(fast.limitHit).toContain('Joint speed limit');
    expect(fast.speed).toBeLessThan(5.0);
  });

  it('keeps stance feet stationary in world frame (no foot sliding)', () => {
    const state = createHexapodState();
    const params: HexapodControlParams = {
      speed: 0.18,
      turnRateRad: 0,
      stepLength: 0.1,
      stepHeight: 0.045,
      dutyFactor: 0.5,
      bodyHeight: 0.14,
      phaseOffsets: TRIPOD_PHASES,
    };

    let prev = stepHexapod(state, params, FIXED_TIMESTEP);
    for (let step = 0; step < 240; step++) {
      const next = stepHexapod(state, params, FIXED_TIMESTEP);
      for (let i = 0; i < next.legs.length; i++) {
        const a = prev.legs[i];
        const b = next.legs[i];
        if (a && b && a.inStance && b.inStance) {
          const slip = Math.hypot(
            b.worldFoot.x - a.worldFoot.x,
            b.worldFoot.y - a.worldFoot.y,
            b.worldFoot.z - a.worldFoot.z,
          );
          expect(slip).toBeLessThan(1e-6);
        }
      }
      prev = next;
    }
    expect(state.worldX).toBeGreaterThan(0.3);
  });
});
