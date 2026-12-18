import { describe, expect, it } from 'vitest';
import { HEX_GAIT_PRESETS, type HexLegId } from './hexapod.js';
import { computeSupportStability, convexHull2D } from './stability.js';

describe('Phase 3 Gait presets & support stability', () => {
  it('ripple and wave gaits have non-overlapping swings per side', () => {
    const leftLegs: HexLegId[] = ['rl', 'ml', 'fl'];
    for (const name of ['ripple', 'wave'] as const) {
      const preset = HEX_GAIT_PRESETS[name];
      const swingDur = 1 - preset.dutyFactor;
      const starts = leftLegs.map((id) => preset.phases[id]);
      for (let i = 0; i < starts.length - 1; i++) {
        const diff = (starts[i + 1] ?? 0) - (starts[i] ?? 0);
        expect(diff).toBeCloseTo(swingDur, 6);
      }
    }
  });

  it('computes convex hull and positive/negative stability margin', () => {
    const square = [
      { x: -0.2, y: -0.2 },
      { x: 0.2, y: -0.2 },
      { x: 0.2, y: 0.2 },
      { x: -0.2, y: 0.2 },
      { x: 0.0, y: 0.0 },
    ];
    const hull = convexHull2D(square);
    expect(hull).toHaveLength(4);

    const inside = computeSupportStability(square, { x: 0, y: 0 });
    expect(inside.marginMetres).toBeCloseTo(0.2, 6);
    expect(inside.status).toBe('stable');

    const marginal = computeSupportStability(square, { x: 0.185, y: 0 });
    expect(marginal.marginMetres).toBeCloseTo(0.015, 6);
    expect(marginal.status).toBe('marginal');

    const outside = computeSupportStability(square, { x: 0.25, y: 0 });
    expect(outside.marginMetres).toBeCloseTo(-0.05, 6);
    expect(outside.status).toBe('unstable');
  });
});
