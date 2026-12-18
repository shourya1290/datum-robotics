import { describe, expect, it } from 'vitest';
import { FIXED_TIMESTEP, FixedTimestepLoop } from './loop.js';
import { createSeededRng } from './prng.js';

describe('FixedTimestepLoop', () => {
  it('runs exact 1/120 s steps regardless of render frame rate', () => {
    const loop = new FixedTimestepLoop();
    const steps: number[] = [];

    // 60 Hz frame should execute exactly 2 physics steps of 1/120 s
    loop.advance(1 / 60 + 1e-9, (dt, idx) => {
      expect(dt).toBe(FIXED_TIMESTEP);
      steps.push(idx);
    });

    expect(steps).toEqual([0, 1]);
    expect(loop.totalSteps).toBe(2);
  });

  it('caps large frame deltas to prevent spiral of death', () => {
    const loop = new FixedTimestepLoop();
    let count = 0;
    loop.advance(5.0, () => {
      count += 1;
    });
    expect(count).toBe(12);
  });
});

describe('createSeededRng', () => {
  it('produces identical sequences for the same seed', () => {
    const a = createSeededRng(42);
    const b = createSeededRng(42);
    const seqA = Array.from({ length: 10 }, () => a());
    const seqB = Array.from({ length: 10 }, () => b());
    expect(seqA).toEqual(seqB);
    expect(seqA.every((n) => n >= 0 && n < 1)).toBe(true);
  });
});
