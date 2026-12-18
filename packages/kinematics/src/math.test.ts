import { describe, expect, it } from 'vitest';
import { clamp, degToRad, radToDeg, wrapAngle } from './math.js';

describe('kinematics math', () => {
  it('clamps values within bounds', () => {
    expect(clamp(5, 0, 3)).toBe(3);
    expect(clamp(-2, 0, 3)).toBe(0);
    expect(clamp(1.5, 0, 3)).toBe(1.5);
  });

  it('converts between degrees and radians', () => {
    expect(degToRad(180)).toBeCloseTo(Math.PI, 10);
    expect(radToDeg(Math.PI / 2)).toBeCloseTo(90, 10);
  });

  it('wraps angles into [-pi, pi)', () => {
    expect(wrapAngle(Math.PI * 2)).toBeCloseTo(0, 10);
    expect(wrapAngle(-Math.PI * 1.5)).toBeCloseTo(Math.PI * 0.5, 10);
    expect(wrapAngle(Math.PI)).toBeCloseTo(-Math.PI, 10);
  });
});
