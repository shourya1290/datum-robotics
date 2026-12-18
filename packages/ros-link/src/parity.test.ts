import { readFileSync } from 'node:fs';
import { resolve } from 'node:path';
import { describe, expect, it } from 'vitest';
import {
  HEX_GAIT_PRESETS,
  createHexapodState,
  stepHexapod,
  type HexGaitName,
} from '@datum/gait';
import { solve4DofArmIk, solveScaraIk } from '@datum/kinematics';

interface GoldenData {
  gaitSamples: Array<{
    gait: Exclude<HexGaitName, 'custom'>;
    phase: number;
    stepLength: number;
    stepHeight: number;
    bodyHeight: number;
    feet: Record<string, [number, number, number]>;
  }>;
  arm4Dof: Array<{
    x: number;
    y: number;
    z: number;
    pitch: number;
    angles: [number, number, number, number];
  }>;
  scara: Array<{
    x: number;
    y: number;
    z: number;
    yaw: number;
    angles: [number, number, number, number];
  }>;
}

describe('Phase 8 TypeScript vs Python golden parity test', () => {
  const goldenPath = resolve(__dirname, '../../../docs/parity_golden.json');
  const golden = JSON.parse(readFileSync(goldenPath, 'utf-8')) as GoldenData;

  it('matches Python gait foot positions within 1 mm across 3 gaits x 10 samples', () => {
    for (const sample of golden.gaitSamples) {
      const preset = HEX_GAIT_PRESETS[sample.gait];
      const state = createHexapodState();
      state.cyclePhase = sample.phase;
      const out = stepHexapod(
        state,
        {
          speed: 0,
          turnRateRad: 0,
          stepLength: sample.stepLength,
          stepHeight: sample.stepHeight,
          dutyFactor: preset.dutyFactor,
          bodyHeight: sample.bodyHeight,
          phaseOffsets: preset.phases,
        },
        0,
      );

      for (const leg of out.legs) {
        const exp = sample.feet[leg.id];
        expect(exp).toBeDefined();
        if (exp) {
          const err = Math.hypot(
            leg.localFoot.x - exp[0],
            leg.localFoot.y - exp[1],
            leg.localFoot.z - exp[2],
          );
          expect(err).toBeLessThan(0.001); // < 1 mm
        }
      }
    }
  });

  it('matches Python 4-DOF and SCARA IK within 1e-4 rad', () => {
    const armDims = { baseHeight: 0.12, upperArm: 0.26, forearm: 0.22, toolLength: 0.08 };
    for (const p of golden.arm4Dof) {
      const ik = solve4DofArmIk({ x: p.x, y: p.y, z: p.z }, p.pitch, armDims, true);
      p.angles.forEach((exp, idx) => {
        expect(Math.abs((ik.angles[idx] ?? 0) - exp)).toBeLessThan(1e-4);
      });
    }

    const scaraDims = { baseHeight: 0.28, link1: 0.24, link2: 0.2 };
    for (const p of golden.scara) {
      const ik = solveScaraIk({ x: p.x, y: p.y, z: p.z }, p.yaw, scaraDims, true);
      p.angles.forEach((exp, idx) => {
        expect(Math.abs((ik.angles[idx] ?? 0) - exp)).toBeLessThan(1e-4);
      });
    }
  });
});
