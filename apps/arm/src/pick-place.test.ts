import { describe, expect, it } from 'vitest';
import { create6DofArmChain } from '@datum/kinematics';
import { ensureArmRapier, runSeededPickAndPlace } from './pick-place.js';

describe('Phase 7 Pick and place: 10 of 10 seeded runs', () => {
  it('places all 3 blocks into the bin in 10 of 10 seeded runs', async () => {
    await ensureArmRapier();
    const chain = create6DofArmChain({
      baseHeight: 0.12,
      upperArm: 0.26,
      forearm: 0.22,
      toolLength: 0.08,
    });

    for (let seed = 1; seed <= 10; seed++) {
      const result = runSeededPickAndPlace(chain, seed);
      expect(result.blocksInBin).toBe(3);
      expect(result.totalJointTravel).toBeGreaterThan(0);
    }
  });
});
