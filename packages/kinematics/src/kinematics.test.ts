import { describe, expect, it } from 'vitest';
import {
  create4DofArmChain,
  create5DofArmChain,
  create6DofArmChain,
  createScaraChain,
  solve4DofArmIk,
  solve5DofArmIk,
  solveScaraIk,
  type ArticulatedArmDims,
  type ScaraDims,
} from './arm-ik.js';
import { solveDampedLeastSquares } from './dls.js';
import { forwardKinematics } from './fk.js';
import { computeJacobian } from './jacobian.js';
import {
  createHexapodLegChain,
  createQuadrupedLegChain,
  solveHexapodLegIk,
  solveQuadrupedLegIk,
  type HexapodLegDims,
  type QuadrupedLegDims,
} from './leg-ik.js';
import { mat4FromTranslation } from './transform.js';

function makeRng(seed: number): () => number {
  let s = seed >>> 0;
  return () => {
    s = (s + 0x6d2b79f5) | 0;
    let t = Math.imul(s ^ (s >>> 15), 1 | s);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

function dist3(a: { x: number; y: number; z: number }, b: { x: number; y: number; z: number }): number {
  return Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z);
}

describe('Phase 1 Kinematics: 1,000-pose FK/IK & cross-solver verification', () => {
  const hexDims: HexapodLegDims = { coxa: 0.06, femur: 0.14, tibia: 0.2 };
  const quadDims: QuadrupedLegDims = { hipOffsetY: 0.07, thigh: 0.18, shin: 0.18 };
  const armDims: ArticulatedArmDims = {
    baseHeight: 0.12,
    upperArm: 0.26,
    forearm: 0.22,
    toolLength: 0.08,
  };
  const scaraDims: ScaraDims = { baseHeight: 0.28, link1: 0.24, link2: 0.2 };

  it('Hexapod 3-joint leg IK matches FK within 1e-4 on 1,000 random reachable targets', () => {
    const rng = makeRng(101);
    const chain = createHexapodLegChain(hexDims);

    for (let i = 0; i < 1000; i++) {
      const q = [
        (rng() - 0.5) * 2.0,
        (rng() - 0.5) * 1.4,
        0.2 + rng() * 1.6, // elbow-up branch (q3 > 0)
      ];
      const target = forwardKinematics(chain, q).toolPosition;
      const ik = solveHexapodLegIk(target, hexDims, true);
      expect(ik.reachable).toBe(true);
      const fkBack = forwardKinematics(chain, ik.angles).toolPosition;
      expect(dist3(fkBack, target)).toBeLessThan(1e-4);
    }
  });

  it('Quadruped 3-joint leg IK matches FK within 1e-4 on 1,000 random reachable targets', () => {
    const rng = makeRng(202);
    const chain = createQuadrupedLegChain(quadDims);

    for (let i = 0; i < 1000; i++) {
      const q = [
        (rng() - 0.5) * 1.0,
        (rng() - 0.5) * 1.2,
        0.2 + rng() * 1.6, // knee-back branch (q3 > 0)
      ];
      const target = forwardKinematics(chain, q).toolPosition;
      const ik = solveQuadrupedLegIk(target, quadDims, true);
      expect(ik.reachable).toBe(true);
      const fkBack = forwardKinematics(chain, ik.angles).toolPosition;
      expect(dist3(fkBack, target)).toBeLessThan(1e-4);
    }
  });

  it('4-DOF arm closed-form IK matches FK and numeric DLS within 1e-4 on 1,000 poses', () => {
    const rng = makeRng(303);
    const chain = create4DofArmChain(armDims);

    for (let i = 0; i < 1000; i++) {
      const q0 = (rng() - 0.5) * 4.0;
      const q1 = (rng() - 0.5) * 1.2;
      const q2 = 0.25 + rng() * 1.5; // elbow-up branch
      const q3 = (rng() - 0.5) * 0.8;
      const q = [q0, q1, q2, q3];
      const fk = forwardKinematics(chain, q);
      const pitch = q1 + q2 + q3;
      const closed = solve4DofArmIk(fk.toolPosition, pitch, armDims, true);
      expect(closed.reachable).toBe(true);

      const fkClosed = forwardKinematics(chain, closed.angles).toolPosition;
      expect(dist3(fkClosed, fk.toolPosition)).toBeLessThan(1e-4);

      const dls = solveDampedLeastSquares(chain, fk.toolTransform, q.map((v) => v + 0.05), {
        maxIterations: 120,
        positionTolerance: 1e-6,
        orientationTolerance: 1e-5,
      });
      expect(dls.reachable).toBe(true);
      const fkDls = forwardKinematics(chain, dls.angles).toolPosition;
      expect(dist3(fkClosed, fkDls)).toBeLessThan(1e-4);
    }
  });

  it('5-DOF arm closed-form IK matches FK within 1e-4 on 1,000 random reachable targets', () => {
    const rng = makeRng(404);
    const chain = create5DofArmChain(armDims);

    for (let i = 0; i < 1000; i++) {
      const q0 = (rng() - 0.5) * 4.0;
      const q1 = (rng() - 0.5) * 1.2;
      const q2 = 0.25 + rng() * 1.5;
      const q3 = (rng() - 0.5) * 0.8;
      const q4 = (rng() - 0.5) * 4.0;
      const q = [q0, q1, q2, q3, q4];
      const target = forwardKinematics(chain, q).toolPosition;
      const pitch = q1 + q2 + q3;
      const roll = q4;
      const ik = solve5DofArmIk(target, pitch, roll, armDims, true);
      expect(ik.reachable).toBe(true);
      const fkBack = forwardKinematics(chain, ik.angles).toolPosition;
      expect(dist3(fkBack, target)).toBeLessThan(1e-4);
    }
  });

  it('SCARA closed-form IK matches FK and numeric DLS within 1e-4 on 1,000 poses', () => {
    const rng = makeRng(505);
    const chain = createScaraChain(scaraDims);

    for (let i = 0; i < 1000; i++) {
      const q0 = (rng() - 0.5) * 3.0;
      const q1 = 0.2 + rng() * 1.8; // elbow-right branch
      const q2 = -0.2 + rng() * 0.2;
      const q3 = (rng() - 0.5) * 3.0;
      const q = [q0, q1, q2, q3];
      const fk = forwardKinematics(chain, q);
      const yaw = q0 + q1 + q3;
      const closed = solveScaraIk(fk.toolPosition, yaw, scaraDims, true);
      expect(closed.reachable).toBe(true);

      const fkClosed = forwardKinematics(chain, closed.angles).toolPosition;
      expect(dist3(fkClosed, fk.toolPosition)).toBeLessThan(1e-4);

      const dls = solveDampedLeastSquares(chain, fk.toolTransform, q.map((v) => v + 0.04), {
        maxIterations: 120,
        positionTolerance: 1e-6,
        orientationTolerance: 1e-5,
      });
      expect(dls.reachable).toBe(true);
      const fkDls = forwardKinematics(chain, dls.angles).toolPosition;
      expect(dist3(fkClosed, fkDls)).toBeLessThan(1e-4);
    }
  });

  it('6-DOF DLS IK solves 1,000 random reachable poses within 1e-4', () => {
    const rng = makeRng(606);
    const chain = create6DofArmChain(armDims);

    for (let i = 0; i < 1000; i++) {
      const q = [
        (rng() - 0.5) * 3.0,
        (rng() - 0.5) * 1.2,
        0.3 + rng() * 1.4,
        (rng() - 0.5) * 1.0,
        (rng() - 0.5) * 2.0,
        (rng() - 0.5) * 1.5,
      ];
      const fk = forwardKinematics(chain, q);
      // Warm-start near current joint state (as in continuous target tracking)
      const seedQ = q.map((v) => v + (rng() - 0.5) * 0.2);
      const dls = solveDampedLeastSquares(chain, fk.toolTransform, seedQ, {
        maxIterations: 150,
        positionTolerance: 1e-5,
        orientationTolerance: 1e-4,
      });
      expect(dls.reachable).toBe(true);
      const fkBack = forwardKinematics(chain, dls.angles).toolPosition;
      expect(dist3(fkBack, fk.toolPosition)).toBeLessThan(1e-4);
    }
  });

  it('geometric Jacobian matches central finite differences', () => {
    const chain = create6DofArmChain(armDims);
    const q = [0.3, -0.4, 0.9, 0.2, -0.6, 0.5];
    const jac = computeJacobian(chain, q);
    const eps = 1e-6;

    for (let col = 0; col < 6; col++) {
      const qp = [...q];
      const qm = [...q];
      qp[col] = (qp[col] ?? 0) + eps;
      qm[col] = (qm[col] ?? 0) - eps;
      const pp = forwardKinematics(chain, qp).toolPosition;
      const pm = forwardKinematics(chain, qm).toolPosition;
      expect((pp.x - pm.x) / (2 * eps)).toBeCloseTo(jac.matrix[0]?.[col] ?? 0, 5);
      expect((pp.y - pm.y) / (2 * eps)).toBeCloseTo(jac.matrix[1]?.[col] ?? 0, 5);
      expect((pp.z - pm.z) / (2 * eps)).toBeCloseTo(jac.matrix[2]?.[col] ?? 0, 5);
    }
  });

  it('flags unreachable targets and stretches smoothly without NaN', () => {
    const legIk = solveHexapodLegIk({ x: 10, y: 0, z: 0 }, hexDims);
    expect(legIk.reachable).toBe(false);
    expect(legIk.angles.every((a) => Number.isFinite(a))).toBe(true);

    const chain6 = create6DofArmChain(armDims);
    const farTarget = mat4FromTranslation(5.0, 0, 0.5);
    const dls = solveDampedLeastSquares(chain6, farTarget, [0, 0, 0.5, 0, 0, 0], {
      maxIterations: 20,
    });
    expect(dls.reachable).toBe(false);
    expect(dls.angles.every((a) => Number.isFinite(a))).toBe(true);
  });
});
