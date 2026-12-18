import { describe, expect, it } from 'vitest';
import { create6DofArmChain } from './arm-ik.js';
import { forwardKinematics } from './fk.js';
import { planCartesianLinePath, planJointQuinticPath } from './planner.js';

describe('Phase 6 Arm trajectory planners', () => {
  const chain = create6DofArmChain({
    baseHeight: 0.12,
    upperArm: 0.26,
    forearm: 0.22,
    toolLength: 0.08,
  });

  it('joint quintic starts and ends at exact configurations with positive travel', () => {
    const qStart = [0, 0.3, 0.8, 0, 0, 0];
    const qGoal = [0.8, -0.2, 1.1, 0.3, 0.4, -0.2];
    const traj = planJointQuinticPath(chain, qStart, qGoal, 2.0, 4.0, 1 / 120);

    expect(traj.waypoints[0]).toEqual(qStart);
    const last = traj.waypoints[traj.waypoints.length - 1];
    expect(last?.every((v, i) => Math.abs(v - (qGoal[i] ?? 0)) < 1e-9)).toBe(true);
    expect(traj.totalJointTravel).toBeGreaterThan(1.0);
  });

  it('Cartesian straight-line path keeps tool points collinear between start and goal', () => {
    const qStart = [-0.4, 0.2, 0.9, 0.1, 0, 0];
    const qGoal = [0.4, 0.2, 0.9, 0.1, 0, 0];
    const startPos = forwardKinematics(chain, qStart).toolPosition;
    const goalTf = forwardKinematics(chain, qGoal).toolTransform;
    const goalPos = { x: goalTf[3], y: goalTf[7], z: goalTf[11] };

    const traj = planCartesianLinePath(chain, qStart, goalTf, 2.0, 4.0, 1 / 120, false);

    // Check midpoint lies on straight line segment between startPos and goalPos
    const mid = traj.toolPoints[Math.floor(traj.toolPoints.length / 2)];
    const expectedMid = {
      x: 0.5 * (startPos.x + goalPos.x),
      y: 0.5 * (startPos.y + goalPos.y),
      z: 0.5 * (startPos.z + goalPos.z),
    };
    expect(mid).toBeDefined();
    if (mid) {
      expect(Math.hypot(mid.x - expectedMid.x, mid.y - expectedMid.y, mid.z - expectedMid.z)).toBeLessThan(2e-3);
    }
  });
});
