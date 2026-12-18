# Arm Inverse Kinematics, Damped Least Squares & Path Planning

Implemented in [`arm-ik.ts`](../packages/kinematics/src/arm-ik.ts), [`jacobian.ts`](../packages/kinematics/src/jacobian.ts), [`dls.ts`](../packages/kinematics/src/dls.ts), and [`planner.ts`](../packages/kinematics/src/planner.ts).

## 1. Geometric Jacobian & Manipulability

For an $n$-joint serial chain, column $i$ of $J \in \mathbb{R}^{6 \times n}$ is:
- Revolute: $[\hat{z}_i \times (p_{\text{tool}} - p_i),\ \hat{z}_i]^T$
- Prismatic: $[\hat{z}_i,\ 0]^T$

Yoshikawa manipulability $w = \sqrt{\det(J J^T)}$ and condition number $\kappa = \sigma_{\max}/\sigma_{\min}$ are computed via Jacobi eigenvalue decomposition of the $6 \times 6$ symmetric matrix $J J^T$.

## 2. Damped Least Squares (Buss, 2009)

$$\Delta\theta = J^T \left(J J^T + \lambda^2 I\right)^{-1} e$$

- Orientation error is weighted by `ORIENTATION_ERROR_WEIGHT = 0.1` so $0.1\text{ rad}$ equals $1\text{ cm}$.
- Damping $\lambda$ rises quadratically as $w$ drops below `0.01`, preventing joint whipping near singularities.
- Each frame runs at most 20 iterations from the current joint state, clamping step size and projecting onto joint limits.

## 3. Trajectory Planning

- **Joint-space quintic:** Minimum-jerk $s(\tau) = 10\tau^3 - 15\tau^4 + 6\tau^5$ scaled to respect max joint velocity and acceleration.
- **Cartesian straight line:** Quintic-scaled linear interpolation in task space with continuous IK at every sample.
