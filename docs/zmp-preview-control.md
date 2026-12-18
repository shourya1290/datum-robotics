# Humanoid ZMP Preview Control & 6-DOF Leg IK

Implemented in [`humanoid.ts`](../packages/gait/src/humanoid.ts) and [`humanoid-ik.ts`](../packages/kinematics/src/humanoid-ik.ts) following Kajita et al. (2003).

## 1. Linear Inverted Pendulum Model (LIPM)

With constant CoM height $z_c = 0.48\text{ m}$ and $g = 9.81\text{ m/s}^2$, the Zero-Moment Point (ZMP) relates to CoM position $c$ and acceleration $\ddot{c}$ by:

$$p = c - \frac{z_c}{g} \ddot{c}$$

Discretizing with jerk input $u_k = \dddot{c}_k$ at $\Delta t = 1/120\text{ s}$ yields an augmented 4-state system solved via discrete LQR Riccati iteration over a $1.2\text{ s}$ ($N = 144$ steps) future footstep horizon:

$$u_k = -G_i \sum_{j=0}^{k} (p_j - p^{\text{ref}}_j) - G_x x_k - \sum_{j=1}^{N} G_p(j) p^{\text{ref}}_{k+j}$$

## 2. Fall Detection & Rapier Ragdoll

If the actual ZMP stays more than $2\text{ cm}$ outside the stance-foot support polygon for $0.3\text{ s}$, the controller transitions to a Rapier 3D rigid-body ragdoll.

## 3. Analytical 6-DOF Leg IK

Given pelvis pose and level foot pose:
- `hip_yaw` aligns the leg yaw with the foot yaw.
- `hip_roll` aligns the leg plane with the ankle in $YZ$.
- `knee_pitch` and `hip_pitch` solve the 2-link sagittal triangle via law of cosines.
- `ankle_pitch = -(hip_pitch + knee_pitch)` and `ankle_roll = -hip_roll` keep the foot sole level.
