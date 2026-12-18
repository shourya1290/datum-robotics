# Gait Timing, Bézier Swing, and Support Stability

Implemented in [`trajectory.ts`](../packages/gait/src/trajectory.ts) and [`stability.ts`](../packages/gait/src/stability.ts).

## 1. Coupled Gait Period

Given body speed $v$, step length $L$, and duty factor $\beta \in (0, 1)$:

$$T = \frac{L}{\beta \, v}$$

During stance (duration $\beta T$), the foot travels $-L$ at constant speed $-L / (\beta T) = -v$ in body frame, matching body forward velocity so world foot slip is zero. If $L$, $H$, or $v$ exceeds reach or joint-velocity bounds, the controller clamps explicitly and reports the active limit.

## 2. Degree-8 Bézier Swing Trajectory

The swing phase $u \in [0, 1]$ uses a 9-control-point (degree-8) Bézier curve:

$$B(u) = \sum_{k=0}^{8} \binom{8}{k} u^k (1 - u)^{8-k} P_k$$

Setting $P_0 = P_1$ and $P_7 = P_8$ enforces $\dot{B}(0) = \dot{B}(1) = 0$ (zero lift-off and touchdown velocity). Scaling the middle vertical control points by $256 / 182$ ensures $B_z(0.5) = H_{\text{step}}$ exactly.

## 3. Support Polygon & Stability Margin

1. Grounded stance feet $(x_i, y_i)$ are wrapped in a 2D monotone-chain convex hull.
2. Stability margin $m$ is the signed distance from the CoM projection $(c_x, c_y)$ to the nearest hull edge (positive inside, negative outside).
3. States: **Stable** ($m \ge 3\text{ cm}$), **Marginal** ($0 \le m < 3\text{ cm}$), **Unstable** ($m < 0$).
