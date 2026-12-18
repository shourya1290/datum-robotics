# Closed-Form 3-DOF Leg Inverse Kinematics

Both **Hex-18 Strider** (`coxa`, `femur`, `tibia`) and **Quad-12 Pacer** (`abduction`, `hip`, `knee`) use exact closed-form inverse kinematics via the law of cosines in [`leg-ik.ts`](../packages/kinematics/src/leg-ik.ts).

## 1. Hexapod Leg (`coxa`, `femur`, `tibia`)

Given foot target $(x, y, z)$ in the hip frame with link lengths $(L_1, L_2, L_3)$:

1. **Coxa yaw:** $q_1 = \operatorname{atan2}(y, x)$
2. **Planar reach in the leg plane:**
   $$r = \sqrt{x^2 + y^2} - L_1, \quad z_d = -z, \quad d = \operatorname{clamp}(\sqrt{r^2 + z_d^2},\ |L_2 - L_3|,\ L_2 + L_3)$$
3. **Tibia pitch (elbow-up):**
   $$q_3 = \arccos\!\left(\frac{d^2 - L_2^2 - L_3^2}{2 L_2 L_3}\right)$$
4. **Femur pitch:**
   $$q_2 = \operatorname{atan2}(z_d, r) - \operatorname{atan2}(L_3 \sin q_3,\ L_2 + L_3 \cos q_3)$$

Targets outside $[|L_2 - L_3|, L_2 + L_3]$ are clamped radially and flagged as `reachable = false` without returning `NaN`.

## 2. Quadruped Leg (`abduction`, `hip`, `knee`)

With lateral hip offset $h$, thigh $L_2$, and shin $L_3$:

1. **Abduction roll:** Solve in the $YZ$ plane so the hip offset $h$ is tangent to the circle of radius $l_{yz} = \sqrt{y^2 + z^2 - h^2}$:
   $$q_1 = \operatorname{atan2}(y, -z) - \operatorname{atan2}(h, l_{yz})$$
2. **Hip & knee pitch:** Apply the 2-link law of cosines in the rotated $XZ$ plane with $d = \sqrt{x^2 + l_{yz}^2}$.
