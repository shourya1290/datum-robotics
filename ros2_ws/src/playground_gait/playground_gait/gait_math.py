import math
from typing import Dict, List, Tuple

BINOMIAL_8 = (1, 8, 28, 56, 70, 56, 28, 8, 1)
APEX_SCALE_8 = 256.0 / 182.0

HEXAPOD_COXA = 0.06
HEXAPOD_FEMUR = 0.14
HEXAPOD_TIBIA = 0.20

HEXAPOD_MOUNTS: List[Tuple[str, float, float, float, Tuple[float, float, float]]] = [
    ("fl", 0.14, 0.09, math.pi / 4, (0.28, 0.23, -0.14)),
    ("ml", 0.0, 0.11, math.pi / 2, (0.0, 0.31, -0.14)),
    ("rl", -0.14, 0.09, 3 * math.pi / 4, (-0.28, 0.23, -0.14)),
    ("fr", 0.14, -0.09, -math.pi / 4, (0.28, -0.23, -0.14)),
    ("mr", 0.0, -0.11, -math.pi / 2, (0.0, -0.31, -0.14)),
    ("rr", -0.14, -0.09, -3 * math.pi / 4, (-0.28, -0.23, -0.14)),
]

GAIT_PRESETS: Dict[str, Tuple[float, Dict[str, float]]] = {
    "tripod": (0.5, {"fl": 0.0, "mr": 0.0, "rl": 0.0, "fr": 0.5, "ml": 0.5, "rr": 0.5}),
    "ripple": (2.0 / 3.0, {"rl": 0.0, "ml": 1.0 / 3.0, "fl": 2.0 / 3.0, "rr": 0.5, "mr": (0.5 + 1.0 / 3.0) % 1.0, "fr": (0.5 + 2.0 / 3.0) % 1.0}),
    "wave": (5.0 / 6.0, {"rl": 0.0, "ml": 1.0 / 6.0, "fl": 2.0 / 6.0, "rr": 0.5, "mr": 4.0 / 6.0, "fr": 5.0 / 6.0}),
}


def clamp(v: float, lo: float, hi: float) -> float:
    return min(hi, max(lo, v))


def eval_bezier8(pts: Tuple[float, ...], u: float) -> float:
    t = clamp(u, 0.0, 1.0)
    omt = 1.0 - t
    return sum(BINOMIAL_8[k] * (t ** k) * (omt ** (8 - k)) * pts[k] for k in range(9))


def evaluate_swing_bezier(u: float, start_x: float, end_x: float, step_height: float) -> Tuple[float, float]:
    dx = end_x - start_x
    x_pts = (
        start_x,
        start_x,
        start_x + 0.1 * dx,
        start_x + 0.3 * dx,
        start_x + 0.5 * dx,
        end_x - 0.3 * dx,
        end_x - 0.1 * dx,
        end_x,
        end_x,
    )
    hc = step_height * APEX_SCALE_8
    z_pts = (0.0, 0.0, 0.0, hc, hc, hc, 0.0, 0.0, 0.0)
    return eval_bezier8(x_pts, u), eval_bezier8(z_pts, u)


def evaluate_stance_line(u: float, start_x: float, end_x: float) -> Tuple[float, float]:
    t = clamp(u, 0.0, 1.0)
    return start_x + (end_x - start_x) * t, 0.0


def solve_hexapod_leg_ik(tx: float, ty: float, tz: float) -> Tuple[float, float, float]:
    q1 = math.atan2(ty, tx)
    r_total = math.hypot(tx, ty)
    r = r_total - HEXAPOD_COXA
    z_down = -tz
    min_r = abs(HEXAPOD_FEMUR - HEXAPOD_TIBIA) + 1e-6
    max_r = HEXAPOD_FEMUR + HEXAPOD_TIBIA - 1e-6
    d_raw = math.hypot(r, z_down)
    d = clamp(d_raw, min_r, max_r)
    scale = d / d_raw if d_raw > 1e-9 else 1.0
    rc = r * scale
    zc = z_down * scale
    cos_knee = clamp(
        (d * d - HEXAPOD_FEMUR * HEXAPOD_FEMUR - HEXAPOD_TIBIA * HEXAPOD_TIBIA)
        / (2.0 * HEXAPOD_FEMUR * HEXAPOD_TIBIA),
        -1.0,
        1.0,
    )
    q3 = math.acos(cos_knee)
    alpha = math.atan2(zc, rc)
    beta = math.atan2(HEXAPOD_TIBIA * math.sin(q3), HEXAPOD_FEMUR + HEXAPOD_TIBIA * math.cos(q3))
    q2 = alpha - beta
    return q1, q2, q3


def compute_hexapod_sample(
    gait_name: str,
    cycle_phase: float,
    step_length: float,
    step_height: float,
    body_height: float,
) -> Dict[str, Tuple[float, float, float]]:
    beta, offsets = GAIT_PRESETS[gait_name]
    half = step_length * 0.5
    feet: Dict[str, Tuple[float, float, float]] = {}
    for leg_id, _hx, _hy, _yaw, neutral in HEXAPOD_MOUNTS:
        leg_phase = (cycle_phase + offsets[leg_id] + 1.0) % 1.0
        if leg_phase < beta:
            tx, tz = evaluate_stance_line(leg_phase / beta, half, -half)
        else:
            tx, tz = evaluate_swing_bezier((leg_phase - beta) / (1.0 - beta), -half, half, step_height)
        feet[leg_id] = (neutral[0] + tx, neutral[1], -body_height + tz)
    return feet
