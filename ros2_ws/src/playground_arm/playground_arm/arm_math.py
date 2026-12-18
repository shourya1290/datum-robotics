import math
from typing import Tuple

BASE_HEIGHT = 0.12
UPPER_ARM = 0.26
FOREARM = 0.22
TOOL_LENGTH = 0.08

SCARA_BASE_HEIGHT = 0.28
SCARA_LINK1 = 0.24
SCARA_LINK2 = 0.20


def clamp(v: float, lo: float, hi: float) -> float:
    return min(hi, max(lo, v))


def wrap_angle(rad: float) -> float:
    two_pi = math.pi * 2.0
    wrapped = (rad + math.pi) % two_pi
    if wrapped < 0.0:
        wrapped += two_pi
    return wrapped - math.pi


def solve_4dof_arm_ik(
    tx: float, ty: float, tz: float, pitch_rad: float
) -> Tuple[Tuple[float, float, float, float], bool]:
    q1 = math.atan2(ty, tx)
    r_total = math.hypot(tx, ty)
    z_rel = tz - BASE_HEIGHT
    rw = r_total - TOOL_LENGTH * math.cos(pitch_rad)
    zw_down = -z_rel - TOOL_LENGTH * math.sin(pitch_rad)

    min_r = abs(UPPER_ARM - FOREARM) + 1e-6
    max_r = UPPER_ARM + FOREARM - 1e-6
    d_raw = math.hypot(rw, zw_down)
    reachable_2 = min_r <= d_raw <= max_r
    d = clamp(d_raw, min_r, max_r)
    scale = d / d_raw if d_raw > 1e-9 else 1.0
    rc = rw * scale
    zc = zw_down * scale

    cos_elbow = clamp(
        (d * d - UPPER_ARM * UPPER_ARM - FOREARM * FOREARM) / (2.0 * UPPER_ARM * FOREARM),
        -1.0,
        1.0,
    )
    q3 = math.acos(cos_elbow)
    alpha = math.atan2(zc, rc)
    beta = math.atan2(FOREARM * math.sin(q3), UPPER_ARM + FOREARM * math.cos(q3))
    q2 = alpha - beta
    q4 = wrap_angle(pitch_rad - (q2 + q3))
    return (q1, q2, q3, q4), reachable_2


def solve_scara_ik(
    tx: float, ty: float, tz: float, tool_yaw_rad: float
) -> Tuple[Tuple[float, float, float, float], bool]:
    min_r = abs(SCARA_LINK1 - SCARA_LINK2) + 1e-6
    max_r = SCARA_LINK1 + SCARA_LINK2 - 1e-6
    d_raw = math.hypot(tx, ty)
    xy_ok = min_r <= d_raw <= max_r
    d = clamp(d_raw, min_r, max_r)
    scale = d / d_raw if d_raw > 1e-9 else 1.0
    xc, yc = tx * scale, ty * scale
    cos_q2 = clamp(
        (d * d - SCARA_LINK1 * SCARA_LINK1 - SCARA_LINK2 * SCARA_LINK2)
        / (2.0 * SCARA_LINK1 * SCARA_LINK2),
        -1.0,
        1.0,
    )
    q2 = math.acos(cos_q2)
    q1 = math.atan2(yc, xc) - math.atan2(SCARA_LINK2 * math.sin(q2), SCARA_LINK1 + SCARA_LINK2 * math.cos(q2))
    q3_raw = tz - SCARA_BASE_HEIGHT
    q4 = wrap_angle(tool_yaw_rad - (q1 + q2))
    return (
        clamp(q1, -2.6, 2.6),
        clamp(q2, -2.6, 2.6),
        clamp(q3_raw, -0.25, 0.05),
        q4,
    ), xy_ok and (-0.25 <= q3_raw <= 0.05)
