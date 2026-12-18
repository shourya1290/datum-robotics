import json
import os
from playground_arm.arm_math import solve_4dof_arm_ik, solve_scara_ik

GOLDEN = os.path.abspath(
    os.path.join(os.path.dirname(__file__), '../../../../docs/parity_golden.json')
)


def test_arm_parity() -> None:
    with open(GOLDEN, 'r', encoding='utf-8') as f:
        data = json.load(f)

    for p in data['arm4Dof']:
        ang, _ = solve_4dof_arm_ik(p['x'], p['y'], p['z'], p['pitch'])
        for got, exp in zip(ang, p['angles']):
            assert abs(got - exp) < 1e-4

    for p in data['scara']:
        ang, _ = solve_scara_ik(p['x'], p['y'], p['z'], p['yaw'])
        for got, exp in zip(ang, p['angles']):
            assert abs(got - exp) < 1e-4
