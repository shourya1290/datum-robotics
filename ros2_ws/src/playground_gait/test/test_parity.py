import json
import math
import os
from playground_gait.gait_math import compute_hexapod_sample

GOLDEN = os.path.abspath(
    os.path.join(os.path.dirname(__file__), '../../../../docs/parity_golden.json')
)


def test_gait_parity() -> None:
    with open(GOLDEN, 'r', encoding='utf-8') as f:
        data = json.load(f)

    for sample in data['gaitSamples']:
        feet = compute_hexapod_sample(
            sample['gait'],
            sample['phase'],
            sample['stepLength'],
            sample['stepHeight'],
            sample['bodyHeight'],
        )
        for leg_id, exp in sample['feet'].items():
            got = feet[leg_id]
            err = math.sqrt(sum((got[i] - exp[i]) ** 2 for i in range(3)))
            assert err < 0.001, f"{sample['gait']} {leg_id} err={err}"
