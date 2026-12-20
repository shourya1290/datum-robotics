# IDENTITY.md — Datum Robotics: Plant Inspection Patrol & Machine-Tending Arm

- **Scenario:** Uneven-terrain legged robot gauge patrol (hexapod/quadruped/humanoid ZMP) paired with a Kestrel-4/5/6 & SCARA machine-tending arm.
- **Standards:** ISO/TS 15066 cobot force limits, ROS 2 Jazzy `rosbridge` / `hermes-ws-v1`.
- **KPIs:** Terrain patrol coverage (`%`), stability margin (`mm`), IK error (`0.0 rad` vs golden JSON), pick-and-place reliability (`10/10` seeded runs).
- **Visual Identity:** Warm technical blueprint (`#F2EEE6` paper / `#D9501E` safety orange / `IBM Plex Mono`).
- **Showpiece Script:** `npm test -- --run && pytest -q` (golden-JSON parity + 10/10 seeded pick-and-place).
- **Validation Dataset:** `docs/parity_golden.json` (TypeScript ↔ Python ↔ ROS 2 `playground_arm`).
