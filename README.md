# Datum

3D legged-locomotion and robotic-arm playgrounds in the browser, backed by shared URDF models and optional ROS 2 / Hermes WebSocket nodes.

- **Legs Lab** (`apps/legs`): Hex-18 Strider (hexapod), Quad-12 Pacer (quadruped), and Bip-14 Sway (humanoid) with an editable gait clock, 3D support polygon, stability margin, 6 terrain types, and Rapier ragdoll fall.
- **Arm Bench** (`apps/arm`): Kestrel-4/5/6 articulated arms and Gantry-S4 SCARA with Joint / Target (3D gizmo) / Run modes, manipulability & singularity gauges, Web Worker workspace cloud, and Rapier pick-and-place challenges.

## Quickstart: Local Sim (Browser Only)

Requires Node.js 20+.

```bash
npm install
npm run dev:legs   # http://localhost:5173
npm run dev:arm    # http://localhost:5174
```

Run tests, lint, and production builds:

```bash
npm test
npm run lint
npm run build
```

## Quickstart: ROS 2 Jazzy & Hermes Live Mode

Requires Docker with Compose.

```bash
make up
```

This builds the ROS 2 Jazzy Jalisco container (`rosbridge_suite` on `:9090`, `robot_state_publisher`, `playground_gait`, `playground_arm`) and the Vite dev server. In either browser app, switch the top-bar transport chip from **Local sim** to **ROS 2 (:9090)** or **Hermes (:8765)**.

To run the ROS 2 Python parity tests against `docs/parity_golden.json`:

```bash
colcon test --base-paths ros2_ws/src
```

## Hermes Agent WebSocket (3D Playground Section)

Both 3D apps (`apps/legs` and `apps/arm`) include a dedicated **Hermes Agent WebSocket** section in the left control rail (separate from the 2D playground and separate from ROS 2 `rosbridge`):

- **Default endpoint:** `ws://localhost:8765` (editable directly in the UI).
- **Client:** [`HermesLink`](packages/ros-link/src/link.ts) with exponential-backoff reconnect.
- **Channels:** subscribes to `joint_states` (`{ type: "subscribe", channel: "joint_states" }`) and publishes `cmd_vel`, `gait_params`, and `arm_target`.

## Design & Typography

- **Visual direction:** Drafting table meets instrument panel (warm paper `#F2EEE6` / night drawing `#0F141C`, graphite `#22252A`, signal burnt orange `#D9501E`, reserved amber & red for stability/limits).
- **Typography:** **IBM Plex Sans** (grotesque UI text) paired with **IBM Plex Mono** (`tabular-nums`, right-aligned live readouts).

## Maths Notes

- [Closed-Form 3-DOF Leg IK](docs/leg-ik.md)
- [Gait Timing, Bézier Swing, and Support Stability](docs/gait-and-stability.md)
- [Humanoid ZMP Preview Control & 6-DOF Leg IK](docs/zmp-preview-control.md)
- [Arm IK, Damped Least Squares & Path Planning](docs/arm-ik-and-planning.md)

## Third-Party Packages & Licenses

| Package | Purpose | License |
| --- | --- | --- |
| `three` | 3D WebGL rendering | MIT |
| `urdf-loader` | Browser URDF parsing | Apache-2.0 |
| `@dimforge/rapier3d-compat` | WebAssembly 3D rigid-body physics | Apache-2.0 |
| `vite` | Bundler and dev server | MIT |
| `vitest` | TypeScript unit test runner | MIT |
| `typescript` | Strict static typing | Apache-2.0 |
| `eslint` / `typescript-eslint` | Linting | MIT |

## Known Limits

- **Kinematic joint drive:** Gait and arm controllers drive joints kinematically; Rapier simulates the world (terrain, blocks, bin, contacts, gripper fixed joints, and humanoid ragdoll) rather than torque-controlled whole-body dynamics.
- **Hermes WebSocket schema:** `HermesLink` in `packages/ros-link/src/link.ts` uses a structured JSON envelope (`{ type, channel, payload }`) on `ws://localhost:8765`; adapt the message framing in `HermesLink` if your Hermes server expects a custom schema.
- **ROS 2 container:** `docker/Dockerfile.ros2` targets `ros:jazzy-ros-base-noble` (Ubuntu 24.04) and was verified on host via Python parity tests against `docs/parity_golden.json` rather than a full Docker daemon build on this macOS host.
