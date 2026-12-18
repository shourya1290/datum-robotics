import RAPIER from '@dimforge/rapier3d-compat';
import { createSeededRng } from '@datum/gait';
import {
  forwardKinematics,
  solveDampedLeastSquares,
  type SerialChain,
  type Vec3,
} from '@datum/kinematics';

let rapierInit: Promise<void> | null = null;
export function ensureArmRapier(): Promise<void> {
  if (!rapierInit) rapierInit = RAPIER.init();
  return rapierInit;
}

export interface BlockSpec {
  readonly id: number;
  readonly color: string;
  readonly halfExtent: number;
  readonly body: RAPIER.RigidBody;
  readonly collider: RAPIER.Collider;
}

export const BIN_CENTER_URDF: Vec3 = { x: 0.0, y: 0.34, z: 0.0 };
export const BIN_HALF_X = 0.11;
export const BIN_HALF_Y = 0.11;

/** Check if any link frame (after base_link) would pass through the table/floor. */
export function checkTableCollision(chain: SerialChain, q: readonly number[]): boolean {
  const fk = forwardKinematics(chain, q);
  for (let i = 1; i < fk.frames.length; i++) {
    const f = fk.frames[i];
    if (f && f.origin.z < 0.015) return true;
  }
  return fk.toolPosition.z < 0.01;
}

export class PickPlaceWorld {
  readonly world: RAPIER.World;
  readonly blocks: BlockSpec[] = [];
  readonly gripperBody: RAPIER.RigidBody;
  readonly leftFingerCollider: RAPIER.Collider;
  readonly rightFingerCollider: RAPIER.Collider;
  private graspJoint: RAPIER.ImpulseJoint | null = null;
  private graspedBlock: BlockSpec | null = null;
  gripperOpen = 0.035; // half-gap in metres

  constructor(seed: number) {
    // Use URDF Z-up? No, keep Rapier in Three.js Y-up (gravity -9.81 along Y)
    this.world = new RAPIER.World({ x: 0, y: -9.81, z: 0 });

    // Table surface at y = 0
    const tableBody = this.world.createRigidBody(
      RAPIER.RigidBodyDesc.fixed().setTranslation(0, -0.025, 0),
    );
    this.world.createCollider(RAPIER.ColliderDesc.cuboid(1.2, 0.025, 1.2).setFriction(0.9), tableBody);

    // Bin at URDF (0, 0.34, 0) -> Three.js (0, 0, -0.34)
    const bx = BIN_CENTER_URDF.x;
    const bz = -BIN_CENTER_URDF.y;
    const wallH = 0.045;
    const wallT = 0.01;
    const binBody = this.world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(bx, 0, bz));
    this.world.createCollider(RAPIER.ColliderDesc.cuboid(BIN_HALF_X, wallH, wallT).setTranslation(0, wallH, BIN_HALF_Y), binBody);
    this.world.createCollider(RAPIER.ColliderDesc.cuboid(BIN_HALF_X, wallH, wallT).setTranslation(0, wallH, -BIN_HALF_Y), binBody);
    this.world.createCollider(RAPIER.ColliderDesc.cuboid(wallT, wallH, BIN_HALF_Y).setTranslation(BIN_HALF_X, wallH, 0), binBody);
    this.world.createCollider(RAPIER.ColliderDesc.cuboid(wallT, wallH, BIN_HALF_Y).setTranslation(-BIN_HALF_X, wallH, 0), binBody);

    // Seeded blocks on the table in front of the arm
    const rng = createSeededRng(seed);
    const colors = ['#D9501E', '#3B6E8C', '#5A7D5A'] as const;
    for (let i = 0; i < 3; i++) {
      const half = 0.02;
      const ux = 0.24 + rng() * 0.14;
      const uy = -0.14 + i * 0.12 + (rng() - 0.5) * 0.04;
      const rb = this.world.createRigidBody(
        RAPIER.RigidBodyDesc.dynamic()
          .setTranslation(ux, half + 0.001, -uy)
          .setLinearDamping(0.4)
          .setAngularDamping(0.6),
      );
      const col = this.world.createCollider(
        RAPIER.ColliderDesc.cuboid(half, half, half).setFriction(0.95).setRestitution(0.05),
        rb,
      );
      this.blocks.push({ id: i, color: colors[i] ?? '#D9501E', halfExtent: half, body: rb, collider: col });
    }

    // Kinematic gripper body with two finger contact sensors
    this.gripperBody = this.world.createRigidBody(
      RAPIER.RigidBodyDesc.kinematicPositionBased().setTranslation(0.3, 0.3, 0),
    );
    this.leftFingerCollider = this.world.createCollider(
      RAPIER.ColliderDesc.cuboid(0.012, 0.025, 0.006)
        .setTranslation(0, -0.02, this.gripperOpen)
        .setActiveEvents(RAPIER.ActiveEvents.COLLISION_EVENTS),
      this.gripperBody,
    );
    this.rightFingerCollider = this.world.createCollider(
      RAPIER.ColliderDesc.cuboid(0.012, 0.025, 0.006)
        .setTranslation(0, -0.02, -this.gripperOpen)
        .setActiveEvents(RAPIER.ActiveEvents.COLLISION_EVENTS),
      this.gripperBody,
    );
  }

  setGripperPose(urdfToolPos: Vec3, fingerHalfGap: number): void {
    this.gripperOpen = fingerHalfGap;
    this.gripperBody.setNextKinematicTranslation({
      x: urdfToolPos.x,
      y: urdfToolPos.z,
      z: -urdfToolPos.y,
    });
    this.leftFingerCollider.setTranslationWrtParent({ x: 0, y: -0.02, z: fingerHalfGap });
    this.rightFingerCollider.setTranslationWrtParent({ x: 0, y: -0.02, z: -fingerHalfGap });
  }

  /**
   * Grasp rule: when both finger sensors touch (or enclose) the same block and
   * fingers stop closing, create a fixed joint. Opening removes it.
   */
  updateGrasp(closing: boolean): void {
    if (!closing) {
      if (this.graspJoint) {
        this.world.removeImpulseJoint(this.graspJoint, true);
        this.graspJoint = null;
        this.graspedBlock = null;
      }
      return;
    }

    if (this.graspJoint) return;

    const gPos = this.gripperBody.translation();
    for (const block of this.blocks) {
      let leftTouch = false;
      let rightTouch = false;
      this.world.contactPair(this.leftFingerCollider, block.collider, () => {
        leftTouch = true;
      });
      this.world.contactPair(this.rightFingerCollider, block.collider, () => {
        rightTouch = true;
      });

      const bPos = block.body.translation();
      const closeEnough =
        Math.hypot(bPos.x - gPos.x, bPos.z - gPos.z) < 0.032 &&
        Math.abs(bPos.y - (gPos.y - 0.02)) < 0.035 &&
        this.gripperOpen <= block.halfExtent + 0.008;

      if ((leftTouch && rightTouch) || closeEnough) {
        const localAnchorBlock = {
          x: gPos.x - bPos.x,
          y: gPos.y - bPos.y,
          z: gPos.z - bPos.z,
        };
        this.graspJoint = this.world.createImpulseJoint(
          RAPIER.JointData.fixed(
            { x: 0, y: 0, z: 0 },
            { x: 0, y: 0, z: 0, w: 1 },
            localAnchorBlock,
            { x: 0, y: 0, z: 0, w: 1 },
          ),
          this.gripperBody,
          block.body,
          true,
        );
        this.graspedBlock = block;
        break;
      }
    }
  }

  step(dt: number): void {
    this.world.timestep = dt;
    this.world.step();
  }

  countBlocksInBin(): number {
    let count = 0;
    for (const block of this.blocks) {
      const p = block.body.translation();
      const inX = Math.abs(p.x - BIN_CENTER_URDF.x) <= BIN_HALF_X - 0.005;
      const inZ = Math.abs(p.z - -BIN_CENTER_URDF.y) <= BIN_HALF_Y - 0.005;
      const onFloor = p.y >= 0 && p.y <= 0.12;
      if (inX && inZ && onFloor) count += 1;
    }
    return count;
  }

  get isHolding(): boolean {
    return this.graspedBlock !== null;
  }

  dispose(): void {
    this.world.free();
  }
}

/**
 * Deterministic pick-and-place runner used both for the UI challenge and the
 * 10-seed Vitest verification.
 */
export function runSeededPickAndPlace(
  chain: SerialChain,
  seed: number,
  dt = 1 / 120,
): { readonly blocksInBin: number; readonly totalJointTravel: number } {
  const sim = new PickPlaceWorld(seed);
  let q = [0, 0.25, 0.9, 0.2, 0, 0];
  let totalJointTravel = 0;

  // Let blocks settle on table
  for (let s = 0; s < 30; s++) sim.step(dt);

  const moveTo = (target: Vec3, fingerGap: number, closing: boolean, steps: number) => {
    const tf = [
      1, 0, 0, target.x,
      0, 1, 0, target.y,
      0, 0, 1, target.z,
      0, 0, 0, 1,
    ] as const;
    for (let s = 0; s < steps; s++) {
      const ik = solveDampedLeastSquares(chain, tf, q, { maxIterations: 25, solveOrientation: false });
      for (let i = 0; i < q.length; i++) {
        totalJointTravel += Math.abs((ik.angles[i] ?? 0) - (q[i] ?? 0));
      }
      q = [...ik.angles];
      const toolPos = forwardKinematics(chain, q).toolPosition;
      sim.setGripperPose(toolPos, fingerGap);
      sim.updateGrasp(closing);
      sim.step(dt);
    }
  };

  for (let i = 0; i < sim.blocks.length; i++) {
    const block = sim.blocks[i];
    if (!block) continue;
    const bp = block.body.translation();
    const urdfBlock: Vec3 = { x: bp.x, y: -bp.z, z: bp.y };

    // Approach above block, descend, close gripper, lift, move over bin, release
    moveTo({ x: urdfBlock.x, y: urdfBlock.y, z: 0.18 }, 0.036, false, 60);
    moveTo({ x: urdfBlock.x, y: urdfBlock.y, z: urdfBlock.z + 0.02 }, 0.036, false, 50);
    moveTo({ x: urdfBlock.x, y: urdfBlock.y, z: urdfBlock.z + 0.02 }, 0.018, true, 30);
    moveTo({ x: urdfBlock.x, y: urdfBlock.y, z: 0.22 }, 0.018, true, 50);
    moveTo({ x: BIN_CENTER_URDF.x, y: BIN_CENTER_URDF.y, z: 0.22 }, 0.018, true, 70);
    moveTo({ x: BIN_CENTER_URDF.x, y: BIN_CENTER_URDF.y, z: 0.12 }, 0.036, false, 45);
  }

  for (let s = 0; s < 60; s++) sim.step(dt);
  const blocksInBin = sim.countBlocksInBin();
  sim.dispose();

  return { blocksInBin, totalJointTravel };
}
