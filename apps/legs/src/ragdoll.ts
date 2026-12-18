import RAPIER from '@dimforge/rapier3d-compat';
import * as THREE from 'three';
import type { ThemeTokens } from '@datum/scene';

let rapierReady: Promise<void> | null = null;
export function ensureRapier(): Promise<void> {
  if (!rapierReady) rapierReady = RAPIER.init();
  return rapierReady;
}

interface RagdollPart {
  body: RAPIER.RigidBody;
  mesh: THREE.Mesh;
}

/**
 * Rapier 3D physics ragdoll spawned when the humanoid ZMP stays > 2 cm outside
 * support for 0.3 s.
 */
export class HumanoidRagdoll {
  readonly group = new THREE.Group();
  private world: RAPIER.World | null = null;
  private parts: RagdollPart[] = [];

  async spawn(
    pelvisThreePos: THREE.Vector3,
    vxThree: number,
    vzThree: number,
    tokens: ThemeTokens,
  ): Promise<void> {
    await ensureRapier();
    this.dispose();

    const world = new RAPIER.World({ x: 0, y: -9.81, z: 0 });
    this.world = world;

    const groundBody = world.createRigidBody(
      RAPIER.RigidBodyDesc.fixed().setTranslation(pelvisThreePos.x, -0.05, pelvisThreePos.z),
    );
    world.createCollider(RAPIER.ColliderDesc.cuboid(10, 0.05, 10).setFriction(0.8), groundBody);

    const matBody = new THREE.MeshStandardMaterial({ color: tokens.panel, roughness: 0.85 });
    const matAccent = new THREE.MeshStandardMaterial({ color: tokens.signal, roughness: 0.8 });
    const edgeMat = new THREE.LineBasicMaterial({ color: tokens.outline, transparent: true, opacity: 0.45 });

    const addBox = (
      hx: number,
      hy: number,
      hz: number,
      pos: THREE.Vector3,
      accent = false,
      linvel?: { x: number; y: number; z: number },
    ): RAPIER.RigidBody => {
      const desc = RAPIER.RigidBodyDesc.dynamic()
        .setTranslation(pos.x, pos.y, pos.z)
        .setLinearDamping(0.2)
        .setAngularDamping(0.3);
      if (linvel) desc.setLinvel(linvel.x, linvel.y, linvel.z);
      const rb = world.createRigidBody(desc);
      world.createCollider(RAPIER.ColliderDesc.cuboid(hx, hy, hz).setRestitution(0.1).setFriction(0.7), rb);

      const geo = new THREE.BoxGeometry(hx * 2, hy * 2, hz * 2);
      const mesh = new THREE.Mesh(geo, accent ? matAccent : matBody);
      mesh.castShadow = true;
      mesh.add(new THREE.LineSegments(new THREE.EdgesGeometry(geo), edgeMat));
      mesh.position.copy(pos);
      this.group.add(mesh);
      this.parts.push({ body: rb, mesh });
      return rb;
    };

    const torso = addBox(
      0.07,
      0.22,
      0.11,
      new THREE.Vector3(pelvisThreePos.x, pelvisThreePos.y + 0.16, pelvisThreePos.z),
      false,
      { x: vxThree, y: 0, z: vzThree },
    );

    const head = addBox(
      0.055,
      0.055,
      0.055,
      new THREE.Vector3(pelvisThreePos.x, pelvisThreePos.y + 0.44, pelvisThreePos.z),
      true,
    );
    world.createImpulseJoint(
      RAPIER.JointData.spherical({ x: 0, y: 0.22, z: 0 }, { x: 0, y: -0.06, z: 0 }),
      torso,
      head,
      true,
    );

    for (const sideZ of [-0.09, 0.09]) {
      const thigh = addBox(
        0.03,
        0.13,
        0.03,
        new THREE.Vector3(pelvisThreePos.x, pelvisThreePos.y - 0.14, pelvisThreePos.z + sideZ),
      );
      world.createImpulseJoint(
        RAPIER.JointData.spherical({ x: 0, y: -0.2, z: sideZ }, { x: 0, y: 0.13, z: 0 }),
        torso,
        thigh,
        true,
      );

      const shin = addBox(
        0.025,
        0.13,
        0.025,
        new THREE.Vector3(pelvisThreePos.x, pelvisThreePos.y - 0.40, pelvisThreePos.z + sideZ),
        true,
      );
      world.createImpulseJoint(
        RAPIER.JointData.revolute({ x: 0, y: -0.13, z: 0 }, { x: 0, y: 0.13, z: 0 }, { x: 0, y: 0, z: 1 }),
        thigh,
        shin,
        true,
      );
    }
  }

  step(dt: number): void {
    if (!this.world) return;
    this.world.timestep = dt;
    this.world.step();
    for (const part of this.parts) {
      const t = part.body.translation();
      const r = part.body.rotation();
      part.mesh.position.set(t.x, t.y, t.z);
      part.mesh.quaternion.set(r.x, r.y, r.z, r.w);
    }
  }

  dispose(): void {
    for (const part of this.parts) {
      part.mesh.geometry.dispose();
      this.group.remove(part.mesh);
    }
    this.parts = [];
    this.world?.free();
    this.world = null;
  }
}
