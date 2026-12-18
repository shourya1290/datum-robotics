import * as THREE from 'three';
import type { SupportStability } from '@datum/gait';
import type { ThemeTokens } from '@datum/scene';

export class SupportOverlay {
  readonly group = new THREE.Group();
  private readonly lineMat: THREE.LineBasicMaterial;
  private readonly fillMat: THREE.MeshBasicMaterial;
  private readonly comMat: THREE.MeshBasicMaterial;
  private readonly line: THREE.Line;
  private readonly fillMesh: THREE.Mesh;
  private readonly comDot: THREE.Mesh;
  private readonly plumbLine: THREE.Line;

  constructor(tokens: ThemeTokens) {
    this.lineMat = new THREE.LineBasicMaterial({ color: tokens.text });
    this.fillMat = new THREE.MeshBasicMaterial({
      color: tokens.text,
      transparent: true,
      opacity: 0.1,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    this.comMat = new THREE.MeshBasicMaterial({ color: tokens.signal });

    this.line = new THREE.Line(new THREE.BufferGeometry(), this.lineMat);
    this.fillMesh = new THREE.Mesh(new THREE.BufferGeometry(), this.fillMat);
    this.fillMesh.rotation.x = -Math.PI / 2;
    this.fillMesh.position.y = 0.004;

    this.comDot = new THREE.Mesh(new THREE.CircleGeometry(0.018, 24), this.comMat);
    this.comDot.rotation.x = -Math.PI / 2;
    this.comDot.position.y = 0.006;

    this.plumbLine = new THREE.Line(
      new THREE.BufferGeometry().setFromPoints([
        new THREE.Vector3(0, 0, 0),
        new THREE.Vector3(0, 0.14, 0),
      ]),
      new THREE.LineBasicMaterial({ color: tokens.signal, transparent: true, opacity: 0.6 }),
    );

    this.group.add(this.fillMesh, this.line, this.comDot, this.plumbLine);
  }

  update(stability: SupportStability, bodyHeight: number, tokens: ThemeTokens): void {
    const colorHex =
      stability.status === 'unstable'
        ? tokens.red
        : stability.status === 'marginal'
          ? tokens.amber
          : tokens.text;
    this.lineMat.color.set(colorHex);
    this.fillMat.color.set(colorHex);
    this.comMat.color.set(stability.status === 'stable' ? tokens.signal : colorHex);

    // Update CoM dot and plumb line (URDF X,Y -> Three X,-Y)
    const cx = stability.com.x;
    const cz = -stability.com.y;
    this.comDot.position.set(cx, 0.006, cz);
    this.plumbLine.geometry.dispose();
    this.plumbLine.geometry = new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(cx, 0.006, cz),
      new THREE.Vector3(cx, bodyHeight, cz),
    ]);

    if (stability.hull.length >= 2) {
      const pts = stability.hull.map((p) => new THREE.Vector3(p.x, 0.005, -p.y));
      const first = pts[0];
      if (first) pts.push(first.clone());
      this.line.geometry.dispose();
      this.line.geometry = new THREE.BufferGeometry().setFromPoints(pts);
      this.line.visible = true;
    } else {
      this.line.visible = false;
    }

    if (stability.hull.length >= 3) {
      // Shape in XY, rotated -pi/2 around X maps (x, y) -> (x, 0, -y)
      const shape = new THREE.Shape();
      stability.hull.forEach((p, idx) => {
        if (idx === 0) shape.moveTo(p.x, p.y);
        else shape.lineTo(p.x, p.y);
      });
      shape.closePath();
      this.fillMesh.geometry.dispose();
      this.fillMesh.geometry = new THREE.ShapeGeometry(shape);
      this.fillMesh.visible = true;
    } else {
      this.fillMesh.visible = false;
    }
  }
}
