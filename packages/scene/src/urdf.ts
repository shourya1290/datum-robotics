import * as THREE from 'three';
import URDFLoader, { type URDFRobot } from 'urdf-loader';
import type { ThemeTokens } from './theme.js';

export type { URDFRobot };

/**
 * Parse a URDF XML string into a Three.js URDFRobot with matte materials,
 * soft shadows, and a thin engineering-drawing outline pass.
 */
export function loadUrdfFromString(xml: string, tokens: ThemeTokens): URDFRobot {
  const loader = new URDFLoader();
  const robot = loader.parse(xml);

  // Convert URDF Z-up convention to Three.js Y-up
  robot.rotation.x = -Math.PI / 2;

  const outlineMaterial = new THREE.LineBasicMaterial({
    color: new THREE.Color(tokens.outline),
    transparent: true,
    opacity: 0.45,
  });

  robot.traverse((obj) => {
    if (obj instanceof THREE.Mesh) {
      obj.castShadow = true;
      obj.receiveShadow = true;

      const srcMat = obj.material;
      const baseColor =
        srcMat instanceof THREE.MeshPhongMaterial || srcMat instanceof THREE.MeshStandardMaterial
          ? srcMat.color.clone()
          : new THREE.Color('#C8C2B6');

      obj.material = new THREE.MeshStandardMaterial({
        color: baseColor,
        roughness: 0.85,
        metalness: 0.06,
      });

      const edges = new THREE.EdgesGeometry(obj.geometry, 28);
      const line = new THREE.LineSegments(edges, outlineMaterial);
      line.userData['isOutline'] = true;
      obj.add(line);
    }
  });

  return robot;
}

export function updateRobotOutlines(robot: URDFRobot, tokens: ThemeTokens): void {
  const color = new THREE.Color(tokens.outline);
  robot.traverse((obj) => {
    if (obj instanceof THREE.LineSegments && obj.userData['isOutline']) {
      const mat = obj.material;
      if (mat instanceof THREE.LineBasicMaterial) {
        mat.color.copy(color);
      }
    }
  });
}
