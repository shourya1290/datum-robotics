import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import type { ThemeTokens } from './theme.js';

export interface Viewport {
  readonly scene: THREE.Scene;
  readonly camera: THREE.PerspectiveCamera;
  readonly renderer: THREE.WebGLRenderer;
  readonly controls: OrbitControls;
  setTheme(tokens: ThemeTokens): void;
  setGridCenter(worldX: number, worldZ: number): void;
  render(frameTimeMs: number): void;
  dispose(): void;
}

const SHADOW_DOWNGRADE_THRESHOLD_MS = 20;
const SHADOW_DOWNGRADE_FRAMES = 10;

export function createViewport(container: HTMLElement, tokens: ThemeTokens): Viewport {
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(tokens.bg);

  const camera = new THREE.PerspectiveCamera(
    42,
    container.clientWidth / Math.max(1, container.clientHeight),
    0.05,
    50,
  );
  camera.position.set(1.2, 0.9, 1.4);

  const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  renderer.setSize(container.clientWidth, container.clientHeight);
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  container.appendChild(renderer.domElement);

  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.dampingFactor = 0.08;
  controls.target.set(0, 0.25, 0);
  controls.update();

  const hemi = new THREE.HemisphereLight('#FFFFFF', '#777777', 0.85);
  scene.add(hemi);

  const sun = new THREE.DirectionalLight('#FFFDF8', 1.35);
  sun.position.set(2.5, 4.0, 2.0);
  sun.castShadow = true;
  sun.shadow.mapSize.set(1024, 1024);
  sun.shadow.camera.near = 0.5;
  sun.shadow.camera.far = 12;
  const d = 2.5;
  sun.shadow.camera.left = -d;
  sun.shadow.camera.right = d;
  sun.shadow.camera.top = d;
  sun.shadow.camera.bottom = -d;
  sun.shadow.bias = -0.0005;
  scene.add(sun);

  const groundGeo = new THREE.PlaneGeometry(12, 12);
  const groundMat = new THREE.ShadowMaterial({ opacity: 0.14 });
  const ground = new THREE.Mesh(groundGeo, groundMat);
  ground.rotation.x = -Math.PI / 2;
  ground.receiveShadow = true;
  scene.add(ground);

  let grid = new THREE.GridHelper(6, 60, tokens.gridMajor, tokens.gridMinor);
  grid.position.y = 0.001;
  scene.add(grid);

  // 1.0 m scale bar along +X at z = 1.2 m
  const scaleGeo = new THREE.BufferGeometry().setFromPoints([
    new THREE.Vector3(-0.5, 0.003, 1.2),
    new THREE.Vector3(0.5, 0.003, 1.2),
    new THREE.Vector3(-0.5, 0.003, 1.15),
    new THREE.Vector3(-0.5, 0.003, 1.25),
    new THREE.Vector3(0.5, 0.003, 1.15),
    new THREE.Vector3(0.5, 0.003, 1.25),
  ]);
  const scaleMat = new THREE.LineBasicMaterial({ color: tokens.muted });
  const scaleBar = new THREE.LineSegments(scaleGeo, scaleMat);
  scene.add(scaleBar);

  const onResize = () => {
    const w = container.clientWidth;
    const h = Math.max(1, container.clientHeight);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    renderer.setSize(w, h);
  };
  window.addEventListener('resize', onResize);

  let slowFrames = 0;

  return {
    scene,
    camera,
    renderer,
    controls,
    setTheme(nextTokens: ThemeTokens) {
      scene.background = new THREE.Color(nextTokens.bg);
      scene.remove(grid);
      grid.dispose();
      grid = new THREE.GridHelper(6, 60, nextTokens.gridMajor, nextTokens.gridMinor);
      grid.position.y = 0.001;
      scene.add(grid);
      scaleMat.color.set(nextTokens.muted);
    },
    setGridCenter(worldX: number, worldZ: number) {
      const gx = Math.round(worldX);
      const gz = Math.round(worldZ);
      ground.position.set(gx, 0, gz);
      grid.position.set(gx, 0.001, gz);
      scaleBar.position.set(gx, 0, gz);
    },
    render(frameTimeMs: number) {
      if (renderer.shadowMap.enabled && frameTimeMs > SHADOW_DOWNGRADE_THRESHOLD_MS) {
        slowFrames += 1;
        if (slowFrames >= SHADOW_DOWNGRADE_FRAMES) {
          renderer.shadowMap.enabled = false;
          sun.castShadow = false;
        }
      } else {
        slowFrames = 0;
      }
      controls.update();
      renderer.render(scene, camera);
    },
    dispose() {
      window.removeEventListener('resize', onResize);
      controls.dispose();
      renderer.dispose();
      renderer.domElement.remove();
    },
  };
}
