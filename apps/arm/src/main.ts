import '@datum/scene/src/styles.css';
import * as THREE from 'three';
import { TransformControls } from 'three/examples/jsm/controls/TransformControls.js';
import { FIXED_TIMESTEP, FixedTimestepLoop } from '@datum/gait';
import {
  computeJacobian,
  create4DofArmChain,
  create5DofArmChain,
  create6DofArmChain,
  createScaraChain,
  forwardKinematics,
  planCartesianLinePath,
  planJointQuinticPath,
  radToDeg,
  solve4DofArmIk,
  solve5DofArmIk,
  solveDampedLeastSquares,
  solveScaraIk,
  type ArticulatedArmDims,
  type Mat4,
  type PathType,
  type PlannedTrajectory,
  type ScaraDims,
  type SerialChain,
  type Vec3,
} from '@datum/kinematics';
import {
  HermesLink,
  LocalSimLink,
  RosbridgeLink,
  type JointStateMsg,
  type RobotLink,
  type TransportKind,
} from '@datum/ros-link';
import {
  FAVICON_SVG_DATA_URI,
  ICONS,
  applyTheme,
  createDatumWordmark,
  createViewport,
  loadUrdfFromString,
  updateRobotOutlines,
  type ThemeMode,
  type URDFRobot,
} from '@datum/scene';
import arm4Urdf from '../../../ros2_ws/src/playground_description/urdf/arm_4dof.urdf?raw';
import arm5Urdf from '../../../ros2_ws/src/playground_description/urdf/arm_5dof.urdf?raw';
import arm6Urdf from '../../../ros2_ws/src/playground_description/urdf/arm_6dof.urdf?raw';
import scaraUrdf from '../../../ros2_ws/src/playground_description/urdf/scara.urdf?raw';
import {
  BIN_CENTER_URDF,
  BIN_HALF_X,
  BIN_HALF_Y,
  PickPlaceWorld,
  checkTableCollision,
  ensureArmRapier,
} from './pick-place.js';
import type { WorkspaceWorkerResponse } from './workspace.worker.js';

const favicon = document.createElement('link');
favicon.rel = 'icon';
favicon.href = FAVICON_SVG_DATA_URI;
document.head.appendChild(favicon);

const root = document.getElementById('app');
if (!root) throw new Error('Missing #app mount');

let themeMode: ThemeMode = 'light';
let tokens = applyTheme(themeMode);

type ArmKind = '6dof' | '4dof' | '5dof' | 'scara';
type ControlMode = 'joint' | 'target' | 'run';

const ARM_DIMS: ArticulatedArmDims = {
  baseHeight: 0.12,
  upperArm: 0.26,
  forearm: 0.22,
  toolLength: 0.08,
};
const SCARA_DIMS: ScaraDims = { baseHeight: 0.28, link1: 0.24, link2: 0.2 };

function getChain(kind: ArmKind): SerialChain {
  if (kind === '4dof') return create4DofArmChain(ARM_DIMS);
  if (kind === '5dof') return create5DofArmChain(ARM_DIMS);
  if (kind === '6dof') return create6DofArmChain(ARM_DIMS);
  return createScaraChain(SCARA_DIMS);
}

function getUrdf(kind: ArmKind): string {
  if (kind === '4dof') return arm4Urdf;
  if (kind === '5dof') return arm5Urdf;
  if (kind === '6dof') return arm6Urdf;
  return scaraUrdf;
}

/** Convert URDF Z-up frame (Mat4) into Three.js Y-up position and quaternion. */
function urdfMat4ToThree(m: Mat4): { pos: THREE.Vector3; quat: THREE.Quaternion } {
  // URDF (x, y, z) -> Three (x, z, -y) via Rx(-pi/2)
  const pos = new THREE.Vector3(m[3], m[11], -m[7]);
  const urdfRot = new THREE.Matrix4().set(
    m[0], m[1], m[2], 0,
    m[4], m[5], m[6], 0,
    m[8], m[9], m[10], 0,
    0, 0, 0, 1,
  );
  const rx = new THREE.Matrix4().makeRotationX(-Math.PI / 2);
  const worldRot = rx.multiply(urdfRot);
  const quat = new THREE.Quaternion().setFromRotationMatrix(worldRot);
  return { pos, quat };
}

/** Convert Three.js Y-up targetMarker pose back into URDF Z-up Mat4 + Euler angles. */
function threePoseToUrdfMat4(pos: THREE.Vector3, quat: THREE.Quaternion): {
  pos: Vec3;
  tf: Mat4;
  pitchRad: number;
  rollRad: number;
  yawRad: number;
} {
  const rxInv = new THREE.Matrix4().makeRotationX(Math.PI / 2);
  const threeRot = new THREE.Matrix4().makeRotationFromQuaternion(quat);
  const urdfRot = rxInv.multiply(threeRot);
  const e = urdfRot.elements;
  const uPos: Vec3 = { x: pos.x, y: -pos.z, z: pos.y };
  const tf: Mat4 = [
    e[0] ?? 1, e[4] ?? 0, e[8] ?? 0, uPos.x,
    e[1] ?? 0, e[5] ?? 1, e[9] ?? 0, uPos.y,
    e[2] ?? 0, e[6] ?? 0, e[10] ?? 1, uPos.z,
    0, 0, 0, 1,
  ];
  const euler = new THREE.Euler().setFromRotationMatrix(urdfRot, 'ZYX');
  return { pos: uPos, tf, pitchRad: euler.y, rollRad: euler.x, yawRad: euler.z };
}

root.innerHTML = `
  <div class="viewport-root">
    <div class="canvas-host" id="canvas-host"></div>

    <header class="topbar">
      <div class="topbar-group">
        <button class="btn" id="btn-rail" aria-label="Toggle controls panel" title="Show or hide the control rail">
          ${ICONS.collapse}
        </button>
        ${createDatumWordmark('Arm Bench')}
      </div>

      <div class="topbar-group">
        <span class="chip" id="ik-chip" title="Inverse kinematics status">
          <span id="ik-icon">${ICONS.ok}</span>
          <span id="ik-word">Reachable</span>
        </span>
        <span class="chip" id="score-chip" title="Pick-and-place challenge score">
          <span id="score-bin">Bin 0/3</span>
          <span class="num" id="score-travel" style="color:var(--muted);">0.0 rad</span>
        </span>
        <button class="btn" id="btn-workspace" aria-pressed="false" title="Toggle reachable workspace point cloud (Web Worker)">
          Workspace
        </button>
        <span class="chip" id="link-chip" title="Transport connection state">
          <span class="chip-dot" id="link-dot" data-state="local"></span>
          <select id="transport-select" aria-label="Select transport" style="font:inherit;background:transparent;color:var(--text);border:none;outline:none;cursor:pointer;">
            <option value="local">Local sim</option>
            <option value="rosbridge">ROS 2 (:9090)</option>
            <option value="hermes">Hermes (:8765)</option>
          </select>
        </span>
        <button class="btn" id="btn-copy-ros" title="Copy current target pose as ROS 2 command">Copy ROS 2</button>
        <button class="btn" id="btn-theme" aria-label="Toggle light and dark theme" title="Switch between warm paper and night drawing">
          ${ICONS.moon}
        </button>
        <button class="btn" id="btn-math" aria-label="Toggle maths drawer" title="Open live kinematics, manipulability, and singularity drawer">
          ${ICONS.math}
          <span>Maths</span>
        </button>
      </div>
    </header>

    <aside class="rail-left" id="rail-left" data-collapsed="false" aria-label="Arm controls">
      <div class="control-row">
        <label class="control-label" for="arm-select">Manipulator</label>
        <select id="arm-select" aria-label="Select arm robot" title="Choose 6-DOF, 4-DOF, 5-DOF articulated arm or X4 SCARA"
          style="font:inherit;background:var(--bg);color:var(--text);border:1px solid var(--border);border-radius:3px;padding:4px 6px;">
          <option value="6dof">Kestrel-6 (6-DOF)</option>
          <option value="4dof">Kestrel-4 (4-DOF)</option>
          <option value="5dof">Kestrel-5 (5-DOF)</option>
          <option value="scara">Gantry-S4 (X4 SCARA)</option>
        </select>
      </div>

      <div class="control-row">
        <div class="control-header">
          <label class="control-label" for="mode-select">Control mode</label>
          <button class="btn" id="btn-gizmo-mode" title="Toggle 3D gizmo between Move and Rotate">Move</button>
        </div>
        <select id="mode-select" aria-label="Select control mode" title="Joint sliders (FK), Target gizmo (IK), or Run (planned path)"
          style="font:inherit;background:var(--bg);color:var(--text);border:1px solid var(--border);border-radius:3px;padding:4px 6px;">
          <option value="target">Target (3D gizmo IK)</option>
          <option value="joint">Joint (FK sliders)</option>
          <option value="run">Run (planned path)</option>
        </select>
      </div>

      <div class="control-row" style="border-top:1px solid var(--border);padding-top:8px;">
        <div class="control-header">
          <span class="control-label">Pick &amp; Place</span>
          <button class="btn" id="btn-reset-blocks" title="Reset blocks and score">${ICONS.reset}</button>
        </div>
        <div style="display:flex;gap:6px;">
          <button class="btn" id="btn-gripper" style="flex:1;justify-content:center;" title="Open or close parallel gripper fingers">Close gripper</button>
          <button class="btn" id="btn-challenge" style="flex:1;justify-content:center;border-color:var(--signal);color:var(--signal);" title="Run autonomous 3-block bin challenge">Auto-Pick 3</button>
        </div>
      </div>

      <div id="run-panel" style="display:none;flex-direction:column;gap:8px;border-top:1px solid var(--border);padding-top:8px;">
        <div class="control-row">
          <label class="control-label" for="path-select">Path type</label>
          <select id="path-select" aria-label="Select path type" title="Joint-space quintic arc vs Cartesian straight line"
            style="font:inherit;background:var(--bg);color:var(--text);border:1px solid var(--border);border-radius:3px;padding:4px 6px;">
            <option value="joint_quintic">Joint-space quintic</option>
            <option value="cartesian_line">Cartesian straight line</option>
          </select>
        </div>
        <div class="control-row">
          <div class="control-header">
            <label class="control-label" for="slider-vel">Max vel</label>
            <span class="num" id="val-vel">2.0 rad/s</span>
          </div>
          <input id="slider-vel" type="range" min="0.5" max="4.0" step="0.1" value="2.0" title="Maximum joint velocity (rad/s)" />
        </div>
        <div class="control-row">
          <div class="control-header">
            <label class="control-label" for="slider-acc">Max acc</label>
            <span class="num" id="val-acc">4.0 rad/s²</span>
          </div>
          <input id="slider-acc" type="range" min="1.0" max="8.0" step="0.2" value="4.0" title="Maximum joint acceleration (rad/s^2)" />
        </div>
        <button class="btn" id="btn-go" style="justify-content:center;border-color:var(--signal);color:var(--signal);" title="Execute planned trajectory to the 3D target">
          ${ICONS.play}
          <span>Go</span>
        </button>
      </div>

      <div id="joint-sliders" style="display:flex;flex-direction:column;gap:8px;border-top:1px solid var(--border);padding-top:8px;"></div>

      <div class="control-row" style="border-top:1px solid var(--border);padding-top:8px;">
        <div class="control-header">
          <span class="control-label">Hermes Agent WebSocket</span>
          <span class="num" id="hermes-status" style="font-size:11px;color:var(--muted);">Disconnected</span>
        </div>
        <div style="display:flex;gap:6px;">
          <input id="hermes-url" type="text" value="ws://localhost:8765" aria-label="Hermes WebSocket URL"
            style="flex:1;min-width:0;font-family:var(--font-mono);font-size:11px;background:var(--bg);color:var(--text);border:1px solid var(--border);border-radius:3px;padding:4px 6px;" />
          <button class="btn" id="btn-hermes-connect" title="Connect or disconnect Hermes Agent WebSocket">Connect</button>
        </div>
      </div>
    </aside>

    <aside class="drawer-right" id="drawer-right" data-open="true" aria-label="Maths drawer">
      <div class="control-header">
        <strong>Kinematics &amp; Jacobians</strong>
        <span class="num" id="manip-val">w = 0.000</span>
      </div>
      <div class="control-header" style="margin-top:4px;">
        <span style="color:var(--muted);">Condition κ</span>
        <span class="num" id="cond-val">1.0</span>
      </div>
      <div id="tool-pose" style="margin-top:8px;padding-top:8px;border-top:1px solid var(--border);"></div>
      <div id="joint-readout" style="margin-top:8px;padding-top:8px;border-top:1px solid var(--border);display:flex;flex-direction:column;gap:6px;"></div>
    </aside>

    <footer class="bottom-strip" aria-label="Arm status strip">
      <span id="status-text">Drag the 3D target gizmo or switch to Joint mode</span>
      <span class="num" id="step-counter">step 0</span>
    </footer>
  </div>
`;

const canvasHost = document.getElementById('canvas-host') as HTMLElement;
const viewport = createViewport(canvasHost, tokens);
viewport.camera.position.set(0.75, 0.55, 0.85);
viewport.controls.target.set(0.15, 0.2, -0.05);
viewport.controls.update();

let armKind: ArmKind = '6dof';
let controlMode: ControlMode = 'target';
let chain = getChain(armKind);
let qCurrent: number[] = [0, 0.25, 0.9, 0.2, 0, 0];

let robot: URDFRobot = loadUrdfFromString(getUrdf(armKind), tokens);
viewport.scene.add(robot);

// Industrial Joint Collar Overlays (RoboForge-style Z/Y/X actuator rings)
const collarGroup = new THREE.Group();
viewport.scene.add(collarGroup);
const collarMeshes: THREE.Mesh[] = [];
function rebuildJointCollars(): void {
  for (const m of collarMeshes) {
    m.geometry.dispose();
    collarGroup.remove(m);
  }
  collarMeshes.length = 0;
  chain.joints.forEach((j, idx) => {
    const r = Math.max(0.018, 0.034 - idx * 0.0025);
    const geo = new THREE.CylinderGeometry(r, r, r * 2.1, 20);
    const mat = new THREE.MeshStandardMaterial({
      color: j.axis.z > 0.5 ? '#D9501E' : '#2F6DB5',
      roughness: 0.4,
      metalness: 0.35,
    });
    const mesh = new THREE.Mesh(geo, mat);
    mesh.castShadow = true;
    collarGroup.add(mesh);
    collarMeshes.push(mesh);
  });
}
rebuildJointCollars();

// Visual bin at (BIN_CENTER_URDF.x, 0, -BIN_CENTER_URDF.y)
const binGroup = new THREE.Group();
const binMat = new THREE.MeshStandardMaterial({ color: tokens.panel, roughness: 0.9 });
const binEdgeMat = new THREE.LineBasicMaterial({ color: tokens.outline, transparent: true, opacity: 0.45 });
for (const [wx, wy, wz, sx, sy, sz] of [
  [0, 0.045, BIN_HALF_Y, BIN_HALF_X * 2, 0.09, 0.02],
  [0, 0.045, -BIN_HALF_Y, BIN_HALF_X * 2, 0.09, 0.02],
  [BIN_HALF_X, 0.045, 0, 0.02, 0.09, BIN_HALF_Y * 2],
  [-BIN_HALF_X, 0.045, 0, 0.02, 0.09, BIN_HALF_Y * 2],
] as const) {
  const geo = new THREE.BoxGeometry(sx, sy, sz);
  const mesh = new THREE.Mesh(geo, binMat);
  mesh.position.set(wx, wy, wz);
  mesh.receiveShadow = true;
  mesh.castShadow = true;
  mesh.add(new THREE.LineSegments(new THREE.EdgesGeometry(geo), binEdgeMat));
  binGroup.add(mesh);
}
binGroup.position.set(BIN_CENTER_URDF.x, 0, -BIN_CENTER_URDF.y);
viewport.scene.add(binGroup);

// Oriented Parallel-Jaw Gripper mounted at tool frame
const gripperGroup = new THREE.Group();
const jawBase = new THREE.Mesh(
  new THREE.BoxGeometry(0.016, 0.022, 0.072),
  new THREE.MeshStandardMaterial({ color: '#343C48', roughness: 0.45, metalness: 0.4 }),
);
jawBase.castShadow = true;
const fingerGeo = new THREE.BoxGeometry(0.036, 0.014, 0.008);
const fingerMat = new THREE.MeshStandardMaterial({ color: tokens.text, roughness: 0.5, metalness: 0.25 });
const leftFingerMesh = new THREE.Mesh(fingerGeo, fingerMat);
const rightFingerMesh = new THREE.Mesh(fingerGeo, fingerMat);
leftFingerMesh.castShadow = true;
rightFingerMesh.castShadow = true;
gripperGroup.add(jawBase, leftFingerMesh, rightFingerMesh);
viewport.scene.add(gripperGroup);

// Rapier Pick & Place World
let pickWorld: PickPlaceWorld | null = null;
const blockMeshes: THREE.Mesh[] = [];
let gripperClosing = false;
let totalJointTravel = 0;

interface AutoStep {
  target: Vec3;
  fingerGap: number;
  closing: boolean;
  steps: number;
}
let autoQueue: AutoStep[] = [];
let autoStepRemaining = 0;

function rebuildPickWorld(seed = 7): void {
  for (const m of blockMeshes) {
    m.geometry.dispose();
    viewport.scene.remove(m);
  }
  blockMeshes.length = 0;
  pickWorld?.dispose();
  pickWorld = new PickPlaceWorld(seed);
  totalJointTravel = 0;
  autoQueue = [];
  autoStepRemaining = 0;

  for (const b of pickWorld.blocks) {
    const geo = new THREE.BoxGeometry(b.halfExtent * 2, b.halfExtent * 2, b.halfExtent * 2);
    const mesh = new THREE.Mesh(geo, new THREE.MeshStandardMaterial({ color: b.color, roughness: 0.75 }));
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    mesh.add(new THREE.LineSegments(new THREE.EdgesGeometry(geo), binEdgeMat));
    viewport.scene.add(mesh);
    blockMeshes.push(mesh);
  }
}

void ensureArmRapier().then(() => {
  rebuildPickWorld(7);
});

// 3D Target Marker & TransformControls gizmo
const targetMarker = new THREE.Mesh(
  new THREE.SphereGeometry(0.016, 16, 16),
  new THREE.MeshBasicMaterial({ color: tokens.signal, wireframe: true }),
);
viewport.scene.add(targetMarker);

const gizmo = new TransformControls(viewport.camera, viewport.renderer.domElement);
gizmo.setSize(0.55);
gizmo.attach(targetMarker);
viewport.scene.add(gizmo.getHelper());
gizmo.addEventListener('dragging-changed', (e) => {
  viewport.controls.enabled = !e.value;
});

const btnGizmoMode = document.getElementById('btn-gizmo-mode') as HTMLButtonElement;
btnGizmoMode.addEventListener('click', () => {
  const next = gizmo.getMode() === 'translate' ? 'rotate' : 'translate';
  gizmo.setMode(next);
  btnGizmoMode.textContent = next === 'translate' ? 'Move' : 'Rotate';
});

function syncTargetMarkerToCurrentFk(): void {
  const fk = forwardKinematics(chain, qCurrent);
  const { pos, quat } = urdfMat4ToThree(fk.toolTransform);
  targetMarker.position.copy(pos);
  targetMarker.quaternion.copy(quat);
}
syncTargetMarkerToCurrentFk();

const traceMat = new THREE.LineBasicMaterial({ color: tokens.signal });
const traceLine = new THREE.Line(new THREE.BufferGeometry(), traceMat);
viewport.scene.add(traceLine);

let workspacePoints: THREE.Points | null = null;
let workspaceVisible = false;
const worker = new Worker(new URL('./workspace.worker.ts', import.meta.url), { type: 'module' });
worker.onmessage = (e: MessageEvent<WorkspaceWorkerResponse>) => {
  if (workspacePoints) {
    workspacePoints.geometry.dispose();
    viewport.scene.remove(workspacePoints);
  }
  const { positions, manipulability } = e.data;
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.BufferAttribute(positions, 3));
  const colors = new Float32Array(positions.length);
  const low = new THREE.Color(tokens.muted);
  const high = new THREE.Color(tokens.signal);
  let maxW = 1e-6;
  for (let i = 0; i < manipulability.length; i++) {
    if ((manipulability[i] ?? 0) > maxW) maxW = manipulability[i] ?? 0;
  }
  for (let i = 0; i < manipulability.length; i++) {
    const t = Math.min(1, (manipulability[i] ?? 0) / maxW);
    const c = low.clone().lerp(high, t);
    colors[i * 3] = c.r;
    colors[i * 3 + 1] = c.g;
    colors[i * 3 + 2] = c.b;
  }
  geo.setAttribute('color', new THREE.BufferAttribute(colors, 3));
  const mat = new THREE.PointsMaterial({ size: 0.012, vertexColors: true, transparent: true, opacity: 0.65 });
  workspacePoints = new THREE.Points(geo, mat);
  workspacePoints.visible = workspaceVisible;
  viewport.scene.add(workspacePoints);
};

const btnWorkspace = document.getElementById('btn-workspace') as HTMLButtonElement;
btnWorkspace.addEventListener('click', () => {
  workspaceVisible = !workspaceVisible;
  btnWorkspace.setAttribute('aria-pressed', String(workspaceVisible));
  btnWorkspace.style.borderColor = workspaceVisible ? 'var(--signal)' : 'var(--border)';
  if (workspaceVisible && !workspacePoints) {
    worker.postMessage({ kind: armKind, samples: 2500 });
  } else if (workspacePoints) {
    workspacePoints.visible = workspaceVisible;
  }
});

let link: RobotLink = new LocalSimLink();
let remoteJoints: JointStateMsg | null = null;
const linkDot = document.getElementById('link-dot') as HTMLElement;
const transportSelect = document.getElementById('transport-select') as HTMLSelectElement;
const hermesUrlInput = document.getElementById('hermes-url') as HTMLInputElement;
const hermesStatusEl = document.getElementById('hermes-status') as HTMLElement;
const btnHermesConnect = document.getElementById('btn-hermes-connect') as HTMLButtonElement;

function bindLink(next: RobotLink): void {
  link.disconnect();
  link = next;
  remoteJoints = null;
  link.onStateChange((state) => {
    linkDot.dataset['state'] = state;
    if (link.kind === 'hermes') {
      hermesStatusEl.textContent = state === 'live' ? 'Live' : state;
      hermesStatusEl.style.color = state === 'live' ? 'var(--signal)' : 'var(--amber)';
      btnHermesConnect.textContent = 'Disconnect';
    } else {
      hermesStatusEl.textContent = 'Disconnected';
      hermesStatusEl.style.color = 'var(--muted)';
      btnHermesConnect.textContent = 'Connect';
    }
  });
  link.onJointStates((msg) => {
    remoteJoints = msg;
  });
  link.connect();
}

transportSelect.addEventListener('change', () => {
  const kind = transportSelect.value as TransportKind;
  if (kind === 'rosbridge') bindLink(new RosbridgeLink({ url: 'ws://localhost:9090' }));
  else if (kind === 'hermes') bindLink(new HermesLink({ url: hermesUrlInput.value.trim() || 'ws://localhost:8765' }));
  else bindLink(new LocalSimLink());
});

btnHermesConnect.addEventListener('click', () => {
  if (link.kind === 'hermes') {
    transportSelect.value = 'local';
    bindLink(new LocalSimLink());
  } else {
    transportSelect.value = 'hermes';
    bindLink(new HermesLink({ url: hermesUrlInput.value.trim() || 'ws://localhost:8765' }));
  }
});

const btnCopyRos = document.getElementById('btn-copy-ros') as HTMLButtonElement;
btnCopyRos.addEventListener('click', () => {
  const { pos } = threePoseToUrdfMat4(targetMarker.position, targetMarker.quaternion);
  const cmd = `ros2 topic pub --once /arm/target_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: 'base_link'}, pose: {position: {x: ${pos.x.toFixed(3)}, y: ${pos.y.toFixed(3)}, z: ${pos.z.toFixed(3)}}, orientation: {w: 1.0}}}"`;
  void navigator.clipboard?.writeText(cmd);
  btnCopyRos.textContent = 'Copied';
  setTimeout(() => {
    btnCopyRos.textContent = 'Copy ROS 2';
  }, 1500);
});

const slidersHost = document.getElementById('joint-sliders') as HTMLElement;
function buildJointSliders(): void {
  slidersHost.innerHTML = '';
  chain.joints.forEach((joint, idx) => {
    const row = document.createElement('div');
    row.className = 'control-row';
    const val = qCurrent[idx] ?? 0;
    row.innerHTML = `
      <div class="control-header">
        <label class="control-label" for="jslider-${joint.name}">${joint.name}</label>
        <span class="num" id="jval-${joint.name}">${radToDeg(val).toFixed(1)}°</span>
      </div>
      <input id="jslider-${joint.name}" type="range" min="${joint.limit.lower}" max="${joint.limit.upper}" step="0.01" value="${val}"
        aria-label="${joint.name}" title="Joint ${joint.name} [${joint.limit.lower.toFixed(2)}, ${joint.limit.upper.toFixed(2)}] rad" />
    `;
    slidersHost.appendChild(row);
    const input = row.querySelector('input') as HTMLInputElement;
    input.addEventListener('input', () => {
      if (controlMode !== 'joint') return;
      qCurrent[idx] = Number(input.value);
      syncTargetMarkerToCurrentFk();
    });
  });
}
buildJointSliders();

const armSelect = document.getElementById('arm-select') as HTMLSelectElement;
const modeSelect = document.getElementById('mode-select') as HTMLSelectElement;
const runPanel = document.getElementById('run-panel') as HTMLElement;
const pathSelect = document.getElementById('path-select') as HTMLSelectElement;
const statusText = document.getElementById('status-text') as HTMLElement;
const btnGripper = document.getElementById('btn-gripper') as HTMLButtonElement;
const btnChallenge = document.getElementById('btn-challenge') as HTMLButtonElement;
const btnResetBlocks = document.getElementById('btn-reset-blocks') as HTMLButtonElement;

let activeTrajectory: PlannedTrajectory | null = null;
let trajectoryStep = 0;

btnGripper.addEventListener('click', () => {
  gripperClosing = !gripperClosing;
  btnGripper.textContent = gripperClosing ? 'Open gripper' : 'Close gripper';
});

btnResetBlocks.addEventListener('click', () => {
  gripperClosing = false;
  btnGripper.textContent = 'Close gripper';
  rebuildPickWorld(Math.floor(Math.random() * 100) + 1);
});

btnChallenge.addEventListener('click', () => {
  if (!pickWorld) return;
  autoQueue = [];
  for (const b of pickWorld.blocks) {
    const bp = b.body.translation();
    const ub: Vec3 = { x: bp.x, y: -bp.z, z: bp.y };
    autoQueue.push(
      { target: { x: ub.x, y: ub.y, z: 0.18 }, fingerGap: 0.036, closing: false, steps: 60 },
      { target: { x: ub.x, y: ub.y, z: ub.z + 0.02 }, fingerGap: 0.036, closing: false, steps: 50 },
      { target: { x: ub.x, y: ub.y, z: ub.z + 0.02 }, fingerGap: 0.018, closing: true, steps: 30 },
      { target: { x: ub.x, y: ub.y, z: 0.22 }, fingerGap: 0.018, closing: true, steps: 50 },
      { target: { x: BIN_CENTER_URDF.x, y: BIN_CENTER_URDF.y, z: 0.22 }, fingerGap: 0.018, closing: true, steps: 70 },
      { target: { x: BIN_CENTER_URDF.x, y: BIN_CENTER_URDF.y, z: 0.12 }, fingerGap: 0.036, closing: false, steps: 45 },
    );
  }
  autoStepRemaining = autoQueue[0]?.steps ?? 0;
  statusText.textContent = 'Running Auto-Pick 3 challenge...';
});

armSelect.addEventListener('change', () => {
  armKind = armSelect.value as ArmKind;
  chain = getChain(armKind);
  qCurrent =
    armKind === 'scara'
      ? [0.3, 0.7, -0.08, 0]
      : chain.joints.map((_, i) => (i === 1 ? 0.25 : i === 2 ? 0.9 : 0));

  viewport.scene.remove(robot);
  robot = loadUrdfFromString(getUrdf(armKind), tokens);
  viewport.scene.add(robot);
  rebuildJointCollars();
  activeTrajectory = null;
  autoQueue = [];
  buildJointSliders();
  syncTargetMarkerToCurrentFk();
  if (workspaceVisible) {
    worker.postMessage({ kind: armKind, samples: 2500 });
  } else if (workspacePoints) {
    workspacePoints.geometry.dispose();
    viewport.scene.remove(workspacePoints);
    workspacePoints = null;
  }
});

modeSelect.addEventListener('change', () => {
  controlMode = modeSelect.value as ControlMode;
  runPanel.style.display = controlMode === 'run' ? 'flex' : 'none';
  gizmo.getHelper().visible = controlMode !== 'joint';
  activeTrajectory = null;
  statusText.textContent =
    controlMode === 'joint'
      ? 'Joint mode: drive individual joints (FK)'
      : controlMode === 'target'
        ? 'Target mode: drag 3D gizmo to drive IK'
        : 'Run mode: move target and press Go';
});

const sliderVel = document.getElementById('slider-vel') as HTMLInputElement;
const sliderAcc = document.getElementById('slider-acc') as HTMLInputElement;
const valVel = document.getElementById('val-vel') as HTMLElement;
const valAcc = document.getElementById('val-acc') as HTMLElement;
sliderVel.addEventListener('input', () => {
  valVel.textContent = `${Number(sliderVel.value).toFixed(1)} rad/s`;
});
sliderAcc.addEventListener('input', () => {
  valAcc.textContent = `${Number(sliderAcc.value).toFixed(1)} rad/s²`;
});

function solveArmIkForTarget(
  pos: Vec3,
  tf: Mat4,
  pitchRad: number,
  rollRad: number,
  yawRad: number,
): { angles: readonly number[]; reachable: boolean } {
  if (armKind === '4dof') return solve4DofArmIk(pos, pitchRad, ARM_DIMS, true);
  if (armKind === '5dof') return solve5DofArmIk(pos, pitchRad, rollRad, ARM_DIMS, true);
  if (armKind === 'scara') return solveScaraIk(pos, yawRad, SCARA_DIMS, true);
  return solveDampedLeastSquares(chain, tf, qCurrent, {
    maxIterations: 20,
    solveOrientation: gizmo.getMode() === 'rotate',
  });
}

const btnGo = document.getElementById('btn-go') as HTMLButtonElement;
btnGo.addEventListener('click', () => {
  const { pos, tf, pitchRad, rollRad, yawRad } = threePoseToUrdfMat4(
    targetMarker.position,
    targetMarker.quaternion,
  );
  const maxVel = Number(sliderVel.value);
  const maxAcc = Number(sliderAcc.value);
  const pathType = pathSelect.value as PathType;

  if (pathType === 'joint_quintic') {
    const ik =
      armKind === '6dof'
        ? solveDampedLeastSquares(chain, tf, qCurrent, { maxIterations: 80, solveOrientation: false })
        : solveArmIkForTarget(pos, tf, pitchRad, rollRad, yawRad);
    activeTrajectory = planJointQuinticPath(chain, qCurrent, ik.angles, maxVel, maxAcc, FIXED_TIMESTEP);
  } else {
    activeTrajectory = planCartesianLinePath(chain, qCurrent, tf, maxVel, maxAcc, FIXED_TIMESTEP, false);
  }
  trajectoryStep = 0;

  const pts = activeTrajectory.toolPoints.map((pt) => new THREE.Vector3(pt.x, pt.z, -pt.y));
  traceLine.geometry.dispose();
  traceLine.geometry = new THREE.BufferGeometry().setFromPoints(pts);
});

const railLeft = document.getElementById('rail-left') as HTMLElement;
const btnRail = document.getElementById('btn-rail') as HTMLButtonElement;
btnRail.addEventListener('click', () => {
  const collapsed = railLeft.dataset['collapsed'] === 'true';
  railLeft.dataset['collapsed'] = String(!collapsed);
  btnRail.innerHTML = collapsed ? ICONS.collapse : ICONS.expand;
});

const drawerRight = document.getElementById('drawer-right') as HTMLElement;
const btnMath = document.getElementById('btn-math') as HTMLButtonElement;
btnMath.addEventListener('click', () => {
  const open = drawerRight.dataset['open'] === 'true';
  drawerRight.dataset['open'] = String(!open);
});

const btnTheme = document.getElementById('btn-theme') as HTMLButtonElement;
btnTheme.addEventListener('click', () => {
  themeMode = themeMode === 'light' ? 'dark' : 'light';
  tokens = applyTheme(themeMode);
  viewport.setTheme(tokens);
  updateRobotOutlines(robot, tokens);
  binMat.color.set(tokens.panel);
  binEdgeMat.color.set(tokens.outline);
  fingerMat.color.set(tokens.text);
  btnTheme.innerHTML = themeMode === 'light' ? ICONS.moon : ICONS.sun;
});

const ikChip = document.getElementById('ik-chip') as HTMLElement;
const ikIcon = document.getElementById('ik-icon') as HTMLElement;
const ikWord = document.getElementById('ik-word') as HTMLElement;
const scoreBin = document.getElementById('score-bin') as HTMLElement;
const scoreTravel = document.getElementById('score-travel') as HTMLElement;
const manipVal = document.getElementById('manip-val') as HTMLElement;
const condVal = document.getElementById('cond-val') as HTMLElement;
const toolPoseHost = document.getElementById('tool-pose') as HTMLElement;
const readoutHost = document.getElementById('joint-readout') as HTMLElement;
const stepCounter = document.getElementById('step-counter') as HTMLElement;

const loop = new FixedTimestepLoop(FIXED_TIMESTEP);
let lastTime = performance.now();

function applyCandidateQ(nextQ: readonly number[]): boolean {
  if (checkTableCollision(chain, nextQ)) {
    return false;
  }
  for (let i = 0; i < qCurrent.length; i++) {
    totalJointTravel += Math.abs((nextQ[i] ?? 0) - (qCurrent[i] ?? 0));
  }
  qCurrent = [...nextQ];
  return true;
}

function tick(now: number): void {
  const frameMs = now - lastTime;
  lastTime = now;

  let reachable = true;
  let tableCollision = false;

  if (link.kind !== 'local' && link.state === 'live' && remoteJoints) {
    qCurrent = chain.joints.map((j, idx) => {
      const i = remoteJoints?.name.indexOf(j.name) ?? -1;
      return i >= 0 ? (remoteJoints?.position[i] ?? 0) : (qCurrent[idx] ?? 0);
    });
  } else {
    loop.advance(frameMs / 1000, (dt) => {
      if (autoQueue.length > 0) {
        const cur = autoQueue[0];
        if (cur) {
          const tf: Mat4 = [
            1, 0, 0, cur.target.x,
            0, 1, 0, cur.target.y,
            0, 0, 1, cur.target.z,
            0, 0, 0, 1,
          ];
          const res = solveDampedLeastSquares(chain, tf, qCurrent, { maxIterations: 20, solveOrientation: false });
          applyCandidateQ(res.angles);
          gripperClosing = cur.closing;
          pickWorld?.setGripperPose(forwardKinematics(chain, qCurrent).toolPosition, cur.fingerGap);
          pickWorld?.updateGrasp(cur.closing);
          autoStepRemaining -= 1;
          if (autoStepRemaining <= 0) {
            autoQueue.shift();
            autoStepRemaining = autoQueue[0]?.steps ?? 0;
            if (autoQueue.length === 0) {
              statusText.textContent = 'Challenge complete';
            }
          }
        }
      } else if (controlMode === 'target') {
        const { pos, tf, pitchRad, rollRad, yawRad } = threePoseToUrdfMat4(
          targetMarker.position,
          targetMarker.quaternion,
        );
        const res = solveArmIkForTarget(pos, tf, pitchRad, rollRad, yawRad);
        reachable = res.reachable;
        if (!applyCandidateQ(res.angles)) tableCollision = true;
      } else if (controlMode === 'run' && activeTrajectory) {
        const wp = activeTrajectory.waypoints[trajectoryStep];
        if (wp) {
          if (!applyCandidateQ(wp)) tableCollision = true;
          trajectoryStep += 1;
        } else {
          activeTrajectory = null;
        }
      }

      if (pickWorld && autoQueue.length === 0) {
        const gap = gripperClosing ? 0.018 : 0.036;
        pickWorld.setGripperPose(forwardKinematics(chain, qCurrent).toolPosition, gap);
        pickWorld.updateGrasp(gripperClosing);
      }
      pickWorld?.step(dt);
    });
  }

  if (pickWorld) {
    pickWorld.blocks.forEach((b, idx) => {
      const mesh = blockMeshes[idx];
      if (!mesh) return;
      const p = b.body.translation();
      const r = b.body.rotation();
      mesh.position.set(p.x, p.y, p.z);
      mesh.quaternion.set(r.x, r.y, r.z, r.w);
    });
    scoreBin.textContent = `Bin ${pickWorld.countBlocksInBin()}/3`;
    scoreTravel.textContent = `${totalJointTravel.toFixed(1)} rad`;
  }

  chain.joints.forEach((j, idx) => {
    const val = qCurrent[idx] ?? 0;
    robot.setJointValue(j.name, val);
    const valEl = document.getElementById(`jval-${j.name}`);
    if (valEl) valEl.textContent = `${radToDeg(val).toFixed(1)}°`;
    const slider = document.getElementById(`jslider-${j.name}`) as HTMLInputElement | null;
    if (slider && controlMode !== 'joint') slider.value = val.toFixed(2);
  });

  const jac = computeJacobian(chain, qCurrent);

  // Align industrial joint collars and oriented parallel-jaw gripper to live FK frames
  jac.fk.frames.forEach((frame, idx) => {
    const mesh = collarMeshes[idx];
    const joint = chain.joints[idx];
    if (!mesh || !joint) return;
    const { pos, quat } = urdfMat4ToThree(frame.transform);
    mesh.position.copy(pos);
    const axisLocal = new THREE.Vector3(joint.axis.x, joint.axis.y, joint.axis.z).normalize();
    const alignQ = new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(0, 1, 0), axisLocal);
    mesh.quaternion.copy(quat).multiply(alignQ);
  });

  const toolPose = urdfMat4ToThree(jac.fk.toolTransform);
  gripperGroup.position.copy(toolPose.pos);
  gripperGroup.quaternion.copy(toolPose.quat);
  const halfGap = pickWorld ? pickWorld.gripperOpen : (gripperClosing ? 0.018 : 0.036);
  leftFingerMesh.position.set(0.018, 0, halfGap + 0.004);
  rightFingerMesh.position.set(0.018, 0, -(halfGap + 0.004));

  const nearSingularity = jac.manipulability < 0.01;
  manipVal.textContent = `w = ${jac.manipulability.toFixed(4)}`;
  condVal.textContent = Number.isFinite(jac.conditionNumber) ? jac.conditionNumber.toFixed(1) : '∞';

  if (tableCollision) {
    ikWord.textContent = 'Table collision stop';
    ikIcon.innerHTML = ICONS.warn;
    ikChip.style.color = 'var(--red)';
    ikChip.style.borderColor = 'var(--red)';
  } else if (!reachable) {
    ikWord.textContent = 'Unreachable';
    ikIcon.innerHTML = ICONS.warn;
    ikChip.style.color = 'var(--red)';
    ikChip.style.borderColor = 'var(--red)';
  } else if (nearSingularity) {
    ikWord.textContent = 'Near singularity';
    ikIcon.innerHTML = ICONS.warn;
    ikChip.style.color = 'var(--amber)';
    ikChip.style.borderColor = 'var(--amber)';
  } else {
    ikWord.textContent = 'Reachable';
    ikIcon.innerHTML = ICONS.ok;
    ikChip.style.color = 'var(--text)';
    ikChip.style.borderColor = 'var(--border)';
  }

  const tp = jac.fk.toolPosition;
  toolPoseHost.innerHTML = `
    <div class="control-header"><span>Tool X</span><span class="num">${tp.x.toFixed(3)} m</span></div>
    <div class="control-header"><span>Tool Y</span><span class="num">${tp.y.toFixed(3)} m</span></div>
    <div class="control-header"><span>Tool Z</span><span class="num">${tp.z.toFixed(3)} m</span></div>
  `;

  readoutHost.innerHTML = chain.joints
    .map((j, idx) => {
      const val = qCurrent[idx] ?? 0;
      const pct = ((val - j.limit.lower) / Math.max(1e-6, j.limit.upper - j.limit.lower)) * 100;
      return `
        <div>
          <div class="control-header"><span>${j.name}</span><span class="num">${radToDeg(val).toFixed(1)}°</span></div>
          <div style="height:3px;background:var(--bg);border:1px solid var(--border);margin-top:2px;">
            <div style="height:100%;width:${Math.min(100, Math.max(0, pct))}%;background:var(--signal);"></div>
          </div>
        </div>
      `;
    })
    .join('');

  stepCounter.textContent = `step ${loop.totalSteps}`;
  viewport.render(frameMs);
  requestAnimationFrame(tick);
}

requestAnimationFrame(tick);
