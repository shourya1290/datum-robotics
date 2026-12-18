import '@datum/scene/src/styles.css';
import * as THREE from 'three';
import {
  DEFAULT_TERRAIN_CONFIG,
  FIXED_TIMESTEP,
  FixedTimestepLoop,
  HEX_GAIT_PRESETS,
  QUAD_GAIT_PRESETS,
  QUAD_TROT_PHASES,
  TRIPOD_PHASES,
  computeSupportStability,
  createHexapodState,
  createHumanoidState,
  createQuadrupedState,
  createTerrainStream,
  pushHumanoid,
  stepHexapod,
  stepHumanoid,
  stepQuadruped,
  updateTerrainStream,
  type HexGaitName,
  type HexLegId,
  type QuadGaitName,
  type QuadLegId,
  type TerrainConfig,
  type TerrainKind,
  type TerrainStreamState,
} from '@datum/gait';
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
import hexapodUrdf from '../../../ros2_ws/src/playground_description/urdf/hexapod.urdf?raw';
import quadrupedUrdf from '../../../ros2_ws/src/playground_description/urdf/quadruped.urdf?raw';
import humanoidUrdf from '../../../ros2_ws/src/playground_description/urdf/humanoid.urdf?raw';
import { GaitClockWidget } from './gait-clock.js';
import { SupportOverlay } from './overlays.js';
import { HumanoidRagdoll, ensureRapier } from './ragdoll.js';
import { TerrainMeshManager } from './terrain-mesh.js';

void ensureRapier();

const favicon = document.createElement('link');
favicon.rel = 'icon';
favicon.href = FAVICON_SVG_DATA_URI;
document.head.appendChild(favicon);

const root = document.getElementById('app');
if (!root) throw new Error('Missing #app mount');

let themeMode: ThemeMode = 'light';
let tokens = applyTheme(themeMode);

type RobotKind = 'hexapod' | 'quadruped' | 'humanoid';
type CameraMode = 'follow' | 'orbit' | 'top' | 'side';

root.innerHTML = `
  <div class="viewport-root">
    <div class="canvas-host" id="canvas-host"></div>

    <header class="topbar">
      <div class="topbar-group">
        <button class="btn" id="btn-rail" aria-label="Toggle controls panel" title="Show or hide the control rail">
          ${ICONS.collapse}
        </button>
        ${createDatumWordmark('Legs Lab')}
      </div>

      <div class="topbar-group">
        <span class="chip" id="stability-chip" title="Support polygon stability margin (cm)">
          <span id="stability-icon">${ICONS.ok}</span>
          <span id="stability-word">Stable</span>
          <span class="num" id="stability-margin">+0.0 cm</span>
        </span>
        <button class="btn" id="btn-push" style="display:none;border-color:var(--signal);color:var(--signal);" title="Apply a lateral impulse to test humanoid ZMP balance and ragdoll fall">
          Push
        </button>
        <button class="btn" id="btn-xray" aria-pressed="false" title="Toggle X-ray skeleton view">X-ray</button>
        <span class="chip" id="link-chip" title="Transport connection state">
          <span class="chip-dot" id="link-dot" data-state="local"></span>
          <select id="transport-select" aria-label="Select transport" style="font:inherit;background:transparent;color:var(--text);border:none;outline:none;cursor:pointer;">
            <option value="local">Local sim</option>
            <option value="rosbridge">ROS 2 (:9090)</option>
            <option value="hermes">Hermes (:8765)</option>
          </select>
          <span id="link-status-label" style="font-size:11px;color:var(--muted);padding-right:4px;">Local</span>
        </span>
        <button class="btn" id="btn-copy-ros" title="Copy current slider values as ready-to-run ROS 2 commands">Copy ROS 2</button>
        <button class="btn" id="btn-theme" aria-label="Toggle light and dark theme" title="Switch between warm paper and night drawing">
          ${ICONS.moon}
        </button>
        <button class="btn" id="btn-math" aria-label="Toggle maths drawer" title="Open live kinematics and limits drawer">
          ${ICONS.math}
          <span>Maths</span>
        </button>
      </div>
    </header>

    <aside class="rail-left" id="rail-left" data-collapsed="false" aria-label="Robot and terrain controls">
      <div class="control-row">
        <div class="control-header">
          <label class="control-label" for="robot-select">Robot</label>
          <div style="display:flex;gap:6px;">
            <button class="btn" id="btn-reset" aria-label="Reset robot position" title="Reset robot to origin">
              ${ICONS.reset}
            </button>
            <button class="btn" id="btn-play" aria-label="Pause or resume walk" title="Pause or resume 120 Hz gait simulation">
              ${ICONS.pause}
            </button>
          </div>
        </div>
        <select id="robot-select" aria-label="Select robot" title="Switch between Hexapod, Quadruped, and Humanoid"
          style="font:inherit;background:var(--bg);color:var(--text);border:1px solid var(--border);border-radius:3px;padding:4px 6px;">
          <option value="hexapod">Hex-18 Strider (6 legs)</option>
          <option value="quadruped">Quad-12 Pacer (4 legs)</option>
          <option value="humanoid">Bip-14 Sway (humanoid)</option>
        </select>
      </div>

      <div class="control-row" id="gait-select-row">
        <label class="control-label" for="gait-select">Gait</label>
        <select id="gait-select" aria-label="Select gait" title="Switch gait preset or drag the gait clock"
          style="font:inherit;background:var(--bg);color:var(--text);border:1px solid var(--border);border-radius:3px;padding:4px 6px;">
        </select>
      </div>

      <div id="gait-sliders" style="display:flex;flex-direction:column;gap:8px;"></div>

      <div class="control-row" style="border-top:1px solid var(--border);padding-top:8px;">
        <label class="control-label" for="terrain-select">Terrain</label>
        <select id="terrain-select" aria-label="Select terrain" title="Select ground profile for ray-cast touchdown"
          style="font:inherit;background:var(--bg);color:var(--text);border:1px solid var(--border);border-radius:3px;padding:4px 6px;">
          <option value="flat">Flat ground</option>
          <option value="stairs">Stairs</option>
          <option value="rocks">Rocks (seeded noise)</option>
          <option value="blocks">Random blocks</option>
          <option value="slope">Slope</option>
          <option value="low_friction">Low-friction patch</option>
        </select>
      </div>

      <div class="control-row">
        <label class="control-label" for="cam-select">Camera</label>
        <select id="cam-select" aria-label="Select camera mode" title="Switch camera view"
          style="font:inherit;background:var(--bg);color:var(--text);border:1px solid var(--border);border-radius:3px;padding:4px 6px;">
          <option value="follow">Follow</option>
          <option value="orbit">Orbit</option>
          <option value="top">Top</option>
          <option value="side">Side</option>
        </select>
      </div>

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

      <div class="control-row" style="border-top:1px solid var(--border);padding-top:8px;">
        <div class="control-header">
          <span class="control-label">Derived period T</span>
          <span class="num" id="period-readout">1.11 s</span>
        </div>
      </div>

      <div id="limit-banner" role="status" style="display:none;padding:8px;border:1px solid var(--amber);border-radius:3px;font-size:12px;color:var(--amber);gap:6px;align-items:flex-start;">
        <span>${ICONS.warn}</span>
        <span id="limit-text"></span>
      </div>
    </aside>

    <aside class="drawer-right" id="drawer-right" data-open="false" aria-label="Maths drawer">
      <div class="control-header">
        <strong>Leg IK &amp; Limits</strong>
        <select id="leg-select" aria-label="Select leg for joint readout" style="font:inherit;background:var(--bg);color:var(--text);border:1px solid var(--border);border-radius:3px;padding:2px 6px;">
          <option value="fl">FL</option>
          <option value="fr">FR</option>
          <option value="rl">RL</option>
          <option value="rr">RR</option>
        </select>
      </div>
      <div id="joint-readout" style="margin-top:10px;display:flex;flex-direction:column;gap:8px;"></div>
    </aside>

    <footer class="bottom-strip" aria-label="Editable gait clock">
      <div id="gait-clock-host"></div>
      <span class="num" id="step-counter" style="min-width:130px;">x 0.00 m · 0</span>
    </footer>
  </div>
`;

const canvasHost = document.getElementById('canvas-host') as HTMLElement;
const viewport = createViewport(canvasHost, tokens);
viewport.camera.position.set(0.95, 0.65, 1.05);
viewport.controls.target.set(0, 0.2, 0);
viewport.controls.update();

const robotRoot = new THREE.Group();
let activeUrdfRobot: URDFRobot = loadUrdfFromString(hexapodUrdf, tokens);
robotRoot.add(activeUrdfRobot);
viewport.scene.add(robotRoot);

const ragdoll = new HumanoidRagdoll();
viewport.scene.add(ragdoll.group);

const supportOverlay = new SupportOverlay(tokens);
viewport.scene.add(supportOverlay.group);

let terrainStream: TerrainStreamState = createTerrainStream(DEFAULT_TERRAIN_CONFIG, 0);
let terrainConfig: TerrainConfig = { ...DEFAULT_TERRAIN_CONFIG, stream: terrainStream };
const terrainMgr = new TerrainMeshManager(tokens);
terrainMgr.sync(terrainStream);
viewport.scene.add(terrainMgr.group);

function getActiveRobotX(): number {
  return activeRobot === 'humanoid' ? humanoidState.cx : activeRobot === 'hexapod' ? hexState.worldX : quadState.worldX;
}

function resetTerrainAtRobot(robotX: number): void {
  const baseCfg: TerrainConfig = {
    kind: terrainConfig.kind,
    seed: terrainConfig.seed,
    stairRise: terrainConfig.stairRise,
    stairRun: terrainConfig.stairRun,
    slopeAngleDeg: terrainConfig.slopeAngleDeg,
    rockHeight: terrainConfig.rockHeight,
  };
  terrainStream = createTerrainStream(baseCfg, robotX);
  terrainConfig = { ...baseCfg, stream: terrainStream };
  terrainMgr.clear();
  terrainMgr.sync(terrainStream);
}

let link: RobotLink = new LocalSimLink();
let remoteJoints: JointStateMsg | null = null;
const linkDot = document.getElementById('link-dot') as HTMLElement;
const linkStatusLabel = document.getElementById('link-status-label') as HTMLElement;
const transportSelect = document.getElementById('transport-select') as HTMLSelectElement;
const hermesUrlInput = document.getElementById('hermes-url') as HTMLInputElement;
const hermesStatusEl = document.getElementById('hermes-status') as HTMLElement;
const btnHermesConnect = document.getElementById('btn-hermes-connect') as HTMLButtonElement;

function formatLinkStatus(kind: TransportKind, state: string): string {
  if (kind === 'local') return 'Local';
  if (state === 'live') return 'Live';
  if (state === 'connecting') return 'Connecting…';
  if (state === 'reconnecting') return 'Offline (local fallback)';
  return state;
}

function bindLink(next: RobotLink): void {
  link.disconnect();
  link = next;
  remoteJoints = null;
  link.onStateChange((state) => {
    linkDot.dataset['state'] = state;
    linkStatusLabel.textContent = formatLinkStatus(link.kind, state);
    linkStatusLabel.style.color = state === 'live' ? 'var(--signal)' : 'var(--muted)';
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
async function copyTextReliable(text: string): Promise<boolean> {
  try {
    if (navigator.clipboard?.writeText) {
      await navigator.clipboard.writeText(text);
      return true;
    }
  } catch {
    // Fallback below for non-secure contexts / restricted iframes
  }
  try {
    const ta = document.createElement('textarea');
    ta.value = text;
    ta.style.position = 'fixed';
    ta.style.opacity = '0';
    document.body.appendChild(ta);
    ta.select();
    const ok = document.execCommand('copy');
    document.body.removeChild(ta);
    return ok;
  } catch {
    return false;
  }
}

btnCopyRos.addEventListener('click', () => {
  const cmds = [
    `ros2 param set /playground_gait gait ${gaitSelect.value}`,
    `ros2 param set /playground_gait step_length ${controlValues.stepLength.toFixed(3)}`,
    `ros2 param set /playground_gait step_height ${controlValues.stepHeight.toFixed(3)}`,
    `ros2 param set /playground_gait duty_factor ${controlValues.dutyFactor.toFixed(2)}`,
    `ros2 param set /playground_gait body_height ${controlValues.bodyHeight.toFixed(3)}`,
    `ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: ${controlValues.speed.toFixed(2)}}, angular: {z: ${((controlValues.turnRateDeg * Math.PI) / 180).toFixed(3)}}}"`,
  ].join('\n');
  void copyTextReliable(cmds).then((ok) => {
    btnCopyRos.textContent = ok ? 'Copied ✓' : 'Copy failed';
    setTimeout(() => {
      btnCopyRos.textContent = 'Copy ROS 2';
    }, 1500);
  });
});

interface SliderSpec {
  id: 'speed' | 'turnRateDeg' | 'stepLength' | 'stepHeight' | 'dutyFactor' | 'bodyHeight';
  label: string;
  unit: string;
  min: number;
  max: number;
  step: number;
  value: number;
  tooltip: string;
}

const sliderSpecs: SliderSpec[] = [
  { id: 'speed', label: 'Speed', unit: 'm/s', min: 0, max: 0.6, step: 0.01, value: 0.18, tooltip: 'Forward body speed in m/s' },
  { id: 'turnRateDeg', label: 'Turn rate', unit: 'deg/s', min: -45, max: 45, step: 1, value: 0, tooltip: 'Yaw turn rate in degrees per second' },
  { id: 'stepLength', label: 'Step length', unit: 'm', min: 0.02, max: 0.3, step: 0.005, value: 0.12, tooltip: 'Foot stroke length along the body in metres' },
  { id: 'stepHeight', label: 'Step height', unit: 'm', min: 0.01, max: 0.14, step: 0.005, value: 0.055, tooltip: 'Apex height of the swing trajectory in metres' },
  { id: 'dutyFactor', label: 'Duty factor', unit: 'ratio', min: 0.25, max: 0.9, step: 0.01, value: 0.5, tooltip: 'Share of the gait cycle each foot spends on the ground' },
  { id: 'bodyHeight', label: 'Body height', unit: 'm', min: 0.1, max: 0.55, step: 0.01, value: 0.14, tooltip: 'Nominal chassis clearance above stance plane in metres' },
];

const controlValues: Record<SliderSpec['id'], number> = {
  speed: 0.18,
  turnRateDeg: 0,
  stepLength: 0.12,
  stepHeight: 0.055,
  dutyFactor: 0.5,
  bodyHeight: 0.14,
};

const slidersHost = document.getElementById('gait-sliders') as HTMLElement;
for (const spec of sliderSpecs) {
  const row = document.createElement('div');
  row.className = 'control-row';
  row.innerHTML = `
    <div class="control-header">
      <label class="control-label" for="slider-${spec.id}" title="${spec.tooltip}">${spec.label}</label>
      <span style="display:inline-flex;align-items:center;gap:4px;">
        <input id="num-${spec.id}" class="num" type="number" min="${spec.min}" max="${spec.max}" step="${spec.step}" value="${spec.value}"
          aria-label="${spec.label} in ${spec.unit}" title="${spec.tooltip}"
          style="width:58px;background:var(--bg);color:var(--text);border:1px solid var(--border);border-radius:3px;padding:1px 4px;font-size:12px;" />
        <span style="color:var(--muted);font-size:11px;width:30px;">${spec.unit}</span>
      </span>
    </div>
    <input id="slider-${spec.id}" type="range" min="${spec.min}" max="${spec.max}" step="${spec.step}" value="${spec.value}"
      aria-label="${spec.label} slider in ${spec.unit}" title="${spec.tooltip}" />
  `;
  slidersHost.appendChild(row);

  const rangeEl = row.querySelector(`#slider-${spec.id}`) as HTMLInputElement;
  const numEl = row.querySelector(`#num-${spec.id}`) as HTMLInputElement;

  rangeEl.addEventListener('input', () => {
    const v = Number(rangeEl.value);
    controlValues[spec.id] = v;
    numEl.value = String(v);
  });
  numEl.addEventListener('change', () => {
    const v = Math.min(spec.max, Math.max(spec.min, Number(numEl.value) || 0));
    controlValues[spec.id] = v;
    rangeEl.value = String(v);
    numEl.value = String(v);
  });
}

function setControlValue(id: SliderSpec['id'], val: number): void {
  controlValues[id] = val;
  const rangeEl = document.getElementById(`slider-${id}`) as HTMLInputElement | null;
  const numEl = document.getElementById(`num-${id}`) as HTMLInputElement | null;
  if (rangeEl) rangeEl.value = val.toFixed(2);
  if (numEl) numEl.value = val.toFixed(2);
}

let activeRobot: RobotKind = 'hexapod';
const hexState = createHexapodState();
const quadState = createQuadrupedState();
let humanoidState = createHumanoidState();
let ragdollSpawned = false;

const hexPhases: Record<HexLegId, number> = { ...TRIPOD_PHASES };
const quadPhases: Record<QuadLegId, number> = { ...QUAD_TROT_PHASES };
const humanoidPhases: Record<string, number> = { l: 0, r: 0.5 };

const robotSelect = document.getElementById('robot-select') as HTMLSelectElement;
const gaitSelectRow = document.getElementById('gait-select-row') as HTMLElement;
const gaitSelect = document.getElementById('gait-select') as HTMLSelectElement;
const legSelect = document.getElementById('leg-select') as HTMLSelectElement;
const btnPush = document.getElementById('btn-push') as HTMLButtonElement;

const gaitClock = new GaitClockWidget(
  document.getElementById('gait-clock-host') as HTMLElement,
  ['fl', 'fr', 'ml', 'mr', 'rl', 'rr'],
  hexPhases,
  () => controlValues.dutyFactor,
  () => {
    gaitSelect.value = 'custom';
  },
);

function populateGaitSelect(): void {
  if (activeRobot === 'hexapod') {
    gaitSelectRow.style.display = 'flex';
    btnPush.style.display = 'none';
    gaitSelect.innerHTML = `
      <option value="tripod">Tripod (duty 0.50)</option>
      <option value="ripple">Ripple (duty 0.67)</option>
      <option value="wave">Wave (duty 0.83)</option>
      <option value="custom">Custom (gait clock)</option>
    `;
    legSelect.innerHTML = `
      <option value="fl">FL</option><option value="ml">ML</option><option value="rl">RL</option>
      <option value="fr">FR</option><option value="mr">MR</option><option value="rr">RR</option>
    `;
  } else if (activeRobot === 'quadruped') {
    gaitSelectRow.style.display = 'flex';
    btnPush.style.display = 'none';
    gaitSelect.innerHTML = `
      <option value="trot">Trot (duty 0.50)</option>
      <option value="walk">Walk (duty 0.75)</option>
      <option value="custom">Custom (gait clock)</option>
    `;
    legSelect.innerHTML = `
      <option value="fl">FL</option><option value="fr">FR</option>
      <option value="rl">RL</option><option value="rr">RR</option>
    `;
  } else {
    gaitSelectRow.style.display = 'none';
    btnPush.style.display = 'inline-flex';
    legSelect.innerHTML = `<option value="l">Left Leg</option><option value="r">Right Leg</option>`;
  }
}
populateGaitSelect();

let xrayEnabled = false;
function applyXray(): void {
  activeUrdfRobot.traverse((obj) => {
    if (obj instanceof THREE.Mesh && obj.material instanceof THREE.MeshStandardMaterial) {
      obj.material.transparent = xrayEnabled;
      obj.material.opacity = xrayEnabled ? 0.22 : 1.0;
      obj.material.depthWrite = !xrayEnabled;
    }
  });
}

function resetAllRobots(): void {
  ragdoll.dispose();
  ragdollSpawned = false;
  robotRoot.visible = true;

  hexState.worldX = 0;
  hexState.worldY = 0;
  hexState.worldZ = controlValues.bodyHeight;
  hexState.worldYaw = 0;
  hexState.bodyPitch = 0;
  hexState.bodyRoll = 0;
  hexState.cyclePhase = 0;

  quadState.worldX = 0;
  quadState.worldY = 0;
  quadState.worldZ = controlValues.bodyHeight;
  quadState.worldYaw = 0;
  quadState.bodyPitch = 0;
  quadState.bodyRoll = 0;
  quadState.cyclePhase = 0;

  humanoidState = createHumanoidState();
  resetTerrainAtRobot(0);
  viewport.controls.target.set(0, controlValues.bodyHeight, 0);
}

robotSelect.addEventListener('change', () => {
  activeRobot = robotSelect.value as RobotKind;
  robotRoot.remove(activeUrdfRobot);
  const urdfXml =
    activeRobot === 'hexapod'
      ? hexapodUrdf
      : activeRobot === 'quadruped'
        ? quadrupedUrdf
        : humanoidUrdf;
  activeUrdfRobot = loadUrdfFromString(urdfXml, tokens);
  robotRoot.add(activeUrdfRobot);
  applyXray();
  populateGaitSelect();

  if (activeRobot === 'hexapod') {
    setControlValue('bodyHeight', 0.14);
    setControlValue('dutyFactor', 0.5);
    setControlValue('speed', 0.18);
    Object.assign(hexPhases, TRIPOD_PHASES);
    gaitClock.rebuild(['fl', 'fr', 'ml', 'mr', 'rl', 'rr'], hexPhases);
  } else if (activeRobot === 'quadruped') {
    setControlValue('bodyHeight', 0.26);
    setControlValue('dutyFactor', 0.5);
    setControlValue('speed', 0.2);
    Object.assign(quadPhases, QUAD_TROT_PHASES);
    gaitClock.rebuild(['fl', 'fr', 'rl', 'rr'], quadPhases);
  } else {
    setControlValue('bodyHeight', 0.52);
    setControlValue('dutyFactor', 0.58);
    setControlValue('speed', 0.28);
    setControlValue('stepLength', 0.2);
    gaitClock.rebuild(['l', 'r'], humanoidPhases);
  }
  resetAllRobots();
});

btnPush.addEventListener('click', () => {
  if (activeRobot === 'humanoid' && !humanoidState.fallen) {
    pushHumanoid(humanoidState, 0, 1.8);
  }
});

gaitSelect.addEventListener('change', () => {
  if (activeRobot === 'hexapod') {
    const choice = gaitSelect.value as HexGaitName;
    if (choice !== 'custom') {
      const preset = HEX_GAIT_PRESETS[choice];
      Object.assign(hexPhases, preset.phases);
      setControlValue('dutyFactor', preset.dutyFactor);
    }
  } else if (activeRobot === 'quadruped') {
    const choice = gaitSelect.value as QuadGaitName;
    if (choice !== 'custom') {
      const preset = QUAD_GAIT_PRESETS[choice];
      Object.assign(quadPhases, preset.phases);
      setControlValue('dutyFactor', preset.dutyFactor);
    }
  }
});

const terrainSelect = document.getElementById('terrain-select') as HTMLSelectElement;
terrainSelect.addEventListener('change', () => {
  terrainConfig = { ...terrainConfig, kind: terrainSelect.value as TerrainKind };
  resetTerrainAtRobot(getActiveRobotX());
});

let cameraMode: CameraMode = 'follow';
const camSelect = document.getElementById('cam-select') as HTMLSelectElement;
camSelect.addEventListener('change', () => {
  cameraMode = camSelect.value as CameraMode;
});

const btnXray = document.getElementById('btn-xray') as HTMLButtonElement;
btnXray.addEventListener('click', () => {
  xrayEnabled = !xrayEnabled;
  btnXray.setAttribute('aria-pressed', String(xrayEnabled));
  btnXray.style.borderColor = xrayEnabled ? 'var(--signal)' : 'var(--border)';
  applyXray();
});

let running = true;
const btnPlay = document.getElementById('btn-play') as HTMLButtonElement;
btnPlay.addEventListener('click', () => {
  running = !running;
  btnPlay.innerHTML = running ? ICONS.pause : ICONS.play;
});

const btnReset = document.getElementById('btn-reset') as HTMLButtonElement;
btnReset.addEventListener('click', resetAllRobots);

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
  updateRobotOutlines(activeUrdfRobot, tokens);
  terrainMgr.setTheme(tokens);
  btnTheme.innerHTML = themeMode === 'light' ? ICONS.moon : ICONS.sun;
});

const periodReadout = document.getElementById('period-readout') as HTMLElement;
const limitBanner = document.getElementById('limit-banner') as HTMLElement;
const limitText = document.getElementById('limit-text') as HTMLElement;
const readoutHost = document.getElementById('joint-readout') as HTMLElement;
const stepCounter = document.getElementById('step-counter') as HTMLElement;
const stabilityChip = document.getElementById('stability-chip') as HTMLElement;
const stabilityIcon = document.getElementById('stability-icon') as HTMLElement;
const stabilityWord = document.getElementById('stability-word') as HTMLElement;
const stabilityMargin = document.getElementById('stability-margin') as HTMLElement;

const loop = new FixedTimestepLoop(FIXED_TIMESTEP);
let lastTime = performance.now();

let lastHexOut = stepHexapod(hexState, {
  speed: controlValues.speed,
  turnRateRad: 0,
  stepLength: controlValues.stepLength,
  stepHeight: controlValues.stepHeight,
  dutyFactor: controlValues.dutyFactor,
  bodyHeight: controlValues.bodyHeight,
  terrain: terrainConfig,
  phaseOffsets: hexPhases,
}, 0);

let lastQuadOut = stepQuadruped(quadState, {
  speed: controlValues.speed,
  turnRateRad: 0,
  stepLength: controlValues.stepLength,
  stepHeight: controlValues.stepHeight,
  dutyFactor: controlValues.dutyFactor,
  bodyHeight: controlValues.bodyHeight,
  terrain: terrainConfig,
  phaseOffsets: quadPhases,
}, 0);

let lastHumOut = stepHumanoid(humanoidState, {
  speed: controlValues.speed,
  turnRateRad: 0,
  stepLength: controlValues.stepLength,
  stepHeight: controlValues.stepHeight,
  terrain: terrainConfig,
}, 0);

function tick(now: number): void {
  const frameMs = now - lastTime;
  lastTime = now;

  const turnRad = (controlValues.turnRateDeg * Math.PI) / 180;
  const prevX = activeRobot === 'humanoid' ? humanoidState.cx : activeRobot === 'hexapod' ? hexState.worldX : quadState.worldX;
  const prevY = activeRobot === 'humanoid' ? humanoidState.cy : activeRobot === 'hexapod' ? hexState.worldY : quadState.worldY;

  if (running) {
    loop.advance(frameMs / 1000, (dt) => {
      if (activeRobot === 'hexapod') {
        lastHexOut = stepHexapod(hexState, {
          speed: controlValues.speed,
          turnRateRad: turnRad,
          stepLength: controlValues.stepLength,
          stepHeight: controlValues.stepHeight,
          dutyFactor: controlValues.dutyFactor,
          bodyHeight: controlValues.bodyHeight,
          terrain: terrainConfig,
          phaseOffsets: hexPhases,
        }, dt);
      } else if (activeRobot === 'quadruped') {
        lastQuadOut = stepQuadruped(quadState, {
          speed: controlValues.speed,
          turnRateRad: turnRad,
          stepLength: controlValues.stepLength,
          stepHeight: controlValues.stepHeight,
          dutyFactor: controlValues.dutyFactor,
          bodyHeight: controlValues.bodyHeight,
          terrain: terrainConfig,
          phaseOffsets: quadPhases,
        }, dt);
      } else if (!humanoidState.fallen) {
        lastHumOut = stepHumanoid(humanoidState, {
          speed: controlValues.speed,
          turnRateRad: turnRad,
          stepLength: controlValues.stepLength,
          stepHeight: controlValues.stepHeight,
          terrain: terrainConfig,
        }, dt);
      } else {
        ragdoll.step(dt);
      }
    });
  }

  const curX = activeRobot === 'humanoid' ? humanoidState.cx : activeRobot === 'hexapod' ? hexState.worldX : quadState.worldX;
  const curY = activeRobot === 'humanoid' ? humanoidState.cy : activeRobot === 'hexapod' ? hexState.worldY : quadState.worldY;
  const curZ = activeRobot === 'humanoid' ? humanoidState.pelvisZ : activeRobot === 'hexapod' ? hexState.worldZ : quadState.worldZ;

  const streamDiff = updateTerrainStream(terrainStream, curX);
  if (streamDiff.added.length > 0 || streamDiff.removedIndices.length > 0) {
    terrainMgr.sync(terrainStream);
  }

  if (link.kind !== 'local' && link.state === 'live' && Math.floor(now / 100) !== Math.floor((now - frameMs) / 100)) {
    link.publishCmdVel({ linearX: controlValues.speed, linearY: 0, angularZ: turnRad });
    link.publishGaitParams({
      gait: gaitSelect.value,
      stepLength: controlValues.stepLength,
      stepHeight: controlValues.stepHeight,
      dutyFactor: controlValues.dutyFactor,
      bodyHeight: controlValues.bodyHeight,
    });
  }

  if (cameraMode === 'follow') {
    viewport.camera.position.x += curX - prevX;
    viewport.camera.position.z -= curY - prevY;
    viewport.controls.target.set(curX, curZ, -curY);
  } else if (cameraMode === 'top') {
    viewport.camera.position.set(curX, curZ + 1.8, -curY + 0.01);
    viewport.controls.target.set(curX, curZ, -curY);
  } else if (cameraMode === 'side') {
    viewport.camera.position.set(curX, curZ + 0.25, -curY + 1.4);
    viewport.controls.target.set(curX, curZ, -curY);
  }

  viewport.setGridCenter(curX, -curY);

  let stability = computeSupportStability([], { x: curX, y: curY });
  if (link.kind !== 'local' && link.state === 'live' && remoteJoints) {
    remoteJoints.name.forEach((name, idx) => {
      activeUrdfRobot.setJointValue(name, remoteJoints?.position[idx] ?? 0);
    });
  } else if (activeRobot === 'humanoid') {
    if (humanoidState.fallen && !ragdollSpawned) {
      ragdollSpawned = true;
      robotRoot.visible = false;
      void ragdoll.spawn(
        new THREE.Vector3(humanoidState.cx, humanoidState.pelvisZ, -humanoidState.cy),
        humanoidState.vx,
        -humanoidState.vy,
        tokens,
      );
    }

    robotRoot.position.set(lastHumOut.pelvisPos.x, lastHumOut.pelvisPos.z, -lastHumOut.pelvisPos.y);
    robotRoot.rotation.set(0, lastHumOut.pelvisYaw, 0, 'YXZ');

    for (const [side, ang] of [['l', lastHumOut.leftLeg], ['r', lastHumOut.rightLeg]] as const) {
      activeUrdfRobot.setJointValue(`${side}_hip_yaw`, ang.hipYaw);
      activeUrdfRobot.setJointValue(`${side}_hip_roll`, ang.hipRoll);
      activeUrdfRobot.setJointValue(`${side}_hip_pitch`, ang.hipPitch);
      activeUrdfRobot.setJointValue(`${side}_knee_pitch`, ang.kneePitch);
      activeUrdfRobot.setJointValue(`${side}_ankle_pitch`, ang.anklePitch);
      activeUrdfRobot.setJointValue(`${side}_ankle_roll`, ang.ankleRoll);
    }
    activeUrdfRobot.setJointValue('l_shoulder_pitch', lastHumOut.leftArmPitch);
    activeUrdfRobot.setJointValue('r_shoulder_pitch', lastHumOut.rightArmPitch);

    stability = lastHumOut.stability;
    gaitClock.render(humanoidState.stepTimer / 0.55);
    periodReadout.textContent = '1.10 s';
    if (humanoidState.fallen) {
      limitBanner.style.display = 'flex';
      limitText.textContent = 'ZMP exceeded support limit (>2 cm for 0.3 s): ragdoll active';
    } else {
      limitBanner.style.display = 'none';
    }
  } else {
    const activeState = activeRobot === 'hexapod' ? hexState : quadState;
    robotRoot.position.set(activeState.worldX, activeState.worldZ, -activeState.worldY);
    robotRoot.rotation.set(activeState.bodyRoll, activeState.worldYaw, activeState.bodyPitch, 'YXZ');

    if (activeRobot === 'hexapod') {
      for (const leg of lastHexOut.legs) {
        activeUrdfRobot.setJointValue(`${leg.id}_coxa_joint`, leg.angles[0]);
        activeUrdfRobot.setJointValue(`${leg.id}_femur_joint`, leg.angles[1]);
        activeUrdfRobot.setJointValue(`${leg.id}_tibia_joint`, leg.angles[2]);
      }
    } else {
      for (const leg of lastQuadOut.legs) {
        activeUrdfRobot.setJointValue(`${leg.id}_abduction_joint`, leg.angles[0]);
        activeUrdfRobot.setJointValue(`${leg.id}_hip_joint`, leg.angles[1]);
        activeUrdfRobot.setJointValue(`${leg.id}_knee_joint`, leg.angles[2]);
      }
    }

    const out = activeRobot === 'hexapod' ? lastHexOut : lastQuadOut;
    const stanceFeet = out.legs.filter((l) => l.inStance).map((l) => ({ x: l.worldFoot.x, y: l.worldFoot.y }));
    stability = computeSupportStability(stanceFeet, { x: activeState.worldX, y: activeState.worldY });
    gaitClock.render(activeState.cyclePhase);
    periodReadout.textContent = Number.isFinite(out.timing.periodSeconds)
      ? `${out.timing.periodSeconds.toFixed(2)} s`
      : 'standing';
    const frictionWarn = out.minFriction < 0.3 ? 'Low-friction patch: reduced grip' : null;
    const warning = out.timing.limitHit ?? (!out.allReachable ? 'Foot target outside leg reach' : frictionWarn);
    if (warning) {
      limitBanner.style.display = 'flex';
      limitText.textContent = warning;
    } else {
      limitBanner.style.display = 'none';
    }
  }

  supportOverlay.update(stability, curZ, tokens);

  const marginCm = stability.marginMetres * 100;
  stabilityMargin.textContent = `${marginCm >= 0 ? '+' : ''}${marginCm.toFixed(1)} cm`;
  if (stability.status === 'unstable') {
    stabilityWord.textContent = 'Unstable';
    stabilityIcon.innerHTML = ICONS.warn;
    stabilityChip.style.color = 'var(--red)';
    stabilityChip.style.borderColor = 'var(--red)';
  } else if (stability.status === 'marginal') {
    stabilityWord.textContent = 'Marginal';
    stabilityIcon.innerHTML = ICONS.warn;
    stabilityChip.style.color = 'var(--amber)';
    stabilityChip.style.borderColor = 'var(--amber)';
  } else {
    stabilityWord.textContent = 'Stable';
    stabilityIcon.innerHTML = ICONS.ok;
    stabilityChip.style.color = 'var(--text)';
    stabilityChip.style.borderColor = 'var(--border)';
  }

  if (link.kind !== 'local' && link.state === 'live' && remoteJoints) {
    remoteJoints.name.forEach((name, idx) => {
      activeUrdfRobot.setJointValue(name, remoteJoints?.position[idx] ?? 0);
    });
  } else if (activeRobot === 'humanoid') {
    const leg = legSelect.value === 'r' ? lastHumOut.rightLeg : lastHumOut.leftLeg;
    readoutHost.innerHTML = Object.entries(leg)
      .map(([k, v]) => `<div class="control-header"><span>${k}</span><span class="num">${(v as number).toFixed(3)} rad</span></div>`)
      .join('');
  } else {
    const out = activeRobot === 'hexapod' ? lastHexOut : lastQuadOut;
    const selectedLeg = out.legs.find((l) => l.id === legSelect.value);
    if (selectedLeg) {
      const names = activeRobot === 'hexapod' ? ['coxa', 'femur', 'tibia'] : ['abduction', 'hip', 'knee'];
      readoutHost.innerHTML =
        `<div class="control-header"><span>State</span><span class="num">${selectedLeg.inStance ? 'STANCE' : 'SWING'}</span></div>` +
        names.map((n, idx) => `<div class="control-header"><span>${n}</span><span class="num">${(selectedLeg.angles[idx] ?? 0).toFixed(3)} rad</span></div>`).join('');
    }
  }

  stepCounter.textContent = `x ${curX.toFixed(2)} m · ${loop.totalSteps}`;
  viewport.render(frameMs);
  requestAnimationFrame(tick);
}

requestAnimationFrame(tick);
