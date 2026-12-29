import * as THREE from 'three';
import { OrbitControls } from './vendor/controls/OrbitControls.js';
import { GLTFLoader } from './vendor/loaders/GLTFLoader.js';
import { RoomEnvironment } from './vendor/environments/RoomEnvironment.js';

// ============================================================================
// GD32H75E_BETA_V3 Hardware Constants (from CHASSIS_3D_MODEL_SPEC.md & URDF)
// Right-handed Three.js coordinate mapping from ROS REP-103:
//   X_three = +Y_ros (Left)
//   Y_three = +Z_ros (Up)
//   Z_three = +X_ros (Forward)
//   rotation.y = +yaw / +steer (CCW from above, matches ROS +wz / +steer)
// ============================================================================
const SPEC = {
  a: 0.205, // Half wheelbase (410 mm / 2)
  b: 0.163, // Half track (326 mm / 2)
  wheelRadius: 0.060, // Ø120 mm
  hipX: 0.142, // Outer hip drum lateral offset
  hipY: 0.174, // Hip axis height at 0 deg
  hipZ: 0.105, // Hip longitudinal offset
  armLen: 0.100, // Hip-to-steer horizontal arm length
  forkDrop: 0.114, // Steer pivot to wheel axle drop
  baseClearanceMm: 82.0, // Ground clearance at hip=0 deg
  hipMinDeg: -30,
  hipMaxDeg: 40,
  steerMinDeg: -90,
  steerMaxDeg: 90,
  maxUltrasonicRange: 3.5,
  safetyBrakeDist: 0.30,
  arenaHalfSize: 6.0,
  robotCollisionRadius: 0.28,
};

const DEG2RAD = Math.PI / 180;
const RAD2DEG = 180 / Math.PI;

const LEG_DEFS = [
  { id: 'FL', label: 'FL 左前', sx: +1, sz: +1, rosX: +SPEC.a, rosY: +SPEC.b },
  { id: 'FR', label: 'FR 右前', sx: -1, sz: +1, rosX: +SPEC.a, rosY: -SPEC.b },
  { id: 'RL', label: 'RL 左后', sx: +1, sz: -1, rosX: -SPEC.a, rosY: +SPEC.b },
  { id: 'RR', label: 'RR 右后', sx: -1, sz: -1, rosX: -SPEC.a, rosY: -SPEC.b },
];

// 7x KS203 Ultrasonic Sensors (positions in Three.js chassis frame at hip=0)
const ULTRASONIC_DEFS = [
  { id: 1, key: 'US1', name: 'US1 左前', installed: false, pos: [+0.076, 0.172, +0.152], yawDeg: +35 },
  { id: 2, key: 'US2', name: 'US2 右前', installed: false, pos: [-0.076, 0.172, +0.152], yawDeg: -35 },
  { id: 3, key: 'US3', name: 'US3 左后', installed: true,  pos: [+0.076, 0.172, -0.152], yawDeg: +145 },
  { id: 4, key: 'US4', name: 'US4 右后', installed: true,  pos: [-0.076, 0.172, -0.152], yawDeg: -145 },
  { id: 5, key: 'US5', name: 'US5 左中', installed: false, pos: [+0.104, 0.172,  0.000], yawDeg: +90 },
  { id: 6, key: 'US6', name: 'US6 右中', installed: false, pos: [-0.104, 0.172,  0.000], yawDeg: -90 },
  { id: 7, key: 'US7', name: 'US7 尾部', installed: true,  pos: [ 0.000, 0.172, -0.175], yawDeg: 180 },
];

const POSTURE_PRESETS = {
  crouch:     { hip: -30, pitch: 0,   roll: 0 },
  neutral:    { hip: 0,   pitch: 0,   roll: 0 },
  stand:      { hip: 35,  pitch: 0,   roll: 0 },
  pitch_fwd:  { hip: 8,   pitch: 14,  roll: 0 },
  pitch_back: { hip: 8,   pitch: -14, roll: 0 },
  roll_left:  { hip: 10,  pitch: 0,   roll: 14 },
};

// ============================================================================
// Application State
// ============================================================================
const state = {
  // World pose (Three.js world: X right-handed, Z forward at heading=0)
  posX: 0,
  posZ: 0,
  heading: 0, // Yaw around +Y (0 faces +Z)
  vx: 0, // ROS forward m/s
  vy: 0, // ROS left m/s
  wz: 0, // ROS CCW rad/s

  // Modes & toggles
  driveMode: 'swerve', // swerve | crab | spin | auto
  camMode: 'follow',   // follow | free | top | side
  arenaType: 'obstacles',
  showTrail: true,
  showBeams: true,
  usFilter: 'all', // all | installed
  safetyBrake: true,
  estop: false,
  manualJoints: false,
  demoFigure8: false,
  demoTime: 0,

  // Speed caps
  maxSpeed: 0.80,
  maxYaw: 1.40,

  // Coupled posture targets (deg)
  hipAllDeg: 0,
  pitchDeg: 0,
  rollDeg: 0,

  // Input sources
  keys: new Set(),
  joyX: 0, // right positive [-1, 1]
  joyY: 0, // forward positive [-1, 1]
  yawSlider: 0, // left positive [-1, 1]

  // Autonomous wander memory
  autoAvoidTimer: 0,
  autoTurnDir: 1,

  // Per-leg actuator states
  legs: {
    FL: { hipDeg: 0, targetHipDeg: 0, steerRad: 0, targetSteerRad: 0, driveRad: 0, driveSpeed: 0 },
    FR: { hipDeg: 0, targetHipDeg: 0, steerRad: 0, targetSteerRad: 0, driveRad: 0, driveSpeed: 0 },
    RL: { hipDeg: 0, targetHipDeg: 0, steerRad: 0, targetSteerRad: 0, driveRad: 0, driveSpeed: 0 },
    RR: { hipDeg: 0, targetHipDeg: 0, steerRad: 0, targetSteerRad: 0, driveRad: 0, driveSpeed: 0 },
  },

  // Ultrasonic readings (meters)
  usDistances: ULTRASONIC_DEFS.map(() => SPEC.maxUltrasonicRange),
};

// ============================================================================
// Three.js Scene Setup
// ============================================================================
const canvas = document.getElementById('sim-canvas');
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, powerPreference: 'high-performance' });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.setSize(window.innerWidth, window.innerHeight);
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.04;

const scene = new THREE.Scene();
scene.background = new THREE.Color(0xe6ecf2);
scene.fog = new THREE.Fog(0xe6ecf2, 11, 28);

// Studio IBL Environment Map for realistic clearcoat shells & brushed aluminum reflections
const pmremGenerator = new THREE.PMREMGenerator(renderer);
const studioEnv = pmremGenerator.fromScene(new RoomEnvironment(), 0.04).texture;
scene.environment = studioEnv;
scene.environmentIntensity = 0.82;

const camera = new THREE.PerspectiveCamera(44, window.innerWidth / window.innerHeight, 0.04, 60);
camera.position.set(0.95, 0.72, 1.08);

const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.dampingFactor = 0.08;
controls.maxPolarAngle = Math.PI * 0.485;
controls.minDistance = 0.36;
controls.maxDistance = 12;
controls.target.set(0, 0.15, 0);

// Studio 3-point lighting (balanced with RoomEnvironment IBL)
const hemiLight = new THREE.HemisphereLight(0xf8fafc, 0x94a3b8, 0.55);
scene.add(hemiLight);

const dirLight = new THREE.DirectionalLight(0xfffcf7, 1.35);
dirLight.position.set(4.2, 7.5, 5.0);
dirLight.castShadow = true;
dirLight.shadow.mapSize.set(2048, 2048);
dirLight.shadow.camera.near = 1;
dirLight.shadow.camera.far = 24;
const dCam = 7.5;
dirLight.shadow.camera.left = -dCam;
dirLight.shadow.camera.right = dCam;
dirLight.shadow.camera.top = dCam;
dirLight.shadow.camera.bottom = -dCam;
dirLight.shadow.bias = -0.0004;
dirLight.shadow.normalBias = 0.015;
scene.add(dirLight);

const rimLight = new THREE.DirectionalLight(0xdbeafe, 0.50);
rimLight.position.set(-4.5, 3.2, -4.2);
scene.add(rimLight);

// Procedural meter-scale studio floor texture
function createFloorTexture() {
  const size = 512;
  const c = document.createElement('canvas');
  c.width = size;
  c.height = size;
  const ctx = c.getContext('2d');

  ctx.fillStyle = '#edf1f5';
  ctx.fillRect(0, 0, size, size);

  // Sub-grid (0.25 m)
  ctx.strokeStyle = 'rgba(15, 23, 42, 0.045)';
  ctx.lineWidth = 1;
  const step = size / 4;
  for (let i = 1; i < 4; i++) {
    ctx.beginPath();
    ctx.moveTo(i * step, 0);
    ctx.lineTo(i * step, size);
    ctx.moveTo(0, i * step);
    ctx.lineTo(size, i * step);
    ctx.stroke();
  }

  // Main 1m tile border
  ctx.strokeStyle = 'rgba(15, 23, 42, 0.12)';
  ctx.lineWidth = 2;
  ctx.strokeRect(0, 0, size, size);

  // Subtle corner cross mark
  ctx.strokeStyle = 'rgba(15, 118, 110, 0.28)';
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(0, 12); ctx.lineTo(0, 0); ctx.lineTo(12, 0);
  ctx.stroke();

  const tex = new THREE.CanvasTexture(c);
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(24, 24);
  tex.anisotropy = 8;
  return tex;
}

const floorMesh = new THREE.Mesh(
  new THREE.PlaneGeometry(24, 24),
  new THREE.MeshStandardMaterial({
    map: createFloorTexture(),
    roughness: 0.88,
    metalness: 0.04,
  })
);
floorMesh.rotation.x = -Math.PI / 2;
floorMesh.receiveShadow = true;
scene.add(floorMesh);

// Origin reference triad (subtle)
const originRing = new THREE.Mesh(
  new THREE.RingGeometry(0.32, 0.34, 48),
  new THREE.MeshBasicMaterial({ color: 0x0f766e, transparent: true, opacity: 0.25, side: THREE.DoubleSide })
);
originRing.rotation.x = -Math.PI / 2;
originRing.position.y = 0.002;
scene.add(originRing);

// ============================================================================
// Arena Obstacles & Walls
// ============================================================================
const arenaGroup = new THREE.Group();
scene.add(arenaGroup);
let obstacleMeshes = [];
let obstacleColliders = []; // { type: 'box'|'cyl', x, z, hx, hz, r }

function clearArena() {
  while (arenaGroup.children.length > 0) {
    const child = arenaGroup.children.pop();
    if (child.geometry) child.geometry.dispose();
    if (child.material) {
      if (Array.isArray(child.material)) child.material.forEach((m) => m.dispose());
      else child.material.dispose();
    }
  }
  obstacleMeshes = [];
  obstacleColliders = [];
}

function addBoxObstacle(x, z, w, h, d, color = 0xcbd5e1) {
  const mesh = new THREE.Mesh(
    new THREE.BoxGeometry(w, h, d),
    new THREE.MeshStandardMaterial({ color, roughness: 0.65, metalness: 0.08 })
  );
  mesh.position.set(x, h / 2, z);
  mesh.castShadow = true;
  mesh.receiveShadow = true;
  arenaGroup.add(mesh);
  obstacleMeshes.push(mesh);
  obstacleColliders.push({ type: 'box', x, z, hx: w / 2, hz: d / 2 });
}

function addCylinderObstacle(x, z, r, h, color = 0xe2955d) {
  const mesh = new THREE.Mesh(
    new THREE.CylinderGeometry(r, r, h, 28),
    new THREE.MeshStandardMaterial({ color, roughness: 0.52, metalness: 0.12 })
  );
  mesh.position.set(x, h / 2, z);
  mesh.castShadow = true;
  mesh.receiveShadow = true;
  arenaGroup.add(mesh);
  obstacleMeshes.push(mesh);
  obstacleColliders.push({ type: 'cyl', x, z, r });
}

function buildArena(type) {
  clearArena();
  state.arenaType = type;

  // Perimeter low curbs (12m x 12m arena)
  const S = SPEC.arenaHalfSize;
  const wallH = 0.34;
  const wallT = 0.14;
  const wallColor = 0xb8c4d0;
  addBoxObstacle(0, S + wallT / 2, S * 2 + wallT * 2, wallH, wallT, wallColor);
  addBoxObstacle(0, -S - wallT / 2, S * 2 + wallT * 2, wallH, wallT, wallColor);
  addBoxObstacle(S + wallT / 2, 0, wallT, wallH, S * 2, wallColor);
  addBoxObstacle(-S - wallT / 2, 0, wallT, wallH, S * 2, wallColor);

  if (type === 'obstacles') {
    // Mixed robotics lab obstacles around the center
    addBoxObstacle(1.85, 1.95, 0.72, 0.44, 0.56, 0x94a3b8);
    addBoxObstacle(-1.65, 1.45, 0.90, 0.50, 0.42, 0x7c90a0);
    addCylinderObstacle(0.05, 2.55, 0.24, 0.62, 0xd97742);
    addCylinderObstacle(-1.85, -1.15, 0.28, 0.56, 0x2f7d86);
    addBoxObstacle(1.75, -1.35, 0.62, 0.48, 1.05, 0x94a3b8);
    addBoxObstacle(0.0, -2.15, 1.35, 0.42, 0.34, 0x64748b);
    addCylinderObstacle(2.9, 0.45, 0.22, 0.55, 0xd97742);
    addCylinderObstacle(-2.9, 2.55, 0.30, 0.58, 0x475569);
    addBoxObstacle(2.75, 2.85, 0.85, 0.45, 0.85, 0x8da0b2);
  } else if (type === 'corridor') {
    // Narrow S-corridor to showcase crab-walk & tight swerve maneuvering
    addBoxObstacle(0.75, 1.65, 0.20, 0.46, 2.4, 0x7c90a0);
    addBoxObstacle(-0.75, 1.65, 0.20, 0.46, 2.4, 0x7c90a0);
    addBoxObstacle(1.65, 3.35, 2.0, 0.46, 0.20, 0x94a3b8);
    addBoxObstacle(-0.25, 3.95, 2.2, 0.46, 0.20, 0x94a3b8);
    addBoxObstacle(0.75, -1.75, 0.20, 0.46, 2.2, 0x7c90a0);
    addBoxObstacle(-0.75, -1.75, 0.20, 0.46, 2.2, 0x7c90a0);
    addCylinderObstacle(0.0, 3.15, 0.18, 0.52, 0xd97742);
  }
}

buildArena('obstacles');

// ============================================================================
// Ground Trajectory Ribbon
// ============================================================================
const MAX_TRAIL_PTS = 1200;
const trailPositions = new Float32Array(MAX_TRAIL_PTS * 3);
const trailGeo = new THREE.BufferGeometry();
trailGeo.setAttribute('position', new THREE.BufferAttribute(trailPositions, 3));
trailGeo.setDrawRange(0, 0);
const trailLine = new THREE.Line(
  trailGeo,
  new THREE.LineBasicMaterial({ color: 0x0f766e, transparent: true, opacity: 0.78 })
);
trailLine.frustumCulled = false;
scene.add(trailLine);

let trailCount = 0;
let lastTrailX = 0;
let lastTrailZ = 0;

function resetTrail() {
  trailCount = 0;
  trailGeo.setDrawRange(0, 0);
  lastTrailX = state.posX;
  lastTrailZ = state.posZ;
}

function appendTrailPoint(x, z) {
  const dx = x - lastTrailX;
  const dz = z - lastTrailZ;
  if (dx * dx + dz * dz < 0.0009) return; // >= 3 cm spacing
  lastTrailX = x;
  lastTrailZ = z;

  if (trailCount >= MAX_TRAIL_PTS) {
    trailPositions.copyWithin(0, 3);
    trailCount = MAX_TRAIL_PTS - 1;
  }
  const idx = trailCount * 3;
  trailPositions[idx] = x;
  trailPositions[idx + 1] = 0.008;
  trailPositions[idx + 2] = z;
  trailCount += 1;
  trailGeo.attributes.position.needsUpdate = true;
  trailGeo.setDrawRange(0, trailCount);
}

// ============================================================================
// 12-DOF Robot Kinematic Rig (Built from the 47 GLB named parts)
// ============================================================================
const robotRoot = new THREE.Group(); // World X, Z & Yaw
scene.add(robotRoot);

const bodyPivot = new THREE.Group(); // Body height, Pitch, Roll
robotRoot.add(bodyPivot);

const legRig = {}; // { FL: { hipPivot, levelPivot, steerPivot, wheelPivot, def }, ... }
const usVisuals = []; // { def, originGroup, coneMesh, rayLine, hitDot }
let modelLoaded = false;
let estopMaterial = null;
let chestAccentMaterial = null;
let contactShadowMesh = null;

function reparentAtPivot(mesh, targetGroup, pivotPos) {
  mesh.position.set(-pivotPos.x, -pivotPos.y, -pivotPos.z);
  targetGroup.add(mesh);
}

// ============================================================================
// Procedural PBR Surface Textures & Materials (Zero external image files)
// ============================================================================
function generateBoxUVs(geometry, scale = 8.0) {
  const pos = geometry.attributes.position;
  const nrm = geometry.attributes.normal;
  if (!pos || !nrm) return;
  const uvs = new Float32Array(pos.count * 2);
  for (let i = 0; i < pos.count; i++) {
    const x = pos.getX(i);
    const y = pos.getY(i);
    const z = pos.getZ(i);
    const ax = Math.abs(nrm.getX(i));
    const ay = Math.abs(nrm.getY(i));
    const az = Math.abs(nrm.getZ(i));
    if (ay >= ax && ay >= az) {
      uvs[i * 2] = x * scale;
      uvs[i * 2 + 1] = z * scale;
    } else if (ax >= ay && ax >= az) {
      uvs[i * 2] = z * scale;
      uvs[i * 2 + 1] = y * scale;
    } else {
      uvs[i * 2] = x * scale;
      uvs[i * 2 + 1] = y * scale;
    }
  }
  geometry.setAttribute('uv', new THREE.BufferAttribute(uvs, 2));
}

function createBrushedMetalTexture() {
  const w = 256;
  const h = 256;
  const c = document.createElement('canvas');
  c.width = w;
  c.height = h;
  const ctx = c.getContext('2d');
  ctx.fillStyle = '#c8c8c8';
  ctx.fillRect(0, 0, w, h);

  // Horizontal brushed hairlines
  for (let y = 0; y < h; y++) {
    const base = 175 + Math.floor(Math.sin(y * 1.7) * 14 + ((y * 37) % 29));
    ctx.fillStyle = `rgb(${base},${base},${base})`;
    ctx.fillRect(0, y, w, 1);
  }
  for (let i = 0; i < 420; i++) {
    const y = (i * 53) % h;
    const x = (i * 97) % w;
    const len = 30 + ((i * 23) % 90);
    const v = i % 2 === 0 ? 225 : 155;
    ctx.fillStyle = `rgba(${v},${v},${v},0.35)`;
    ctx.fillRect(x, y, len, 1);
  }
  const tex = new THREE.CanvasTexture(c);
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(2, 2);
  tex.anisotropy = 4;
  return tex;
}

function createMicroGrainTexture(baseVal = 128, spread = 24) {
  const size = 256;
  const c = document.createElement('canvas');
  c.width = size;
  c.height = size;
  const ctx = c.getContext('2d');
  const img = ctx.createImageData(size, size);
  const d = img.data;
  let seed = 1337;
  const rand = () => {
    seed = (seed * 16807) % 2147483647;
    return (seed - 1) / 2147483646;
  };
  for (let i = 0; i < d.length; i += 4) {
    const v = Math.max(0, Math.min(255, Math.round(baseVal + (rand() - 0.5) * spread)));
    d[i] = v;
    d[i + 1] = v;
    d[i + 2] = v;
    d[i + 3] = 255;
  }
  ctx.putImageData(img, 0, 0);
  const tex = new THREE.CanvasTexture(c);
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(3, 3);
  return tex;
}

function createTireTextures() {
  // u = around tire circumference (wraps 24x), v = across profile (0=left bead, 0.5=crown, 1=right bead)
  const w = 512;
  const h = 512;

  const albedoC = document.createElement('canvas');
  albedoC.width = w;
  albedoC.height = h;
  const aCtx = albedoC.getContext('2d');

  const bumpC = document.createElement('canvas');
  bumpC.width = w;
  bumpC.height = h;
  const bCtx = bumpC.getContext('2d');

  // Base vulcanized dark charcoal rubber
  aCtx.fillStyle = '#1b1d21';
  aCtx.fillRect(0, 0, w, h);
  bCtx.fillStyle = '#505050';
  bCtx.fillRect(0, 0, w, h);

  // Subtle rubber micro-stipple
  let seed = 9182;
  const rand = () => {
    seed = (seed * 16807) % 2147483647;
    return (seed - 1) / 2147483646;
  };
  for (let i = 0; i < 6500; i++) {
    const x = rand() * w;
    const y = rand() * h;
    const v = 22 + Math.floor(rand() * 16);
    aCtx.fillStyle = `rgb(${v},${v + 1},${v + 3})`;
    aCtx.fillRect(x, y, 2, 2);
    const bv = 72 + Math.floor(rand() * 24);
    bCtx.fillStyle = `rgb(${bv},${bv},${bv})`;
    bCtx.fillRect(x, y, 2, 2);
  }

  // Tread band region in v: [0.20, 0.80]
  const treadTop = h * 0.21;
  const treadBot = h * 0.79;
  const midY = h * 0.5;

  // Raised directional chevron tread blocks (6 repeats per tile -> 24 lugs around wheel when repeat.x = 4)
  const reps = 6;
  const stepX = w / reps;
  for (let i = -1; i <= reps; i++) {
    const bx = i * stepX;

    // Left chevron block
    const drawBlock = (yStart, yEnd, skew) => {
      aCtx.fillStyle = '#26292f';
      bCtx.fillStyle = '#dcdcdc';
      [aCtx, bCtx].forEach((ctx) => {
        ctx.beginPath();
        ctx.moveTo(bx + 8, yStart);
        ctx.lineTo(bx + stepX * 0.68, yStart);
        ctx.lineTo(bx + stepX * 0.68 + skew, yEnd);
        ctx.lineTo(bx + 8 + skew, yEnd);
        ctx.closePath();
        ctx.fill();
      });

      // Thin sipes inside each block for realism
      bCtx.strokeStyle = '#606060';
      bCtx.lineWidth = 2.5;
      bCtx.beginPath();
      bCtx.moveTo(bx + stepX * 0.36, yStart + 6);
      bCtx.lineTo(bx + stepX * 0.36 + skew * 0.85, yEnd - 6);
      bCtx.stroke();
    };

    drawBlock(treadTop + 4, midY - 12, 26);
    drawBlock(midY + 12, treadBot - 4, -26);
  }

  // Central circumferential drainage channel (dark recessed groove)
  aCtx.fillStyle = '#121417';
  aCtx.fillRect(0, midY - 10, w, 20);
  bCtx.fillStyle = '#181818';
  bCtx.fillRect(0, midY - 10, w, 20);

  // Sidewall decorative molded ribs (v near 0.14 and 0.86)
  [h * 0.13, h * 0.16, h * 0.84, h * 0.87].forEach((yy) => {
    aCtx.fillStyle = '#23262c';
    aCtx.fillRect(0, yy, w, 4);
    bCtx.fillStyle = '#989898';
    bCtx.fillRect(0, yy, w, 4);
  });

  const albedoTex = new THREE.CanvasTexture(albedoC);
  albedoTex.colorSpace = THREE.SRGBColorSpace;
  albedoTex.wrapS = THREE.RepeatWrapping;
  albedoTex.wrapT = THREE.ClampToEdgeWrapping;
  albedoTex.repeat.set(4, 1);
  albedoTex.anisotropy = 8;

  const bumpTex = new THREE.CanvasTexture(bumpC);
  bumpTex.wrapS = THREE.RepeatWrapping;
  bumpTex.wrapT = THREE.ClampToEdgeWrapping;
  bumpTex.repeat.set(4, 1);
  bumpTex.anisotropy = 8;

  return { albedoTex, bumpTex };
}

function createContactShadowTexture() {
  const size = 256;
  const c = document.createElement('canvas');
  c.width = size;
  c.height = size;
  const ctx = c.getContext('2d');
  const grad = ctx.createRadialGradient(size / 2, size / 2, size * 0.08, size / 2, size / 2, size * 0.48);
  grad.addColorStop(0, 'rgba(15, 23, 42, 0.42)');
  grad.addColorStop(0.55, 'rgba(15, 23, 42, 0.20)');
  grad.addColorStop(1, 'rgba(15, 23, 42, 0.0)');
  ctx.fillStyle = grad;
  ctx.fillRect(0, 0, size, size);
  const tex = new THREE.CanvasTexture(c);
  return tex;
}

function createSurfaceMaterials() {
  const brushedTex = createBrushedMetalTexture();
  const fineGrainTex = createMicroGrainTexture(128, 30);
  const shellGrainTex = createMicroGrainTexture(128, 12);
  const tireTex = createTireTextures();

  return {
    // Automotive pearl-white ABS shell with soft satin clearcoat
    shell_white: new THREE.MeshPhysicalMaterial({
      color: 0xf4f6f9,
      roughness: 0.28,
      metalness: 0.04,
      clearcoat: 0.85,
      clearcoatRoughness: 0.14,
      bumpMap: shellGrainTex,
      bumpScale: 0.00025,
    }),
    // Deep industrial teal lower hull with semi-gloss clearcoat
    shell_teal: new THREE.MeshPhysicalMaterial({
      color: 0x2a5766,
      roughness: 0.34,
      metalness: 0.10,
      clearcoat: 0.68,
      clearcoatRoughness: 0.20,
      bumpMap: shellGrainTex,
      bumpScale: 0.0003,
    }),
    // Plum-purple rear hood with glossy automotive clearcoat
    shell_purple: new THREE.MeshPhysicalMaterial({
      color: 0x673666,
      roughness: 0.30,
      metalness: 0.08,
      clearcoat: 0.78,
      clearcoatRoughness: 0.16,
      bumpMap: shellGrainTex,
      bumpScale: 0.00025,
    }),
    // Brushed natural CNC anodized aluminum
    metal_silver: new THREE.MeshStandardMaterial({
      color: 0xc9cfd6,
      metalness: 0.84,
      roughness: 0.30,
      roughnessMap: brushedTex,
      bumpMap: brushedTex,
      bumpScale: 0.0007,
    }),
    // Bead-blasted dark anodized aluminum (forks, hip drums)
    metal_dark: new THREE.MeshStandardMaterial({
      color: 0x2d3239,
      metalness: 0.76,
      roughness: 0.38,
      bumpMap: fineGrainTex,
      bumpScale: 0.0006,
    }),
    // Gunmetal titanium-grey anodized aluminum (swingarms, steer housings)
    actuator_grey: new THREE.MeshStandardMaterial({
      color: 0x4b535e,
      metalness: 0.78,
      roughness: 0.34,
      bumpMap: fineGrainTex,
      bumpScale: 0.00055,
    }),
    // Matte molded rubber tire with directional tread bump
    rubber_tire: new THREE.MeshStandardMaterial({
      map: tireTex.albedoTex,
      bumpMap: tireTex.bumpTex,
      bumpScale: 0.0028,
      roughness: 0.88,
      metalness: 0.04,
    }),
    // Solid tread lug rubber matching tire compound
    rubber_lug: new THREE.MeshStandardMaterial({
      color: 0x22252b,
      roughness: 0.86,
      metalness: 0.05,
      bumpMap: fineGrainTex,
      bumpScale: 0.0009,
    }),
    // Dark rubber gasket trim
    rubber_trim: new THREE.MeshStandardMaterial({
      color: 0x1b1e23,
      roughness: 0.82,
      metalness: 0.05,
    }),
    // Polished 304 stainless steel fastener bolts
    stainless_bolt: new THREE.MeshStandardMaterial({
      color: 0xe6ebf0,
      metalness: 0.94,
      roughness: 0.18,
    }),
    // Deep recessed anodized hub rotor dish
    hub_dish_dark: new THREE.MeshStandardMaterial({
      color: 0x232830,
      metalness: 0.80,
      roughness: 0.34,
      bumpMap: fineGrainTex,
      bumpScale: 0.0004,
    }),
    // Glossy optical depth-camera glass lens
    optical_glass: new THREE.MeshPhysicalMaterial({
      color: 0x0a1320,
      roughness: 0.06,
      metalness: 0.12,
      clearcoat: 1.0,
      clearcoatRoughness: 0.04,
      reflectivity: 1.0,
    }),
    // E-stop red mushroom cap
    estop_red: new THREE.MeshPhysicalMaterial({
      color: 0xd92626,
      roughness: 0.26,
      metalness: 0.02,
      clearcoat: 0.75,
      clearcoatRoughness: 0.18,
    }),
    // KS203 Ultrasonic sensor metallic mesh face
    sensor_green: new THREE.MeshStandardMaterial({
      color: 0x1f8f47,
      roughness: 0.42,
      metalness: 0.25,
      bumpMap: fineGrainTex,
      bumpScale: 0.0008,
    }),
    // Chest heartbeat LED accent bay (warm RGB(255, 70, 0) from spec)
    chest_accent: new THREE.MeshStandardMaterial({
      color: 0xd64015,
      emissive: new THREE.Color(0xff4600),
      emissiveIntensity: 0.55,
      roughness: 0.32,
      metalness: 0.08,
    }),
  };
}

// ============================================================================
// High-Detail Procedural Hub-Motor Wheel Assembly (Ø120 mm × 54 mm, 6-Bolt CNC)
// ============================================================================
function createSharedWheelGeometries() {
  const R = SPEC.wheelRadius; // 0.060 m
  const halfW = 0.027;        // 54 mm / 2
  const rBead = 0.0395;       // Inner bead seating onto Ø80 mm CNC rim

  // 1) Smooth crowned balloon tire profile (revolved around Y, then rotated to X axle)
  const profPts = [];
  const steps = 28;
  for (let i = 0; i <= steps; i++) {
    const t = i / steps; // 0 -> 1 across width [-halfW, +halfW]
    const s = (t - 0.5) * 2.0; // -1 -> +1
    const absS = Math.abs(s);

    let y = s * halfW;
    let r;
    if (absS <= 0.72) {
      // Gently crowned wide contact tread patch
      const u = absS / 0.72;
      r = R - 0.0022 * Math.pow(u, 2.4);
    } else {
      // Rounded rubber sidewall curving smoothly down to rim bead
      const u = (absS - 0.72) / 0.28;
      const angle = u * (Math.PI * 0.5);
      r = rBead + (R - 0.0022 - rBead) * Math.cos(angle);
      y = Math.sign(s) * (halfW * 0.72 + halfW * 0.28 * Math.sin(angle));
    }
    profPts.push(new THREE.Vector2(r, y));
  }
  const tireGeo = new THREE.LatheGeometry(profPts, 64);
  tireGeo.rotateZ(Math.PI / 2); // Align wheel axis along +X

  // 2) Single 3D molded chevron tread lug (instanced / placed around crown)
  const lugGeo = new THREE.BoxGeometry(0.0155, 0.0022, 0.0056);

  // 3) Outer CNC chamfered brushed rim lip ring (both faces)
  const rimOuterGeo = new THREE.CylinderGeometry(0.0405, 0.0405, 0.055, 48, 1, true);
  rimOuterGeo.rotateZ(Math.PI / 2);

  // Stepped rim lip torus on each side
  const rimLipGeo = new THREE.TorusGeometry(0.0375, 0.0030, 14, 48);
  rimLipGeo.rotateY(Math.PI / 2);

  // 4) Recessed dark anodized hub motor dish
  const dishGeo = new THREE.CylinderGeometry(0.0365, 0.0365, 0.049, 48);
  dishGeo.rotateZ(Math.PI / 2);

  // 5) Central brushed aluminum axle boss cap
  const centerBossGeo = new THREE.CylinderGeometry(0.0145, 0.0165, 0.0565, 36);
  centerBossGeo.rotateZ(Math.PI / 2);

  // Dark inner hex axle bore
  const axleBoreGeo = new THREE.CylinderGeometry(0.0065, 0.0065, 0.0575, 6);
  axleBoreGeo.rotateZ(Math.PI / 2);

  // 6) M4 Stainless socket-head bolt (head + dark hex recess)
  const boltGeo = new THREE.CylinderGeometry(0.0026, 0.0026, 0.0028, 12);
  boltGeo.rotateZ(Math.PI / 2);

  // 7) Radial hub cooling spoke rib
  const spokeGeo = new THREE.BoxGeometry(0.0026, 0.018, 0.0032);

  return { tireGeo, lugGeo, rimOuterGeo, rimLipGeo, dishGeo, centerBossGeo, axleBoreGeo, boltGeo, spokeGeo };
}

function buildDetailedWheelGroup(geos, mats) {
  const group = new THREE.Group();

  // Tire carcass with tread bump + albedo texture
  const tireMesh = new THREE.Mesh(geos.tireGeo, mats.rubber_tire);
  tireMesh.castShadow = true;
  tireMesh.receiveShadow = true;
  group.add(tireMesh);

  // 24 staggered physical 3D chevron tread lugs around the tire crown
  const lugCount = 24;
  const rLug = SPEC.wheelRadius - 0.0005;
  for (let i = 0; i < lugCount; i++) {
    const theta = (i / lugCount) * Math.PI * 2;
    for (const side of [-1, 1]) {
      const a = theta + (side > 0 ? 0.0 : Math.PI / lugCount);
      const lug = new THREE.Mesh(geos.lugGeo, mats.rubber_lug);
      const ly = Math.cos(a) * rLug;
      const lz = Math.sin(a) * rLug;
      lug.position.set(side * 0.0098, ly, lz);
      // Orient lug tangent to tire circumference and angled in chevron V
      lug.rotation.set(a, 0, 0);
      lug.rotateY(side * 0.34);
      lug.castShadow = false;
      lug.receiveShadow = true;
      group.add(lug);
    }
  }

  // CNC Hub Motor Core & Rim
  const dish = new THREE.Mesh(geos.dishGeo, mats.hub_dish_dark);
  dish.castShadow = true;
  dish.receiveShadow = true;
  group.add(dish);

  const rimBand = new THREE.Mesh(geos.rimOuterGeo, mats.metal_silver);
  group.add(rimBand);

  const centerBoss = new THREE.Mesh(geos.centerBossGeo, mats.metal_silver);
  centerBoss.castShadow = true;
  group.add(centerBoss);

  const axleBore = new THREE.Mesh(geos.axleBoreGeo, mats.hub_dish_dark);
  group.add(axleBore);

  // Side rim lips, radial milled spokes, and 6 stainless socket bolts on both faces
  for (const side of [-1, 1]) {
    const lip = new THREE.Mesh(geos.rimLipGeo, mats.metal_silver);
    lip.position.x = side * 0.0255;
    group.add(lip);

    // 6 radial CNC spokes + 6 stainless bolts on Ø52 mm bolt circle
    for (let k = 0; k < 6; k++) {
      const ang = (k / 6) * Math.PI * 2;
      const spoke = new THREE.Mesh(geos.spokeGeo, mats.actuator_grey);
      spoke.position.set(side * 0.0252, Math.cos(ang) * 0.025, Math.sin(ang) * 0.025);
      spoke.rotation.x = ang;
      group.add(spoke);

      const bolt = new THREE.Mesh(geos.boltGeo, mats.stainless_bolt);
      bolt.position.set(side * 0.0268, Math.cos(ang + Math.PI / 6) * 0.0245, Math.sin(ang + Math.PI / 6) * 0.0245);
      group.add(bolt);
    }
  }

  return group;
}

// ============================================================================
// Fine Industrial & Mechanical Accents (Optical Nose Lens, Bolts, Seam Trim)
// ============================================================================
function addChassisFineDetails(mats) {
  // 1) Front Nose Optical Sensor Lens (recessed sapphire glass dome + anodized lens ring)
  const noseGroup = new THREE.Group();
  noseGroup.position.set(0, 0.196, 0.170);
  noseGroup.rotation.x = -18 * DEG2RAD;

  // Dark recessed optical housing plate sitting cleanly flush on front cylinder face (z = +0.007 m)
  const backPlateGeo = new THREE.CylinderGeometry(0.0315, 0.0315, 0.0012, 48);
  backPlateGeo.rotateX(Math.PI / 2);
  const backPlate = new THREE.Mesh(backPlateGeo, mats.hub_dish_dark);
  backPlate.position.z = 0.0077;
  noseGroup.add(backPlate);

  const lensRing = new THREE.Mesh(new THREE.TorusGeometry(0.0315, 0.0024, 14, 48), mats.metal_dark);
  lensRing.position.z = 0.0086;
  noseGroup.add(lensRing);

  const glassDome = new THREE.Mesh(new THREE.SphereGeometry(0.0292, 36, 20, 0, Math.PI * 2, 0, Math.PI * 0.5), mats.optical_glass);
  glassDome.rotation.x = Math.PI / 2;
  glassDome.scale.set(1, 0.22, 1);
  glassDome.position.z = 0.0083;
  noseGroup.add(glassDome);

  // Subtle metallic camera pupil ring seated cleanly on the convex glass dome
  const innerOptic = new THREE.Mesh(new THREE.TorusGeometry(0.0115, 0.0009, 10, 32), mats.actuator_grey);
  innerOptic.position.z = 0.0145;
  noseGroup.add(innerOptic);

  bodyPivot.add(noseGroup);

  // 2) Subtle dark rubber waist seam trim along hull parting line (y = 0.162 m)
  const seamPts = [];
  const segs = 72;
  for (let i = 0; i <= segs; i++) {
    const a = (i / segs) * Math.PI * 2;
    const ca = Math.cos(a);
    const sa = Math.sin(a);
    const sgnC = Math.sign(ca);
    const sgnS = Math.sign(sa);
    // Match superellipsoid n2=0.72 contour at body equator (rx=0.178, ry=0.106)
    const z = sgnC * Math.pow(Math.abs(ca), 0.72) * 0.1785;
    const x = sgnS * Math.pow(Math.abs(sa), 0.72) * 0.1065;
    seamPts.push(new THREE.Vector3(x, 0.162, z));
  }
  const seamCurve = new THREE.CatmullRomCurve3(seamPts, true);
  const seamGeo = new THREE.TubeGeometry(seamCurve, 96, 0.0022, 8, true);
  const seamMesh = new THREE.Mesh(seamGeo, mats.rubber_trim);
  bodyPivot.add(seamMesh);

  // 3) Hip Harmonic-Drive Cover Bolts & Center Ring (FL, FR, RL, RR)
  const hipBoltGeo = new THREE.CylinderGeometry(0.0024, 0.0024, 0.0024, 10);
  hipBoltGeo.rotateZ(Math.PI / 2);
  const hipRingGeo = new THREE.TorusGeometry(0.022, 0.0022, 12, 36);
  hipRingGeo.rotateY(Math.PI / 2);
  const hipCapGeo = new THREE.CylinderGeometry(0.014, 0.014, 0.003, 28);
  hipCapGeo.rotateZ(Math.PI / 2);

  for (const def of LEG_DEFS) {
    const hx = def.sx * 0.1482;
    const hy = SPEC.hipY;
    const hz = def.sz * SPEC.hipZ;

    const ring = new THREE.Mesh(hipRingGeo, mats.metal_dark);
    ring.position.set(hx, hy, hz);
    bodyPivot.add(ring);

    const cap = new THREE.Mesh(hipCapGeo, mats.actuator_grey);
    cap.position.set(hx, hy, hz);
    bodyPivot.add(cap);

    for (let k = 0; k < 6; k++) {
      const ang = (k / 6) * Math.PI * 2;
      const b = new THREE.Mesh(hipBoltGeo, mats.stainless_bolt);
      b.position.set(hx + def.sx * 0.0005, hy + Math.cos(ang) * 0.036, hz + Math.sin(ang) * 0.036);
      bodyPivot.add(b);
    }
  }

  // 4) Steer Actuator Top Cap Ring & 4 Stainless Fasteners (attached to each leg's levelPivot)
  const stRingGeo = new THREE.TorusGeometry(0.0265, 0.0018, 12, 36);
  stRingGeo.rotateX(Math.PI / 2);
  const stCapGeo = new THREE.CylinderGeometry(0.011, 0.011, 0.0024, 24);
  const stBoltGeo = new THREE.CylinderGeometry(0.0020, 0.0020, 0.0022, 10);

  for (const def of LEG_DEFS) {
    const lp = legRig[def.id].levelPivot;
    const topY = 0.0305;

    const topRing = new THREE.Mesh(stRingGeo, mats.metal_silver);
    topRing.position.set(0, topY, 0);
    lp.add(topRing);

    const centerDisc = new THREE.Mesh(stCapGeo, mats.metal_dark);
    centerDisc.position.set(0, topY + 0.0004, 0);
    lp.add(centerDisc);

    for (let k = 0; k < 4; k++) {
      const ang = (k / 4) * Math.PI * 2 + Math.PI / 4;
      const b = new THREE.Mesh(stBoltGeo, mats.stainless_bolt);
      b.position.set(Math.cos(ang) * 0.020, topY + 0.0006, Math.sin(ang) * 0.020);
      lp.add(b);
    }
  }

  // 5) Soft Radial Contact Shadow (AO) under the chassis on ground plane
  contactShadowMesh = new THREE.Mesh(
    new THREE.PlaneGeometry(0.76, 0.82),
    new THREE.MeshBasicMaterial({
      map: createContactShadowTexture(),
      transparent: true,
      opacity: 0.85,
      depthWrite: false,
    })
  );
  contactShadowMesh.rotation.x = -Math.PI / 2;
  contactShadowMesh.position.y = 0.003;
  robotRoot.add(contactShadowMesh);
}

function createUltrasonicVisuals() {
  for (const def of ULTRASONIC_DEFS) {
    const originGroup = new THREE.Group();
    originGroup.position.set(def.pos[0], def.pos[1], def.pos[2]);
    originGroup.rotation.y = def.yawDeg * DEG2RAD;
    bodyPivot.add(originGroup);

    // Translucent 50-deg beam cone oriented along +Z (local sensor forward)
    const coneLen = 1.0;
    const coneRadius = Math.tan(22 * DEG2RAD) * coneLen;
    const coneGeo = new THREE.ConeGeometry(coneRadius, coneLen, 20, 1, true);
    // Point apex at origin (0,0,0), open mouth at +Z = +1.0
    coneGeo.rotateX(-Math.PI / 2);
    coneGeo.translate(0, 0, coneLen / 2);

    const coneMat = new THREE.MeshBasicMaterial({
      color: def.installed ? 0x16a34a : 0x0284c7,
      transparent: true,
      opacity: def.installed ? 0.14 : 0.09,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    const coneMesh = new THREE.Mesh(coneGeo, coneMat);
    originGroup.add(coneMesh);

    // Center axis line
    const lineGeo = new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(0, 0, 0),
      new THREE.Vector3(0, 0, 1),
    ]);
    const lineMat = new THREE.LineBasicMaterial({
      color: def.installed ? 0x16a34a : 0x0284c7,
      transparent: true,
      opacity: 0.65,
    });
    const rayLine = new THREE.Line(lineGeo, lineMat);
    originGroup.add(rayLine);

    // Hit point marker
    const hitDot = new THREE.Mesh(
      new THREE.SphereGeometry(0.022, 12, 12),
      new THREE.MeshBasicMaterial({ color: 0xdc2626 })
    );
    hitDot.visible = false;
    originGroup.add(hitDot);

    usVisuals.push({ def, originGroup, coneMesh, coneMat, rayLine, lineMat, hitDot });
  }
}

function loadChassisModel() {
  const loader = new GLTFLoader();
  const loadingOverlay = document.getElementById('loading-overlay');
  const loadingDetail = document.getElementById('loading-detail');

  loader.load(
    './assets/beta_chassis_basic.glb',
    (gltf) => {
      const mats = createSurfaceMaterials();
      estopMaterial = mats.estop_red;
      chestAccentMaterial = mats.chest_accent;

      const partMap = new Map();
      gltf.scene.traverse((obj) => {
        if (obj.isMesh) {
          // Generate clean box-projected UVs for brushed/anodized/clearcoat surface micro-textures
          if (!obj.geometry.attributes.uv) {
            generateBoxUVs(obj.geometry, 7.5);
          }
          // Replace basic glTF material with high-realism studio PBR material
          const matName = obj.material && obj.material.name;
          if (matName && mats[matName]) {
            obj.material = mats[matName];
          }
          obj.castShadow = true;
          obj.receiveShadow = true;
          partMap.set(obj.name, obj);
        }
      });

      const assigned = new Set();
      const wheelGeos = createSharedWheelGeometries();

      // Build 12-DOF kinematic tree for each leg
      for (const def of LEG_DEFS) {
        const hipPos = new THREE.Vector3(def.sx * SPEC.hipX, SPEC.hipY, def.sz * SPEC.hipZ);
        const steerPos = new THREE.Vector3(def.sx * SPEC.b, SPEC.hipY, def.sz * SPEC.a);
        const wheelPos = new THREE.Vector3(def.sx * SPEC.b, SPEC.wheelRadius, def.sz * SPEC.a);

        // 1. Hip pivot attached to bodyPivot
        const hipPivot = new THREE.Group();
        hipPivot.position.copy(hipPos);
        bodyPivot.add(hipPivot);

        // 2. Parallel-leveling pivot at steer joint (keeps steer axis vertical across -30..+40 deg)
        const levelPivot = new THREE.Group();
        levelPivot.position.copy(steerPos).sub(hipPos);
        hipPivot.add(levelPivot);

        // 3. Steer pivot (±90 deg around vertical Y)
        const steerPivot = new THREE.Group();
        levelPivot.add(steerPivot);

        // 4. Wheel drive pivot (continuous around X)
        const wheelPivot = new THREE.Group();
        wheelPivot.position.copy(wheelPos).sub(steerPos);
        steerPivot.add(wheelPivot);

        // Attach parts to their proper kinematic link
        const attach = (name, group, pivotWorld) => {
          const m = partMap.get(name);
          if (m) {
            reparentAtPivot(m, group, pivotWorld);
            assigned.add(name);
          }
        };

        // Fixed to body: hip_actuator, hip_cover
        attach(`hip_actuator_${def.id}`, bodyPivot, new THREE.Vector3(0, 0, 0));
        attach(`hip_cover_${def.id}`, bodyPivot, new THREE.Vector3(0, 0, 0));

        // Moves with hip swingarm: leg_arm
        attach(`leg_arm_${def.id}`, hipPivot, hipPos);

        // Moves with leveled steer housing: steer_actuator
        attach(`steer_actuator_${def.id}`, levelPivot, steerPos);

        // Rotates with steer servo: wheel_fork, wheel_fender
        attach(`wheel_fork_${def.id}`, steerPivot, steerPos);
        attach(`wheel_fender_${def.id}`, steerPivot, steerPos);

        // Upgrade drive wheels with high-detail 3D treaded tire + 6-bolt CNC hub motor assembly
        assigned.add(`wheel_tire_${def.id}`);
        assigned.add(`wheel_hub_${def.id}`);
        const detailedWheel = buildDetailedWheelGroup(wheelGeos, mats);
        wheelPivot.add(detailedWheel);

        legRig[def.id] = { hipPivot, levelPivot, steerPivot, wheelPivot, def };
      }

      // Attach all remaining parts (body shells, neck, estop, 7x ultrasonic housings) to bodyPivot
      for (const [name, mesh] of partMap.entries()) {
        if (!assigned.has(name)) {
          bodyPivot.add(mesh);
        }
      }

      addChassisFineDetails(mats);
      createUltrasonicVisuals();
      modelLoaded = true;
      updateKinematicsVisuals();
      loadingOverlay.classList.add('hidden');
    },
    (xhr) => {
      if (xhr.total > 0) {
        const pct = Math.round((xhr.loaded / xhr.total) * 100);
        loadingDetail.textContent = `下载模型资源 ${pct}% (${(xhr.loaded / 1024).toFixed(0)} KB)`;
      }
    },
    (err) => {
      console.error('Failed to load GLB:', err);
      loadingDetail.textContent = '模型加载失败，请刷新页面重试。';
    }
  );
}

// ============================================================================
// 4-Wheel Swerve Inverse Kinematics (±90° Firmware-Matching Steer Wrap)
// ============================================================================
function computeSwerveTargets(vx, vy, wz) {
  const speedSq = vx * vx + vy * vy + wz * wz;
  if (speedSq < 1e-5) {
    for (const def of LEG_DEFS) {
      state.legs[def.id].driveSpeed = 0;
    }
    return;
  }

  for (const def of LEG_DEFS) {
    const leg = state.legs[def.id];
    const vix = vx - wz * def.rosY;
    const viy = vy + wz * def.rosX;
    let spd = Math.hypot(vix, viy);
    if (spd < 1e-4) {
      leg.driveSpeed = 0;
      continue;
    }
    let ang = Math.atan2(viy, vix); // [-PI, PI]
    // Wrap into [-90°, +90°] by reversing wheel drive direction
    if (ang > Math.PI / 2) {
      ang -= Math.PI;
      spd = -spd;
    } else if (ang < -Math.PI / 2) {
      ang += Math.PI;
      spd = -spd;
    }
    leg.targetSteerRad = THREE.MathUtils.clamp(ang, SPEC.steerMinDeg * DEG2RAD, SPEC.steerMaxDeg * DEG2RAD);
    leg.driveSpeed = spd;
  }
}

// ============================================================================
// Apply Coupled Posture Targets & Ground-Flush Body Leveling
// ============================================================================
function updateCoupledHipTargets() {
  if (state.manualJoints) return;
  const h = state.hipAllDeg;
  const p = state.pitchDeg; // Positive -> nose down (front lower hip, rear higher hip)
  const r = state.rollDeg;  // Positive -> roll left (left lower hip, right higher hip)

  state.legs.FL.targetHipDeg = THREE.MathUtils.clamp(h - p * 0.8 - r * 0.8, SPEC.hipMinDeg, SPEC.hipMaxDeg);
  state.legs.FR.targetHipDeg = THREE.MathUtils.clamp(h - p * 0.8 + r * 0.8, SPEC.hipMinDeg, SPEC.hipMaxDeg);
  state.legs.RL.targetHipDeg = THREE.MathUtils.clamp(h + p * 0.8 - r * 0.8, SPEC.hipMinDeg, SPEC.hipMaxDeg);
  state.legs.RR.targetHipDeg = THREE.MathUtils.clamp(h + p * 0.8 + r * 0.8, SPEC.hipMinDeg, SPEC.hipMaxDeg);
}

const _tmpVec = new THREE.Vector3();

function updateKinematicsVisuals() {
  if (!modelLoaded) return;

  // Apply hip, parallel-leveling, steer, and wheel spin to each leg
  for (const def of LEG_DEFS) {
    const leg = state.legs[def.id];
    const rig = legRig[def.id];
    const hipRad = leg.hipDeg * DEG2RAD;

    // Front legs (+sz): +hip pitches arm down (+X); Rear legs (-sz): -hip pitches arm down (-X)
    rig.hipPivot.rotation.x = def.sz * hipRad;
    // Counter-rotate steer housing so steer axis remains vertical relative to body
    rig.levelPivot.rotation.x = -def.sz * hipRad;
    // Steer yaw (+CCW around +Y)
    rig.steerPivot.rotation.y = leg.steerRad;
    // Drive spin (+X rolls forward along +Z)
    rig.wheelPivot.rotation.x = leg.driveRad;
  }

  // Compute natural body pitch & roll from the 4 leg vertical extensions
  const dFL = SPEC.armLen * Math.sin(state.legs.FL.hipDeg * DEG2RAD);
  const dFR = SPEC.armLen * Math.sin(state.legs.FR.hipDeg * DEG2RAD);
  const dRL = SPEC.armLen * Math.sin(state.legs.RL.hipDeg * DEG2RAD);
  const dRR = SPEC.armLen * Math.sin(state.legs.RR.hipDeg * DEG2RAD);

  const dFront = 0.5 * (dFL + dFR);
  const dRear  = 0.5 * (dRL + dRR);
  const dLeft  = 0.5 * (dFL + dRL);
  const dRight = 0.5 * (dFR + dRR);

  bodyPivot.rotation.x = Math.atan2(dRear - dFront, 2 * SPEC.a);
  bodyPivot.rotation.z = Math.atan2(dLeft - dRight, 2 * SPEC.b);
  bodyPivot.position.y = 0;

  // Compute lowest wheel contact point in world space so all tires rest flush on Y = 0
  robotRoot.position.set(state.posX, 0, state.posZ);
  robotRoot.rotation.y = state.heading;
  robotRoot.updateMatrixWorld(true);

  let minContactY = Infinity;
  for (const def of LEG_DEFS) {
    const rig = legRig[def.id];
    _tmpVec.set(0, 0, 0);
    rig.wheelPivot.localToWorld(_tmpVec);
    const contactY = _tmpVec.y - SPEC.wheelRadius;
    if (contactY < minContactY) minContactY = contactY;
  }

  if (Number.isFinite(minContactY)) {
    bodyPivot.position.y = -minContactY;
    robotRoot.updateMatrixWorld(true);
  }

  if (contactShadowMesh) {
    // Ground clearance ranges roughly from -0.05m (crouched) to +0.065m (standing)
    const hNorm = THREE.MathUtils.clamp((bodyPivot.position.y + 0.05) / 0.115, 0, 1);
    contactShadowMesh.material.opacity = THREE.MathUtils.lerp(0.95, 0.48, hNorm);
    const s = THREE.MathUtils.lerp(0.92, 1.15, hNorm);
    contactShadowMesh.scale.set(s, s, 1);
  }
}

// ============================================================================
// 7-Channel KS203 Ultrasonic Raycasting
// ============================================================================
const raycaster = new THREE.Raycaster();
const _usOrigin = new THREE.Vector3();
const _usDir = new THREE.Vector3();
const _usQuat = new THREE.Quaternion();
const _fanAngles = [-18 * DEG2RAD, 0, 18 * DEG2RAD];
const _localDir = new THREE.Vector3();

function updateUltrasonicSensors() {
  if (!modelLoaded) return;

  let minActiveDist = Infinity;
  let closestLabel = '';

  for (let i = 0; i < usVisuals.length; i++) {
    const vis = usVisuals[i];
    const def = vis.def;
    const isEnabled = state.usFilter === 'all' || def.installed;

    vis.originGroup.getWorldPosition(_usOrigin);
    vis.originGroup.getWorldQuaternion(_usQuat);

    let bestDist = SPEC.maxUltrasonicRange;
    let hit = false;

    for (const a of _fanAngles) {
      _localDir.set(Math.sin(a), 0, Math.cos(a)).normalize();
      _usDir.copy(_localDir).applyQuaternion(_usQuat).normalize();
      raycaster.set(_usOrigin, _usDir);
      raycaster.near = 0.03;
      raycaster.far = SPEC.maxUltrasonicRange;
      const hits = raycaster.intersectObjects(obstacleMeshes, false);
      if (hits.length > 0 && hits[0].distance < bestDist) {
        bestDist = hits[0].distance;
        hit = true;
      }
    }

    state.usDistances[i] = bestDist;

    if (isEnabled && bestDist < minActiveDist) {
      minActiveDist = bestDist;
      closestLabel = def.name;
    }

    // Update 3D cone / ray visuals
    vis.originGroup.visible = state.showBeams && isEnabled;
    if (vis.originGroup.visible) {
      const len = Math.max(0.08, bestDist);
      vis.coneMesh.scale.set(len, len, len);
      vis.rayLine.scale.set(1, 1, len);
      vis.hitDot.visible = hit;
      if (hit) vis.hitDot.position.set(0, 0, len);

      let col = def.installed ? 0x16a34a : 0x0284c7;
      if (bestDist < 0.40) col = 0xdc2626;
      else if (bestDist < 0.90) col = 0xd97706;
      vis.coneMat.color.setHex(col);
      vis.lineMat.color.setHex(col);
    }
  }

  // Update alert banner
  const alertBanner = document.getElementById('alert-banner');
  const alertText = document.getElementById('alert-text');
  if (state.estop) {
    alertBanner.hidden = false;
    alertText.textContent = '急停开关已触发 (E-STOP) · 按 Space 或点击右侧按钮解除';
  } else if (minActiveDist < SPEC.safetyBrakeDist) {
    alertBanner.hidden = false;
    alertText.textContent = `近距障碍告警：${closestLabel} ${(minActiveDist * 100).toFixed(0)} cm`;
  } else {
    alertBanner.hidden = true;
  }
}

// ============================================================================
// Obstacle Collision Resolution (Keep robot from clipping through walls/boxes)
// ============================================================================
function resolveCollisions(nx, nz) {
  let x = THREE.MathUtils.clamp(nx, -SPEC.arenaHalfSize + SPEC.robotCollisionRadius, SPEC.arenaHalfSize - SPEC.robotCollisionRadius);
  let z = THREE.MathUtils.clamp(nz, -SPEC.arenaHalfSize + SPEC.robotCollisionRadius, SPEC.arenaHalfSize - SPEC.robotCollisionRadius);
  const r = SPEC.robotCollisionRadius;

  for (const col of obstacleColliders) {
    if (col.type === 'box') {
      const cx = THREE.MathUtils.clamp(x, col.x - col.hx, col.x + col.hx);
      const cz = THREE.MathUtils.clamp(z, col.z - col.hz, col.z + col.hz);
      const dx = x - cx;
      const dz = z - cz;
      const distSq = dx * dx + dz * dz;
      if (distSq < r * r) {
        if (distSq > 1e-8) {
          const dist = Math.sqrt(distSq);
          const push = r - dist;
          x += (dx / dist) * push;
          z += (dz / dist) * push;
        } else {
          z -= r;
        }
      }
    } else if (col.type === 'cyl') {
      const dx = x - col.x;
      const dz = z - col.z;
      const minD = r + col.r;
      const distSq = dx * dx + dz * dz;
      if (distSq < minD * minD && distSq > 1e-8) {
        const dist = Math.sqrt(distSq);
        const push = minD - dist;
        x += (dx / dist) * push;
        z += (dz / dist) * push;
      }
    }
  }
  return { x, z };
}

// ============================================================================
// Command Computation (Keyboard + Joystick + Mode + Auto Obstacle Avoidance)
// ============================================================================
function computeVelocityCommand(dt) {
  if (state.estop || state.manualJoints) {
    return { vx: 0, vy: 0, wz: 0 };
  }

  // Figure-8 demo path
  if (state.demoFigure8) {
    state.demoTime += dt * 0.65;
    const t = state.demoTime;
    const vx = 0.55;
    const wz = Math.sin(t) * 0.85;
    const vy = Math.cos(t * 2) * 0.12;
    return { vx, vy, wz };
  }

  // Autonomous KS203 obstacle avoidance cruise
  if (state.driveMode === 'auto') {
    const dFL = state.usDistances[0];
    const dFR = state.usDistances[1];
    const dL  = state.usDistances[4];
    const dR  = state.usDistances[5];
    const frontMin = Math.min(dFL, dFR);

    if (frontMin < 0.78) {
      if (state.autoAvoidTimer <= 0) {
        state.autoTurnDir = (dFL + dL) >= (dFR + dR) ? +1 : -1;
        state.autoAvoidTimer = 0.85;
      }
      state.autoAvoidTimer -= dt;
      return {
        vx: frontMin < 0.42 ? -0.18 : 0.08,
        vy: state.autoTurnDir * 0.20,
        wz: state.autoTurnDir * 0.95,
      };
    } else {
      state.autoAvoidTimer = Math.max(0, state.autoAvoidTimer - dt);
      const wallBias = (dL < 0.55 ? -0.35 : 0) + (dR < 0.55 ? 0.35 : 0);
      return {
        vx: Math.min(state.maxSpeed * 0.72, 0.65),
        vy: wallBias * 0.25,
        wz: wallBias * 0.7,
      };
    }
  }

  // Gather keyboard + virtual joystick inputs
  let inFwd = state.joyY;
  let inLeft = -state.joyX; // joyX right is negative ROS vy
  let inYaw = state.yawSlider;

  if (state.keys.has('KeyW') || state.keys.has('ArrowUp')) inFwd += 1;
  if (state.keys.has('KeyS') || state.keys.has('ArrowDown')) inFwd -= 1;
  if (state.keys.has('KeyA') || state.keys.has('ArrowLeft')) inLeft += 1;
  if (state.keys.has('KeyD') || state.keys.has('ArrowRight')) inLeft -= 1;
  if (state.keys.has('KeyQ')) inYaw += 1;
  if (state.keys.has('KeyE')) inYaw -= 1;

  // Hip height shortcuts R/F
  if (state.keys.has('KeyR')) {
    state.hipAllDeg = THREE.MathUtils.clamp(state.hipAllDeg + 35 * dt, SPEC.hipMinDeg, SPEC.hipMaxDeg);
    syncPostureSlidersFromState();
  }
  if (state.keys.has('KeyF')) {
    state.hipAllDeg = THREE.MathUtils.clamp(state.hipAllDeg - 35 * dt, SPEC.hipMinDeg, SPEC.hipMaxDeg);
    syncPostureSlidersFromState();
  }

  // Clamp magnitude
  const planarMag = Math.hypot(inFwd, inLeft);
  if (planarMag > 1) {
    inFwd /= planarMag;
    inLeft /= planarMag;
  }
  inYaw = THREE.MathUtils.clamp(inYaw, -1, 1);

  let vx = inFwd * state.maxSpeed;
  let vy = inLeft * state.maxSpeed;
  let wz = inYaw * state.maxYaw;

  if (state.driveMode === 'crab') {
    wz = 0; // Pure omnidirectional crab translation
  } else if (state.driveMode === 'spin') {
    vx = 0;
    vy = 0;
    // Allow A/D or joystick X to also spin in Spin X mode for convenience
    if (Math.abs(inYaw) < 0.05 && Math.abs(inLeft) > 0.05) {
      wz = inLeft * state.maxYaw;
    }
    // If idle in spin mode, still hold the iconic ±51.52° X-stance!
    if (Math.abs(wz) < 1e-4) {
      const xAng = Math.atan2(SPEC.a, SPEC.b);
      state.legs.FL.targetSteerRad = -xAng;
      state.legs.FR.targetSteerRad = +xAng;
      state.legs.RL.targetSteerRad = +xAng;
      state.legs.RR.targetSteerRad = -xAng;
    }
  }

  // Ultrasonic safety brake (block velocity component pointing into near obstacle)
  if (state.safetyBrake && (Math.abs(vx) > 1e-3 || Math.abs(vy) > 1e-3)) {
    for (let i = 0; i < ULTRASONIC_DEFS.length; i++) {
      const def = ULTRASONIC_DEFS[i];
      if (state.usFilter === 'installed' && !def.installed) continue;
      if (state.usDistances[i] < SPEC.safetyBrakeDist) {
        const yaw = def.yawDeg * DEG2RAD;
        const sx = Math.cos(yaw); // ROS forward component
        const sy = Math.sin(yaw); // ROS left component
        const approach = vx * sx + vy * sy;
        if (approach > 0) {
          vx -= approach * sx;
          vy -= approach * sy;
        }
      }
    }
  }

  return { vx, vy, wz };
}

// ============================================================================
// Camera Tracking
// ============================================================================
const _camDesiredPos = new THREE.Vector3();
const _camDesiredTarget = new THREE.Vector3();

function updateCamera(dt) {
  const rx = state.posX;
  const rz = state.posZ;
  const ry = 0.17 + bodyPivot.position.y;

  if (state.camMode === 'follow') {
    // Keep user's OrbitControls offset relative to the robot as it moves
    const deltaX = rx - controls.target.x;
    const deltaZ = rz - controls.target.z;
    camera.position.x += deltaX;
    camera.position.z += deltaZ;
    controls.target.set(rx, ry, rz);
  } else if (state.camMode === 'top') {
    _camDesiredTarget.set(rx, 0.1, rz);
    _camDesiredPos.set(rx, 4.4, rz + 0.01);
    camera.position.lerp(_camDesiredPos, Math.min(1, dt * 6));
    controls.target.lerp(_camDesiredTarget, Math.min(1, dt * 8));
  } else if (state.camMode === 'side') {
    const rightX = -Math.cos(state.heading);
    const rightZ = Math.sin(state.heading);
    _camDesiredTarget.set(rx, ry, rz);
    _camDesiredPos.set(rx + rightX * 1.15, ry + 0.14, rz + rightZ * 1.15);
    camera.position.lerp(_camDesiredPos, Math.min(1, dt * 6));
    controls.target.lerp(_camDesiredTarget, Math.min(1, dt * 8));
  }
  controls.update();
}

// ============================================================================
// UI Initialization & Dynamic HUD Updates
// ============================================================================
const dom = {
  app: document.getElementById('app'),
  teleVx: document.getElementById('tele-vx'),
  teleVy: document.getElementById('tele-vy'),
  teleWz: document.getElementById('tele-wz'),
  teleClearance: document.getElementById('tele-clearance'),
  telePose: document.getElementById('tele-pose'),
  postureHeightBadge: document.getElementById('posture-height-badge'),
  hipAll: document.getElementById('hip-all'),
  hipAllVal: document.getElementById('hip-all-val'),
  pitchSlider: document.getElementById('pitch-slider'),
  pitchVal: document.getElementById('pitch-val'),
  rollSlider: document.getElementById('roll-slider'),
  rollVal: document.getElementById('roll-val'),
  chkManualJoints: document.getElementById('chk-manual-joints'),
  jointCards: document.getElementById('joint-cards'),
  usList: document.getElementById('us-list'),
  minDistBadge: document.getElementById('min-dist-badge'),
  yawSlider: document.getElementById('yaw-slider'),
  yawCmdVal: document.getElementById('yaw-cmd-val'),
  maxSpeed: document.getElementById('max-speed'),
  maxSpeedVal: document.getElementById('max-speed-val'),
  maxYaw: document.getElementById('max-yaw'),
  maxYawVal: document.getElementById('max-yaw-val'),
  btnEstop: document.getElementById('btn-estop'),
  btnTrail: document.getElementById('btn-trail'),
  btnBeams: document.getElementById('btn-beams'),
  btnDemo8: document.getElementById('btn-demo-figure8'),
};

const jointDom = {};
const usDom = [];
const vizDom = {};

function buildDynamicUI() {
  // 12-DOF Joint Cards
  dom.jointCards.innerHTML = '';
  for (const def of LEG_DEFS) {
    const card = document.createElement('div');
    card.className = 'joint-card';
    card.innerHTML = `
      <div class="joint-card-head">
        <span class="joint-leg-name">${def.label}</span>
        <span class="joint-drive-readout" id="j-drv-${def.id}">0.0 rad/s</span>
      </div>
      <div class="joint-mini-row">
        <span>胯 Hip</span>
        <input type="range" id="j-hip-${def.id}" min="${SPEC.hipMinDeg}" max="${SPEC.hipMaxDeg}" step="0.5" value="0" disabled />
        <span class="mono" id="j-hip-val-${def.id}">0.0°</span>
      </div>
      <div class="joint-mini-row">
        <span>舵 Steer</span>
        <input type="range" id="j-str-${def.id}" min="${SPEC.steerMinDeg}" max="${SPEC.steerMaxDeg}" step="1" value="0" disabled />
        <span class="mono" id="j-str-val-${def.id}">0°</span>
      </div>
    `;
    dom.jointCards.appendChild(card);

    const hipInput = card.querySelector(`#j-hip-${def.id}`);
    const strInput = card.querySelector(`#j-str-${def.id}`);
    hipInput.addEventListener('input', () => {
      state.legs[def.id].targetHipDeg = parseFloat(hipInput.value);
    });
    strInput.addEventListener('input', () => {
      state.legs[def.id].targetSteerRad = parseFloat(strInput.value) * DEG2RAD;
    });

    jointDom[def.id] = {
      hipInput,
      hipVal: card.querySelector(`#j-hip-val-${def.id}`),
      strInput,
      strVal: card.querySelector(`#j-str-val-${def.id}`),
      drvVal: card.querySelector(`#j-drv-${def.id}`),
    };

    const lid = def.id.toLowerCase();
    vizDom[def.id] = {
      group: document.getElementById(`viz-${lid}`),
      txt: document.getElementById(`viz-${lid}-txt`),
      basePos: def.id === 'FL' ? [26, 38] : def.id === 'FR' ? [114, 38] : def.id === 'RL' ? [26, 122] : [114, 122],
    };
  }

  // 7-Channel KS203 Ultrasonic Rows
  dom.usList.innerHTML = '';
  for (let i = 0; i < ULTRASONIC_DEFS.length; i++) {
    const def = ULTRASONIC_DEFS[i];
    const row = document.createElement('div');
    row.className = 'us-row';
    row.innerHTML = `
      <div class="us-row-top">
        <span class="us-name">
          ${def.name}
          <span class="us-chip ${def.installed ? 'installed' : ''}">${def.installed ? '已实装' : '预留'}</span>
        </span>
        <span class="mono" id="us-val-${def.id}">3.50 m</span>
      </div>
      <div class="us-bar-track">
        <div class="us-bar-fill" id="us-bar-${def.id}"></div>
      </div>
    `;
    dom.usList.appendChild(row);
    usDom.push({
      row,
      val: row.querySelector(`#us-val-${def.id}`),
      bar: row.querySelector(`#us-bar-${def.id}`),
    });
  }
}

function syncPostureSlidersFromState() {
  dom.hipAll.value = state.hipAllDeg.toFixed(1);
  dom.hipAllVal.textContent = `${state.hipAllDeg.toFixed(1)}°`;
  dom.pitchSlider.value = state.pitchDeg.toFixed(1);
  dom.pitchVal.textContent = `${state.pitchDeg.toFixed(1)}°`;
  dom.rollSlider.value = state.rollDeg.toFixed(1);
  dom.rollVal.textContent = `${state.rollDeg.toFixed(1)}°`;
  updateCoupledHipTargets();
}

function setEstop(engaged) {
  state.estop = engaged;
  dom.btnEstop.classList.toggle('engaged', engaged);
  dom.btnEstop.setAttribute('aria-pressed', String(engaged));
  dom.btnEstop.textContent = engaged ? '解除急停' : '急停 E-STOP';
  if (engaged) {
    state.demoFigure8 = false;
    dom.btnDemo8.classList.remove('active');
    state.yawSlider = 0;
    dom.yawSlider.value = '0';
  }
  if (estopMaterial) {
    estopMaterial.emissive = new THREE.Color(engaged ? 0x991b1b : 0x000000);
  }
}

function fmtZero(v) {
  return (Math.abs(v) < 0.005 ? 0 : v).toFixed(2);
}

function updateHUD() {
  dom.teleVx.textContent = fmtZero(state.vx);
  dom.teleVy.textContent = fmtZero(state.vy);
  dom.teleWz.textContent = fmtZero(state.wz);

  // Average clearance in mm
  const avgDrop =
    0.25 *
    (Math.sin(state.legs.FL.hipDeg * DEG2RAD) +
      Math.sin(state.legs.FR.hipDeg * DEG2RAD) +
      Math.sin(state.legs.RL.hipDeg * DEG2RAD) +
      Math.sin(state.legs.RR.hipDeg * DEG2RAD)) *
    SPEC.armLen *
    1000;
  const clearanceMm = Math.round(SPEC.baseClearanceMm + avgDrop);
  dom.teleClearance.textContent = String(clearanceMm);
  dom.postureHeightBadge.textContent = `离地 ${clearanceMm} mm`;
  dom.telePose.textContent = `${state.posZ.toFixed(2)}, ${state.posX.toFixed(2)}`;
  dom.yawCmdVal.textContent = `${(state.yawSlider * state.maxYaw).toFixed(2)} rad/s`;

  // Update Swerve SVG & Joint Cards
  for (const def of LEG_DEFS) {
    const leg = state.legs[def.id];
    const deg = leg.steerRad * RAD2DEG;
    const v = vizDom[def.id];
    // SVG Y points down, so +steer (CCW in top-down) rotates by -deg in SVG
    v.group.setAttribute('transform', `translate(${v.basePos[0]}, ${v.basePos[1]}) rotate(${(-deg).toFixed(1)})`);
    v.txt.textContent = `${def.id} ${Math.round(deg)}°`;

    const vecLine = v.group.querySelector('.viz-vec');
    const normSpd = THREE.MathUtils.clamp(leg.driveSpeed / Math.max(0.2, state.maxSpeed), -1, 1);
    const vecLen = Math.abs(normSpd) > 0.03 ? -normSpd * 20 : 0;
    vecLine.setAttribute('y2', vecLen.toFixed(1));

    const jd = jointDom[def.id];
    if (!state.manualJoints) {
      jd.hipInput.value = leg.hipDeg.toFixed(1);
      jd.strInput.value = deg.toFixed(0);
    }
    jd.hipVal.textContent = `${leg.hipDeg.toFixed(1)}°`;
    jd.strVal.textContent = `${Math.round(deg)}°`;
    jd.drvVal.textContent = `${(leg.driveSpeed / SPEC.wheelRadius).toFixed(1)} rad/s`;
  }

  // Update 7-Channel Ultrasonic Readouts
  let minD = SPEC.maxUltrasonicRange;
  for (let i = 0; i < ULTRASONIC_DEFS.length; i++) {
    const def = ULTRASONIC_DEFS[i];
    const active = state.usFilter === 'all' || def.installed;
    const d = state.usDistances[i];
    const rowObj = usDom[i];
    rowObj.row.classList.toggle('muted', !active);
    rowObj.val.textContent = d >= SPEC.maxUltrasonicRange - 0.01 ? '> 3.50 m' : `${d.toFixed(2)} m`;
    const pct = Math.min(100, Math.max(3, (d / SPEC.maxUltrasonicRange) * 100));
    rowObj.bar.style.width = `${pct.toFixed(1)}%`;
    rowObj.bar.classList.toggle('danger', d < 0.40);
    rowObj.bar.classList.toggle('warn', d >= 0.40 && d < 0.90);
    if (active && d < minD) minD = d;
  }
  dom.minDistBadge.textContent = minD >= SPEC.maxUltrasonicRange - 0.01 ? '最近 >3.5m' : `最近 ${minD.toFixed(2)} m`;
}

// ============================================================================
// Event Listeners (Tabs, Modes, Camera, Joystick, Keyboard)
// ============================================================================
function bindEvents() {
  // Panel Tabs
  document.querySelectorAll('.tab-btn').forEach((btn) => {
    btn.addEventListener('click', () => {
      document.querySelectorAll('.tab-btn').forEach((b) => {
        b.classList.remove('active');
        b.setAttribute('aria-selected', 'false');
      });
      document.querySelectorAll('.tab-pane').forEach((p) => p.classList.remove('active'));
      btn.classList.add('active');
      btn.setAttribute('aria-selected', 'true');
      document.getElementById(`pane-${btn.dataset.tab}`).classList.add('active');
    });
  });

  // Panel collapse toggle
  const panelToggle = document.getElementById('btn-panel-toggle');
  panelToggle.addEventListener('click', () => {
    const collapsed = dom.app.classList.toggle('panel-collapsed');
    panelToggle.setAttribute('aria-expanded', String(!collapsed));
  });

  // Camera buttons
  document.querySelectorAll('[data-cam]').forEach((btn) => {
    btn.addEventListener('click', () => {
      document.querySelectorAll('[data-cam]').forEach((b) => b.classList.remove('active'));
      btn.classList.add('active');
      state.camMode = btn.dataset.cam;
    });
  });

  // Arena selector
  document.getElementById('arena-select').addEventListener('change', (e) => {
    buildArena(e.target.value);
    resetRobot();
  });

  // Trail / Beams / Reset
  dom.btnTrail.addEventListener('click', () => {
    state.showTrail = !state.showTrail;
    trailLine.visible = state.showTrail;
    dom.btnTrail.classList.toggle('active', state.showTrail);
  });

  dom.btnBeams.addEventListener('click', () => {
    state.showBeams = !state.showBeams;
    dom.btnBeams.classList.toggle('active', state.showBeams);
    document.getElementById('chk-show-cones').checked = state.showBeams;
  });

  document.getElementById('chk-show-cones').addEventListener('change', (e) => {
    state.showBeams = e.target.checked;
    dom.btnBeams.classList.toggle('active', state.showBeams);
  });

  document.getElementById('btn-reset').addEventListener('click', resetRobot);
  document.getElementById('btn-clear-trail').addEventListener('click', resetTrail);

  dom.btnDemo8.addEventListener('click', () => {
    if (state.estop) setEstop(false);
    state.demoFigure8 = !state.demoFigure8;
    dom.btnDemo8.classList.toggle('active', state.demoFigure8);
  });

  dom.btnEstop.addEventListener('click', () => setEstop(!state.estop));

  // Drive Mode buttons
  document.querySelectorAll('.mode-btn').forEach((btn) => {
    btn.addEventListener('click', () => {
      document.querySelectorAll('.mode-btn').forEach((b) => b.classList.remove('active'));
      btn.classList.add('active');
      state.driveMode = btn.dataset.mode;
      if (state.driveMode === 'auto') {
        state.demoFigure8 = false;
        dom.btnDemo8.classList.remove('active');
      }
    });
  });

  // Speed & yaw sliders
  dom.yawSlider.addEventListener('input', () => {
    state.yawSlider = parseFloat(dom.yawSlider.value);
  });
  dom.yawSlider.addEventListener('pointerup', () => {
    state.yawSlider = 0;
    dom.yawSlider.value = '0';
  });

  dom.maxSpeed.addEventListener('input', () => {
    state.maxSpeed = parseFloat(dom.maxSpeed.value);
    dom.maxSpeedVal.textContent = `${state.maxSpeed.toFixed(2)} m/s`;
  });

  dom.maxYaw.addEventListener('input', () => {
    state.maxYaw = parseFloat(dom.maxYaw.value);
    dom.maxYawVal.textContent = `${state.maxYaw.toFixed(2)} rad/s`;
  });

  document.getElementById('chk-safety-brake').addEventListener('change', (e) => {
    state.safetyBrake = e.target.checked;
  });

  // Coupled Posture Sliders
  const onPostureInput = () => {
    state.hipAllDeg = parseFloat(dom.hipAll.value);
    state.pitchDeg = parseFloat(dom.pitchSlider.value);
    state.rollDeg = parseFloat(dom.rollSlider.value);
    document.querySelectorAll('.preset-btn').forEach((b) => b.classList.remove('active'));
    syncPostureSlidersFromState();
  };
  dom.hipAll.addEventListener('input', onPostureInput);
  dom.pitchSlider.addEventListener('input', onPostureInput);
  dom.rollSlider.addEventListener('input', onPostureInput);

  // Posture Presets
  document.querySelectorAll('.preset-btn').forEach((btn) => {
    btn.addEventListener('click', () => {
      const p = POSTURE_PRESETS[btn.dataset.preset];
      if (!p) return;
      state.manualJoints = false;
      dom.chkManualJoints.checked = false;
      toggleManualJointInputs(false);
      state.hipAllDeg = p.hip;
      state.pitchDeg = p.pitch;
      state.rollDeg = p.roll;
      document.querySelectorAll('.preset-btn').forEach((b) => b.classList.remove('active'));
      btn.classList.add('active');
      syncPostureSlidersFromState();
    });
  });

  // Manual 12-DOF Override toggle
  dom.chkManualJoints.addEventListener('change', (e) => {
    state.manualJoints = e.target.checked;
    toggleManualJointInputs(state.manualJoints);
  });

  // Ultrasonic Filter
  document.querySelectorAll('[data-us-filter]').forEach((btn) => {
    btn.addEventListener('click', () => {
      document.querySelectorAll('[data-us-filter]').forEach((b) => b.classList.remove('active'));
      btn.classList.add('active');
      state.usFilter = btn.dataset.usFilter;
    });
  });

  // Virtual Joystick Pointer Handling
  const pad = document.getElementById('move-joystick');
  const knob = document.getElementById('move-knob');
  let activePointerId = null;

  const updateJoystick = (clientX, clientY) => {
    const rect = pad.getBoundingClientRect();
    const cx = rect.left + rect.width / 2;
    const cy = rect.top + rect.height / 2;
    const maxR = rect.width * 0.36;
    let dx = clientX - cx;
    let dy = clientY - cy;
    const dist = Math.hypot(dx, dy);
    if (dist > maxR) {
      dx = (dx / dist) * maxR;
      dy = (dy / dist) * maxR;
    }
    knob.style.transform = `translate(${dx.toFixed(1)}px, ${dy.toFixed(1)}px)`;
    state.joyX = dx / maxR;
    state.joyY = -dy / maxR;
  };

  const resetJoystick = () => {
    activePointerId = null;
    knob.style.transform = 'translate(0px, 0px)';
    state.joyX = 0;
    state.joyY = 0;
  };

  pad.addEventListener('pointerdown', (e) => {
    e.preventDefault();
    activePointerId = e.pointerId;
    pad.setPointerCapture(e.pointerId);
    updateJoystick(e.clientX, e.clientY);
  });
  pad.addEventListener('pointermove', (e) => {
    if (e.pointerId !== activePointerId) return;
    updateJoystick(e.clientX, e.clientY);
  });
  pad.addEventListener('pointerup', (e) => {
    if (e.pointerId === activePointerId) resetJoystick();
  });
  pad.addEventListener('pointercancel', resetJoystick);

  // Keyboard Handling
  window.addEventListener('keydown', (e) => {
    if (e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT') return;
    if (e.code === 'Space') {
      e.preventDefault();
      setEstop(!state.estop);
      return;
    }
    if (['ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight'].includes(e.code)) {
      e.preventDefault();
    }
    state.keys.add(e.code);
  });
  window.addEventListener('keyup', (e) => {
    state.keys.delete(e.code);
  });
  window.addEventListener('blur', () => state.keys.clear());

  // Window Resize
  window.addEventListener('resize', () => {
    camera.aspect = window.innerWidth / window.innerHeight;
    camera.updateProjectionMatrix();
    renderer.setSize(window.innerWidth, window.innerHeight);
  });
}

function toggleManualJointInputs(enabled) {
  for (const def of LEG_DEFS) {
    jointDom[def.id].hipInput.disabled = !enabled;
    jointDom[def.id].strInput.disabled = !enabled;
  }
}

function resetRobot() {
  state.posX = 0;
  state.posZ = 0;
  state.heading = 0;
  state.vx = 0;
  state.vy = 0;
  state.wz = 0;
  state.hipAllDeg = 0;
  state.pitchDeg = 0;
  state.rollDeg = 0;
  state.demoFigure8 = false;
  dom.btnDemo8.classList.remove('active');
  setEstop(false);
  state.manualJoints = false;
  dom.chkManualJoints.checked = false;
  toggleManualJointInputs(false);
  for (const def of LEG_DEFS) {
    const leg = state.legs[def.id];
    leg.targetHipDeg = 0;
    leg.targetSteerRad = 0;
    leg.driveSpeed = 0;
  }
  syncPostureSlidersFromState();
  resetTrail();
  camera.position.set(0.95, 0.72, 1.08);
  controls.target.set(0, 0.15, 0);
  controls.update();
}

// ============================================================================
// Main Simulation Loop
// ============================================================================
let lastTime = performance.now();
let hudAccum = 0;

function animate(now) {
  requestAnimationFrame(animate);
  const dt = Math.min(0.05, Math.max(0.001, (now - lastTime) / 1000));
  lastTime = now;

  // Subtle double-beat heartbeat pulse on chest LED accent (RGB 255,70,0 per spec)
  if (chestAccentMaterial) {
    const cycle = (now * 0.001) % 1.6;
    const beat1 = Math.exp(-Math.pow((cycle - 0.18) / 0.07, 2));
    const beat2 = 0.7 * Math.exp(-Math.pow((cycle - 0.38) / 0.08, 2));
    chestAccentMaterial.emissiveIntensity = 0.35 + 0.75 * Math.max(beat1, beat2);
  }

  // 1. Velocity command
  const cmd = computeVelocityCommand(dt);
  const smoothVel = 1 - Math.exp(-10 * dt);
  state.vx += (cmd.vx - state.vx) * smoothVel;
  state.vy += (cmd.vy - state.vy) * smoothVel;
  state.wz += (cmd.wz - state.wz) * smoothVel;

  // 2. Swerve IK -> per-wheel steer & drive targets
  if (!state.manualJoints) {
    computeSwerveTargets(state.vx, state.vy, state.wz);
  }

  // 3. Smooth servo / actuator response
  const hipRate = 95; // deg/s (smooth responsive visual servo)
  const steerRate = 5.5; // rad/s
  for (const def of LEG_DEFS) {
    const leg = state.legs[def.id];
    const dh = leg.targetHipDeg - leg.hipDeg;
    leg.hipDeg += Math.sign(dh) * Math.min(Math.abs(dh), hipRate * dt);

    const ds = leg.targetSteerRad - leg.steerRad;
    leg.steerRad += Math.sign(ds) * Math.min(Math.abs(ds), steerRate * dt);

    leg.driveRad += (leg.driveSpeed / SPEC.wheelRadius) * dt;
  }

  // 4. Integrate chassis pose in world coordinates
  // Three.js forward (+Z) is (sin(heading), cos(heading)); Left (+X) is (cos(heading), -sin(heading))
  if (!state.estop && !state.manualJoints) {
    state.heading += state.wz * dt;
    const sinH = Math.sin(state.heading);
    const cosH = Math.cos(state.heading);
    const worldVx = state.vx * sinH + state.vy * cosH;
    const worldVz = state.vx * cosH - state.vy * sinH;

    const next = resolveCollisions(state.posX + worldVx * dt, state.posZ + worldVz * dt);
    state.posX = next.x;
    state.posZ = next.z;

    if (Math.hypot(worldVx, worldVz) > 0.01) {
      appendTrailPoint(state.posX, state.posZ);
    }
  }

  // 5. Update 3D kinematic rig, ultrasonic raycasts, camera, and HUD
  updateKinematicsVisuals();
  updateUltrasonicSensors();
  updateCamera(dt);

  hudAccum += dt;
  if (hudAccum >= 0.05) {
    hudAccum = 0;
    updateHUD();
  }

  renderer.render(scene, camera);
}

// ============================================================================
// Bootstrap
// ============================================================================
buildDynamicUI();
bindEvents();
syncPostureSlidersFromState();
loadChassisModel();
requestAnimationFrame(animate);
