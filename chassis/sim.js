import * as THREE from 'three';
import { OrbitControls } from './vendor/controls/OrbitControls.js';
import { GLTFLoader } from './vendor/loaders/GLTFLoader.js';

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
renderer.toneMappingExposure = 1.08;

const scene = new THREE.Scene();
scene.background = new THREE.Color(0xe6ecf2);
scene.fog = new THREE.Fog(0xe6ecf2, 11, 28);

const camera = new THREE.PerspectiveCamera(44, window.innerWidth / window.innerHeight, 0.04, 60);
camera.position.set(1.15, 0.92, 1.35);

const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.dampingFactor = 0.08;
controls.maxPolarAngle = Math.PI * 0.485;
controls.minDistance = 0.45;
controls.maxDistance = 12;
controls.target.set(0, 0.16, 0);

// Studio 3-point lighting
const hemiLight = new THREE.HemisphereLight(0xf8fafc, 0x94a3b8, 0.95);
scene.add(hemiLight);

const dirLight = new THREE.DirectionalLight(0xffffff, 1.45);
dirLight.position.set(4.5, 8.0, 5.2);
dirLight.castShadow = true;
dirLight.shadow.mapSize.set(2048, 2048);
dirLight.shadow.camera.near = 1;
dirLight.shadow.camera.far = 24;
const dCam = 7.5;
dirLight.shadow.camera.left = -dCam;
dirLight.shadow.camera.right = dCam;
dirLight.shadow.camera.top = dCam;
dirLight.shadow.camera.bottom = -dCam;
dirLight.shadow.bias = -0.0005;
scene.add(dirLight);

const rimLight = new THREE.DirectionalLight(0xdbeafe, 0.55);
rimLight.position.set(-4.5, 3.5, -4.0);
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

function reparentAtPivot(mesh, targetGroup, pivotPos) {
  mesh.position.set(-pivotPos.x, -pivotPos.y, -pivotPos.z);
  targetGroup.add(mesh);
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
      opacity: def.installed ? 0.16 : 0.10,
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
      opacity: 0.7,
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
      const partMap = new Map();
      gltf.scene.traverse((obj) => {
        if (obj.isMesh) {
          obj.castShadow = true;
          obj.receiveShadow = true;
          partMap.set(obj.name, obj);
          if (obj.name === 'estop_button') {
            estopMaterial = obj.material;
          }
        }
      });

      const assigned = new Set();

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

        // Rotates with drive wheel: wheel_tire, wheel_hub
        attach(`wheel_tire_${def.id}`, wheelPivot, wheelPos);
        attach(`wheel_hub_${def.id}`, wheelPivot, wheelPos);

        legRig[def.id] = { hipPivot, levelPivot, steerPivot, wheelPivot, def };
      }

      // Attach all remaining parts (body shells, neck, estop, 7x ultrasonic housings) to bodyPivot
      for (const [name, mesh] of partMap.entries()) {
        if (!assigned.has(name)) {
          bodyPivot.add(mesh);
        }
      }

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
  camera.position.set(1.15, 0.92, 1.35);
  controls.target.set(0, 0.16, 0);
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
