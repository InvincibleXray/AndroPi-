import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

const DEFAULT_WORLD = { width: 5, depth: 4, start: { x: 0.6, y: 2.0, theta: 0 }, obstacles: [] };
const WALL_HEIGHT = 0.5;
const WALL_THICK = 0.08;
const WHEEL_RADIUS = 0.036;
const WHEEL_WIDTH = 0.026;
const SENSOR_OFFSET_X = 0.11;
const SENSOR_HEIGHT = 0.062;
const EYE_HEIGHT = 0.20;
const EYE_HFOV_DEG = 68;
const DEFAULT_VFOV_DEG = 50;
const MAX_TRAIL_POINTS = 320;
const TRAIL_MIN_DIST_SQ = 0.025 * 0.025;
const JUMP_DIST = 0.35;
const INTERP_MS = 55;

function normalizeAngle(a) {
  while (a > Math.PI) a -= Math.PI * 2;
  while (a < -Math.PI) a += Math.PI * 2;
  return a;
}

function lerpAngle(a, b, t) {
  return a + normalizeAngle(b - a) * t;
}

function makeFloorTexture() {
  const size = 512;
  const canvas = document.createElement('canvas');
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext('2d');

  ctx.fillStyle = '#252f3d';
  ctx.fillRect(0, 0, size, size);

  // Subtle speckle noise
  let seed = 42;
  const rand = () => {
    seed = (seed * 1664525 + 1013904223) >>> 0;
    return seed / 4294967296;
  };
  for (let i = 0; i < 3200; i += 1) {
    const x = rand() * size;
    const y = rand() * size;
    const shade = rand() > 0.5 ? 'rgba(255,255,255,0.03)' : 'rgba(0,0,0,0.06)';
    ctx.fillStyle = shade;
    ctx.fillRect(x, y, 2, 2);
  }

  // 0.5 m sub-grid lines
  ctx.strokeStyle = 'rgba(148, 163, 184, 0.22)';
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(size / 2, 0);
  ctx.lineTo(size / 2, size);
  ctx.moveTo(0, size / 2);
  ctx.lineTo(size, size / 2);
  ctx.stroke();

  // 1.0 m border lines
  ctx.strokeStyle = 'rgba(148, 163, 184, 0.42)';
  ctx.lineWidth = 3;
  ctx.strokeRect(1.5, 1.5, size - 3, size - 3);

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  return tex;
}

function makeObstacleTexture(kind) {
  const size = 256;
  const canvas = document.createElement('canvas');
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext('2d');

  if (kind === 'wood') {
    ctx.fillStyle = '#d8d0c5';
    ctx.fillRect(0, 0, size, size);
    for (let y = 0; y < size; y += 3) {
      const wave = Math.sin(y * 0.08) * 10;
      const alpha = 0.05 + ((y * 17) % 10) * 0.012;
      ctx.fillStyle = `rgba(60,38,20,${alpha.toFixed(3)})`;
      ctx.fillRect(0, y, size, 2);
      if (y % 24 === 0) {
        ctx.fillStyle = 'rgba(40,25,10,0.08)';
        ctx.fillRect(wave, y, size, 1.5);
      }
    }
  } else if (kind === 'cardboard') {
    ctx.fillStyle = '#e5d5bc';
    ctx.fillRect(0, 0, size, size);
    for (let x = 0; x < size; x += 6) {
      ctx.fillStyle = x % 12 === 0 ? 'rgba(90,62,25,0.07)' : 'rgba(255,255,255,0.05)';
      ctx.fillRect(x, 0, 3, size);
    }
    ctx.fillStyle = 'rgba(130,96,52,0.28)';
    ctx.fillRect(0, size * 0.44, size, size * 0.12);
    ctx.strokeStyle = 'rgba(80,55,24,0.25)';
    ctx.lineWidth = 4;
    ctx.strokeRect(4, 4, size - 8, size - 8);
  } else if (kind === 'concrete') {
    ctx.fillStyle = '#d2d8e0';
    ctx.fillRect(0, 0, size, size);
    let seed = 1337;
    const rand = () => {
      seed = (seed * 1664525 + 1013904223) >>> 0;
      return seed / 4294967296;
    };
    for (let i = 0; i < 1800; i += 1) {
      const x = rand() * size;
      const y = rand() * size;
      const s = 1 + rand() * 3;
      ctx.fillStyle = rand() > 0.5 ? 'rgba(255,255,255,0.08)' : 'rgba(20,28,38,0.09)';
      ctx.fillRect(x, y, s, s);
    }
  } else {
    ctx.fillStyle = '#cdd5df';
    ctx.fillRect(0, 0, size, size);
    ctx.strokeStyle = 'rgba(30,41,59,0.12)';
    ctx.lineWidth = 3;
    ctx.strokeRect(2, 2, size - 4, size - 4);
    ctx.fillStyle = 'rgba(255,255,255,0.05)';
    ctx.fillRect(0, 0, size, size * 0.5);
  }

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  return tex;
}

function makeWheelTexture() {
  const size = 128;
  const canvas = document.createElement('canvas');
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext('2d');
  ctx.fillStyle = '#1e242d';
  ctx.fillRect(0, 0, size, size);
  ctx.fillStyle = '#364152';
  for (let i = 0; i < 8; i += 1) {
    ctx.fillRect((i * size) / 8, 0, 7, size);
  }
  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  return tex;
}

function makePhoneScreenTexture() {
  const canvas = document.createElement('canvas');
  canvas.width = 128;
  canvas.height = 256;
  const ctx = canvas.getContext('2d');
  ctx.fillStyle = '#0c1826';
  ctx.fillRect(0, 0, 128, 256);
  ctx.fillStyle = '#18334e';
  ctx.fillRect(10, 18, 108, 36);
  ctx.fillStyle = '#38bdf8';
  ctx.fillRect(18, 30, 62, 10);
  ctx.fillStyle = '#22c55e';
  ctx.beginPath();
  ctx.arc(64, 130, 34, 0, Math.PI * 2);
  ctx.fill();
  ctx.fillStyle = '#0c1826';
  ctx.beginPath();
  ctx.arc(64, 130, 18, 0, Math.PI * 2);
  ctx.fill();
  ctx.fillStyle = '#475569';
  ctx.fillRect(24, 200, 80, 10);
  ctx.fillRect(36, 222, 56, 8);
  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  return tex;
}

function styleForLabel(label) {
  const l = String(label || '').toLowerCase();
  if (l.includes('table') || l.includes('mez') || l.includes('desk')) {
    return { color: 0x9c6f46, tex: 'wood' };
  }
  if (l.includes('chair') || l.includes('kursi') || l.includes('stool')) {
    return { color: 0x4c7894, tex: 'panel' };
  }
  if (l.includes('pillar') || l.includes('column') || l.includes('khamba')) {
    return { color: 0x7e8a98, tex: 'concrete' };
  }
  if (l.includes('box') || l.includes('dabba') || l.includes('crate') || l.includes('drop')) {
    return { color: 0xc29258, tex: 'cardboard' };
  }
  return { color: 0x6f7f78, tex: 'panel' };
}

function worldSignature(world) {
  if (!world) return '';
  const obs = Array.isArray(world.obstacles) ? world.obstacles : [];
  let sig = `${world.width}|${world.depth}|${obs.length}`;
  for (let i = 0; i < obs.length; i += 1) {
    const o = obs[i];
    sig += `;${o.id}:${o.kind}:${o.label}:${o.x}:${o.y}:${o.w ?? ''}:${o.d ?? ''}:${o.r ?? ''}:${o.h}`;
  }
  return sig;
}

function horizontalToVerticalFov(hFovDeg, aspect) {
  const safeAspect = Math.max(0.25, aspect);
  const hRad = THREE.MathUtils.degToRad(hFovDeg);
  const vRad = 2 * Math.atan(Math.tan(hRad / 2) / safeAspect);
  return THREE.MathUtils.radToDeg(vRad);
}

export function createScene(container) {
  const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 1.5));
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFShadowMap;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.05;
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  container.appendChild(renderer.domElement);

  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x0b1018);

  const camera = new THREE.PerspectiveCamera(DEFAULT_VFOV_DEG, 1, 0.04, 60);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.dampingFactor = 0.08;
  controls.maxPolarAngle = Math.PI * 0.49;
  controls.minDistance = 0.5;
  controls.maxDistance = 16;
  controls.enabled = false;

  // Lighting: one directional light with small shadow map + ambient light
  const ambient = new THREE.AmbientLight(0xd8e2f0, 2.4);
  scene.add(ambient);

  const sun = new THREE.DirectionalLight(0xfff4e0, 3);
  sun.position.set(6.2, 8.2, 1.8);
  sun.castShadow = true;
  sun.shadow.mapSize.set(1024, 1024);
  sun.shadow.camera.near = 1;
  sun.shadow.camera.far = 22;
  sun.shadow.camera.left = -4.2;
  sun.shadow.camera.right = 4.2;
  sun.shadow.camera.top = 4.2;
  sun.shadow.camera.bottom = -4.2;
  sun.shadow.bias = -0.0008;
  scene.add(sun);
  scene.add(sun.target);

  // Shared procedural textures
  const maxAniso = Math.min(4, renderer.capabilities.getMaxAnisotropy());
  const floorTex = makeFloorTexture();
  floorTex.anisotropy = maxAniso;
  const obsTextures = {
    wood: makeObstacleTexture('wood'),
    cardboard: makeObstacleTexture('cardboard'),
    concrete: makeObstacleTexture('concrete'),
    panel: makeObstacleTexture('panel'),
  };
  Object.values(obsTextures).forEach((t) => {
    t.anisotropy = maxAniso;
  });
  const wheelTex = makeWheelTexture();
  const phoneScreenTex = makePhoneScreenTexture();

  // Room containers
  const roomGroup = new THREE.Group();
  const obstaclesGroup = new THREE.Group();
  scene.add(roomGroup);
  scene.add(obstaclesGroup);

  const wallMat = new THREE.MeshStandardMaterial({
    color: 0x3b4a5e,
    roughness: 0.85,
    metalness: 0.05,
    transparent: true,
    opacity: 0.62,
  });
  const wallCapMat = new THREE.MeshStandardMaterial({
    color: 0x64748b,
    roughness: 0.7,
    metalness: 0.1,
  });
  const edgeLineMat = new THREE.LineBasicMaterial({
    color: 0x0f172a,
    transparent: true,
    opacity: 0.45,
  });

  // Reusable material cache keyed by color|tex
  const obsMaterialCache = new Map();
  function getObstacleMaterial(label) {
    const st = styleForLabel(label);
    const key = `${st.color}|${st.tex}`;
    if (!obsMaterialCache.has(key)) {
      obsMaterialCache.set(
        key,
        new THREE.MeshStandardMaterial({
          color: st.color,
          map: obsTextures[st.tex],
          roughness: 0.78,
          metalness: 0.05,
        })
      );
    }
    return obsMaterialCache.get(key);
  }

  let currentWorld = DEFAULT_WORLD;
  let lastWorldSig = '';

  function clearGroupGeometries(group) {
    const disposed = new Set();
    group.traverse((obj) => {
      if (obj.geometry && !disposed.has(obj.geometry)) {
        obj.geometry.dispose();
        disposed.add(obj.geometry);
      }
    });
    group.clear();
  }

  function buildRoom(world) {
    clearGroupGeometries(roomGroup);
    const W = Number(world.width) || 5;
    const D = Number(world.depth) || 4;
    const cx = W / 2;
    const cz = -D / 2;

    floorTex.repeat.set(W, D);
    const floorMat = new THREE.MeshStandardMaterial({
      map: floorTex,
      roughness: 0.92,
      metalness: 0.02,
    });
    const floorGeo = new THREE.PlaneGeometry(W, D);
    floorGeo.rotateX(-Math.PI / 2);
    const floor = new THREE.Mesh(floorGeo, floorMat);
    floor.position.set(cx, 0, cz);
    floor.receiveShadow = true;
    roomGroup.add(floor);

    // Subtle world axis indicator near origin (0,0) -> (0,0) in three
    const axisLen = 0.45;
    const axisX = new THREE.Mesh(
      new THREE.BoxGeometry(axisLen, 0.008, 0.014),
      new THREE.MeshBasicMaterial({ color: 0xef4444 })
    );
    axisX.position.set(axisLen / 2, 0.005, -0.02);
    roomGroup.add(axisX);
    const axisY = new THREE.Mesh(
      new THREE.BoxGeometry(0.014, 0.008, axisLen),
      new THREE.MeshBasicMaterial({ color: 0x22c55e })
    );
    axisY.position.set(0.02, 0.005, -axisLen / 2);
    roomGroup.add(axisY);

    // Low see-through-friendly walls around room perimeter
    const walls = [
      { w: W + WALL_THICK * 2, d: WALL_THICK, x: cx, z: WALL_THICK / 2 },        // y = 0 edge
      { w: W + WALL_THICK * 2, d: WALL_THICK, x: cx, z: -D - WALL_THICK / 2 },   // y = D edge
      { w: WALL_THICK, d: D, x: -WALL_THICK / 2, z: cz },                         // x = 0 edge
      { w: WALL_THICK, d: D, x: W + WALL_THICK / 2, z: cz },                      // x = W edge
    ];

    for (const def of walls) {
      const wall = new THREE.Mesh(new THREE.BoxGeometry(def.w, WALL_HEIGHT, def.d), wallMat);
      wall.position.set(def.x, WALL_HEIGHT / 2, def.z);
      wall.receiveShadow = true;
      roomGroup.add(wall);

      const cap = new THREE.Mesh(new THREE.BoxGeometry(def.w, 0.018, def.d), wallCapMat);
      cap.position.set(def.x, WALL_HEIGHT + 0.009, def.z);
      roomGroup.add(cap);
    }

    // Center shadow frustum on room
    sun.target.position.set(cx, 0, cz);
    sun.position.set(cx + 3.6, 8.2, cz + 3.8);
    const span = Math.max(W, D) * 0.72;
    sun.shadow.camera.left = -span;
    sun.shadow.camera.right = span;
    sun.shadow.camera.top = span;
    sun.shadow.camera.bottom = -span;
    sun.shadow.camera.updateProjectionMatrix();
  }

  function rebuildObstacles(world) {
    clearGroupGeometries(obstaclesGroup);
    const obs = Array.isArray(world.obstacles) ? world.obstacles : [];
    for (let i = 0; i < obs.length; i += 1) {
      const o = obs[i];
      const h = Math.max(0.05, Number(o.h) || 0.3);
      const mat = getObstacleMaterial(o.label);

      if (o.kind === 'cylinder') {
        const r = Math.max(0.02, Number(o.r) || 0.15);
        const geo = new THREE.CylinderGeometry(r, r, h, 24);
        const mesh = new THREE.Mesh(geo, mat);
        mesh.position.set(o.x, h / 2, -o.y);
        mesh.castShadow = true;
        mesh.receiveShadow = true;
        obstaclesGroup.add(mesh);
      } else {
        const w = Math.max(0.04, Number(o.w) || 0.25);
        const d = Math.max(0.04, Number(o.d) || 0.25);
        const geo = new THREE.BoxGeometry(w, h, d);
        const mesh = new THREE.Mesh(geo, mat);
        mesh.position.set(o.x, h / 2, -o.y);
        mesh.castShadow = true;
        mesh.receiveShadow = true;
        const edges = new THREE.LineSegments(new THREE.EdgesGeometry(geo), edgeLineMat);
        mesh.add(edges);
        obstaclesGroup.add(mesh);
      }
    }
  }

  // Initial floor & walls
  buildRoom(DEFAULT_WORLD);

  // Build rover
  const roverGroup = new THREE.Group();
  scene.add(roverGroup);

  // Collision halo ring (0.14 m radius)
  const haloMat = new THREE.MeshBasicMaterial({
    color: 0x38bdf8,
    transparent: true,
    opacity: 0.22,
    side: THREE.DoubleSide,
  });
  const haloGeo = new THREE.RingGeometry(0.132, 0.145, 36);
  haloGeo.rotateX(-Math.PI / 2);
  const haloMesh = new THREE.Mesh(haloGeo, haloMat);
  haloMesh.position.y = 0.008;
  roverGroup.add(haloMesh);

  // Main chassis body (0.22 long x 0.16 wide)
  const bodyMat = new THREE.MeshStandardMaterial({
    color: 0x3f6ea5,
    roughness: 0.45,
    metalness: 0.35,
  });
  const body = new THREE.Mesh(new THREE.BoxGeometry(0.22, 0.056, 0.16), bodyMat);
  body.position.set(0, 0.062, 0);
  body.castShadow = true;
  body.receiveShadow = true;
  roverGroup.add(body);

  // Top deck plate
  const deck = new THREE.Mesh(
    new THREE.BoxGeometry(0.19, 0.012, 0.135),
    new THREE.MeshStandardMaterial({ color: 0x6b8fb8, roughness: 0.55, metalness: 0.25 })
  );
  deck.position.set(-0.005, 0.096, 0);
  deck.castShadow = true;
  roverGroup.add(deck);

  // Bright front bumper + direction nose arrow
  const noseMat = new THREE.MeshStandardMaterial({
    color: 0xf97316,
    emissive: 0x7c2d12,
    emissiveIntensity: 0.35,
    roughness: 0.4,
  });
  const frontBumper = new THREE.Mesh(new THREE.BoxGeometry(0.018, 0.026, 0.14), noseMat);
  frontBumper.position.set(0.112, 0.056, 0);
  frontBumper.castShadow = true;
  roverGroup.add(frontBumper);

  const arrowGeo = new THREE.ConeGeometry(0.026, 0.055, 3);
  arrowGeo.rotateZ(-Math.PI / 2);
  const arrowMesh = new THREE.Mesh(arrowGeo, noseMat);
  arrowMesh.position.set(0.072, 0.109, 0);
  roverGroup.add(arrowMesh);

  // Sensor pod at front (+0.11 m)
  const sensorPod = new THREE.Mesh(
    new THREE.BoxGeometry(0.018, 0.024, 0.058),
    new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.35, metalness: 0.5 })
  );
  sensorPod.position.set(SENSOR_OFFSET_X, SENSOR_HEIGHT, 0);
  roverGroup.add(sensorPod);

  const eyeMat = new THREE.MeshStandardMaterial({ color: 0x94a3b8, metalness: 0.8, roughness: 0.25 });
  const eyeGeo = new THREE.CylinderGeometry(0.008, 0.008, 0.008, 12);
  eyeGeo.rotateZ(Math.PI / 2);
  const usEyeL = new THREE.Mesh(eyeGeo, eyeMat);
  usEyeL.position.set(SENSOR_OFFSET_X + 0.009, SENSOR_HEIGHT, -0.016);
  const usEyeR = new THREE.Mesh(eyeGeo, eyeMat);
  usEyeR.position.set(SENSOR_OFFSET_X + 0.009, SENSOR_HEIGHT, 0.016);
  roverGroup.add(usEyeL, usEyeR);

  // Driven wheels (track 0.20 m -> z = -0.10 left, +0.10 right)
  const wheelGeo = new THREE.CylinderGeometry(WHEEL_RADIUS, WHEEL_RADIUS, WHEEL_WIDTH, 20);
  wheelGeo.rotateX(Math.PI / 2);
  const wheelMat = new THREE.MeshStandardMaterial({
    map: wheelTex,
    roughness: 0.88,
    metalness: 0.05,
  });
  const hubGeo = new THREE.CylinderGeometry(0.012, 0.012, WHEEL_WIDTH + 0.004, 10);
  hubGeo.rotateX(Math.PI / 2);
  const hubMat = new THREE.MeshStandardMaterial({ color: 0x94a3b8, metalness: 0.6, roughness: 0.3 });
  const spokeMat = new THREE.MeshBasicMaterial({ color: 0x38bdf8 });

  function makeWheel(zPos) {
    const wg = new THREE.Group();
    wg.position.set(0, WHEEL_RADIUS, zPos);
    const tire = new THREE.Mesh(wheelGeo, wheelMat);
    tire.castShadow = true;
    wg.add(tire);
    wg.add(new THREE.Mesh(hubGeo, hubMat));
    // Visible radial marker so rotation is obvious
    const spoke = new THREE.Mesh(new THREE.BoxGeometry(WHEEL_RADIUS * 1.4, 0.006, WHEEL_WIDTH + 0.006), spokeMat);
    wg.add(spoke);
    return wg;
  }

  const leftWheel = makeWheel(-0.10);
  const rightWheel = makeWheel(0.10);
  roverGroup.add(leftWheel, rightWheel);

  // Rear caster wheel
  const caster = new THREE.Mesh(
    new THREE.SphereGeometry(0.016, 12, 10),
    new THREE.MeshStandardMaterial({ color: 0x64748b, metalness: 0.5, roughness: 0.4 })
  );
  caster.position.set(-0.085, 0.016, 0);
  caster.castShadow = true;
  roverGroup.add(caster);

  // Standing Android phone on top
  const phoneGroup = new THREE.Group();
  phoneGroup.position.set(-0.015, 0.102, 0);
  const stand = new THREE.Mesh(
    new THREE.BoxGeometry(0.028, 0.028, 0.056),
    new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.5, metalness: 0.4 })
  );
  stand.position.set(0, 0.014, 0);
  phoneGroup.add(stand);

  const phoneBody = new THREE.Mesh(
    new THREE.BoxGeometry(0.012, 0.135, 0.068),
    new THREE.MeshStandardMaterial({ color: 0x0f172a, roughness: 0.25, metalness: 0.65 })
  );
  phoneBody.position.set(0, 0.088, 0);
  phoneBody.castShadow = true;
  phoneGroup.add(phoneBody);

  const screenGeo = new THREE.PlaneGeometry(0.06, 0.122);
  screenGeo.rotateY(Math.PI / 2);
  const phoneScreen = new THREE.Mesh(
    screenGeo,
    new THREE.MeshBasicMaterial({ map: phoneScreenTex })
  );
  phoneScreen.position.set(0.0068, 0.088, 0);
  phoneGroup.add(phoneScreen);
  roverGroup.add(phoneGroup);

  // Sensor beams (mounted in roverGroup at sensor front x = 0.11 m)
  const usConeGeo = new THREE.ConeGeometry(Math.tan(THREE.MathUtils.degToRad(14)), 1, 20, 1, true);
  usConeGeo.translate(0, -0.5, 0);
  usConeGeo.rotateZ(Math.PI / 2);
  const usConeMat = new THREE.MeshBasicMaterial({
    color: 0x22c55e,
    transparent: true,
    opacity: 0.28,
    side: THREE.DoubleSide,
    depthWrite: false,
  });
  const usCone = new THREE.Mesh(usConeGeo, usConeMat);
  usCone.position.set(SENSOR_OFFSET_X, SENSOR_HEIGHT, 0);
  usCone.visible = false;
  roverGroup.add(usCone);

  const tofGeo = new THREE.CylinderGeometry(0.004, 0.004, 1, 6);
  tofGeo.translate(0, 0.5, 0);
  tofGeo.rotateZ(-Math.PI / 2);
  const tofMat = new THREE.MeshBasicMaterial({
    color: 0x38bdf8,
    transparent: true,
    opacity: 0.9,
  });
  const tofBeam = new THREE.Mesh(tofGeo, tofMat);
  tofBeam.position.set(SENSOR_OFFSET_X, SENSOR_HEIGHT + 0.012, 0);
  tofBeam.visible = false;
  roverGroup.add(tofBeam);

  const tofDot = new THREE.Mesh(
    new THREE.SphereGeometry(0.011, 10, 8),
    new THREE.MeshBasicMaterial({ color: 0x7dd3fc })
  );
  tofDot.visible = false;
  roverGroup.add(tofDot);

  // Path trail (pre-allocated ring-like buffer)
  const trailPositions = new Float32Array(MAX_TRAIL_POINTS * 3);
  const trailGeo = new THREE.BufferGeometry();
  trailGeo.setAttribute('position', new THREE.BufferAttribute(trailPositions, 3));
  trailGeo.setDrawRange(0, 0);
  const trailMat = new THREE.LineBasicMaterial({
    color: 0x38bdf8,
    transparent: true,
    opacity: 0.78,
  });
  const trailLine = new THREE.Line(trailGeo, trailMat);
  trailLine.frustumCulled = false;
  scene.add(trailLine);

  let trailCount = 0;
  let lastTrailX = NaN;
  let lastTrailY = NaN;

  function clearTrail() {
    trailCount = 0;
    lastTrailX = NaN;
    lastTrailY = NaN;
    trailGeo.setDrawRange(0, 0);
  }

  function pushTrailPoint(x, y) {
    if (Number.isFinite(lastTrailX)) {
      const dx = x - lastTrailX;
      const dy = y - lastTrailY;
      if (dx * dx + dy * dy < TRAIL_MIN_DIST_SQ) return;
    }
    if (trailCount < MAX_TRAIL_POINTS) {
      const idx = trailCount * 3;
      trailPositions[idx] = x;
      trailPositions[idx + 1] = 0.014;
      trailPositions[idx + 2] = -y;
      trailCount += 1;
    } else {
      trailPositions.copyWithin(0, 3);
      const idx = (MAX_TRAIL_POINTS - 1) * 3;
      trailPositions[idx] = x;
      trailPositions[idx + 1] = 0.014;
      trailPositions[idx + 2] = -y;
    }
    lastTrailX = x;
    lastTrailY = y;
    trailGeo.attributes.position.needsUpdate = true;
    trailGeo.setDrawRange(0, trailCount);
  }

  // Pose interpolation state
  let hasPose = false;
  let prevPose = { x: 0.6, y: 2.0, theta: 0 };
  let targetPose = { x: 0.6, y: 2.0, theta: 0 };
  let renderPose = { x: 0.6, y: 2.0, theta: 0 };
  let lastSnapTime = performance.now();
  let lastSimT = -1;
  let currV = 0;
  let currW = 0;
  let trackWidthM = 0.20;

  let activeView = 'follow';
  let snapCamera = true;
  let lastFrameTime = performance.now();
  const tempTarget = new THREE.Vector3();
  const tempPos = new THREE.Vector3();

  function applyCameraFov() {
    const aspect = camera.aspect || 1;
    if (activeView === 'eye') {
      camera.fov = horizontalToVerticalFov(EYE_HFOV_DEG, aspect);
    } else {
      camera.fov = DEFAULT_VFOV_DEG;
    }
    camera.updateProjectionMatrix();
  }

  function positionTopCamera() {
    const W = Number(currentWorld.width) || 5;
    const D = Number(currentWorld.depth) || 4;
    const cx = W / 2;
    const cz = -D / 2;
    const vFov = THREE.MathUtils.degToRad(DEFAULT_VFOV_DEG);
    const aspect = Math.max(0.25, camera.aspect || 1);
    const fitHeight = (D * 1.18) / (2 * Math.tan(vFov / 2));
    const hFov = 2 * Math.atan(Math.tan(vFov / 2) * aspect);
    const fitWidth = (W * 1.18) / (2 * Math.tan(hFov / 2));
    const height = Math.max(fitHeight, fitWidth, 4.5);
    camera.up.set(0, 1, 0);
    camera.position.set(cx, height, cz + 0.01);
    camera.lookAt(cx, 0, cz);
  }

  function setView(name) {
    const valid = name === 'top' || name === 'follow' || name === 'eye' || name === 'free';
    if (!valid) return;
    activeView = name;
    snapCamera = true;
    phoneGroup.visible = activeView !== 'eye';
    camera.up.set(0, 1, 0);
    applyCameraFov();

    if (activeView === 'free') {
      controls.enabled = true;
      controls.target.set(renderPose.x, 0.12, -renderPose.y);
      const back = 1.6;
      camera.position.set(
        renderPose.x - Math.cos(renderPose.theta) * back,
        1.15,
        -renderPose.y + Math.sin(renderPose.theta) * back
      );
      controls.update();
    } else {
      controls.enabled = false;
      if (activeView === 'top') {
        positionTopCamera();
      }
    }
  }

  function updateCameraForView(dt) {
    if (activeView === 'free') {
      controls.update();
      return;
    }
    if (activeView === 'top') {
      return;
    }
    const cos = Math.cos(renderPose.theta);
    const sin = Math.sin(renderPose.theta);
    if (activeView === 'follow') {
      const distBack = 0.92;
      const distAhead = 0.42;
      tempPos.set(
        renderPose.x - cos * distBack,
        0.56,
        -renderPose.y + sin * distBack
      );
      tempTarget.set(
        renderPose.x + cos * distAhead,
        0.11,
        -renderPose.y - sin * distAhead
      );
      // Stay inside the room, else the wall behind the rover blocks the view.
      const margin = 0.12;
      tempPos.x = THREE.MathUtils.clamp(tempPos.x, margin, (Number(currentWorld.width) || 5) - margin);
      tempPos.z = THREE.MathUtils.clamp(tempPos.z, -(Number(currentWorld.depth) || 4) + margin, -margin);
      // Squeezed against a wall: go up and look down, so the rover always stays in view.
      const room = Math.min(1, Math.hypot(tempPos.x - renderPose.x, tempPos.z + renderPose.y) / distBack);
      tempPos.y += (1 - room) * 1.0;
      const ahead = 0.08 + (distAhead - 0.08) * room;
      tempTarget.set(renderPose.x + cos * ahead, 0.11, -renderPose.y - sin * ahead);
      // Same smoothing at any frame rate; jump straight there after a view change or reset.
      camera.position.lerp(tempPos, snapCamera ? 1 : 1 - Math.exp(-dt * 20));
      snapCamera = false;
      camera.lookAt(tempTarget);
    } else if (activeView === 'eye') {
      // Camera mounted on the standing phone, 0.20 m high
      camera.position.set(
        renderPose.x + cos * 0.02,
        EYE_HEIGHT,
        -renderPose.y - sin * 0.02
      );
      tempTarget.set(
        renderPose.x + cos * 2.0,
        EYE_HEIGHT - 0.03,
        -renderPose.y - sin * 2.0
      );
      camera.lookAt(tempTarget);
    }
  }

  function updateSensors(snapshot) {
    const sensors = snapshot?.fw?.sensors;
    const findSensor = (id) =>
      Array.isArray(sensors) ? sensors.find((s) => s.id === id) : null;

    const usInfo = findSensor('us_front');
    const usDist = snapshot?.range?.us;
    const usActive =
      Boolean(usInfo && usInfo.enabled && usInfo.status === 'ONLINE') &&
      typeof usDist === 'number' &&
      Number.isFinite(usDist) &&
      usDist > 0;

    if (usActive) {
      const clamped = Math.min(usDist, 4.0);
      usCone.visible = true;
      usCone.scale.set(clamped, clamped, clamped);
      if (usDist < 0.15) {
        usConeMat.color.setHex(0xef4444);
        usConeMat.opacity = 0.44;
      } else if (usDist < 0.45) {
        usConeMat.color.setHex(0xf59e0b);
        usConeMat.opacity = 0.36;
      } else {
        usConeMat.color.setHex(0x22c55e);
        usConeMat.opacity = 0.26;
      }
    } else {
      usCone.visible = false;
    }

    const tofInfo = findSensor('tof_front');
    const tofDist = snapshot?.range?.tof;
    const tofActive =
      Boolean(tofInfo && tofInfo.enabled && tofInfo.status === 'ONLINE') &&
      typeof tofDist === 'number' &&
      Number.isFinite(tofDist) &&
      tofDist > 0;

    if (tofActive) {
      const clamped = Math.min(tofDist, 4.0);
      tofBeam.visible = true;
      tofBeam.scale.set(clamped, 1, 1);
      tofDot.visible = true;
      tofDot.position.set(SENSOR_OFFSET_X + clamped, SENSOR_HEIGHT + 0.012, 0);
    } else {
      tofBeam.visible = false;
      tofDot.visible = false;
    }
  }

  function update(snapshot) {
    if (!snapshot || typeof snapshot !== 'object') return;

    // World rebuild only when signature changes
    if (snapshot.world) {
      const sig = worldSignature(snapshot.world);
      if (sig !== lastWorldSig) {
        const sizeChanged =
          !currentWorld ||
          snapshot.world.width !== currentWorld.width ||
          snapshot.world.depth !== currentWorld.depth;
        currentWorld = snapshot.world;
        lastWorldSig = sig;
        if (sizeChanged) {
          buildRoom(currentWorld);
          if (activeView === 'top') positionTopCamera();
        }
        rebuildObstacles(currentWorld);
      }
    }

    // Pose interpolation & jump detection
    const pose = snapshot.pose;
    if (pose && Number.isFinite(pose.x) && Number.isFinite(pose.y) && Number.isFinite(pose.theta)) {
      const timeReset = typeof snapshot.t === 'number' && lastSimT >= 0 && snapshot.t < lastSimT;
      const dist = hasPose ? Math.hypot(pose.x - targetPose.x, pose.y - targetPose.y) : 0;
      const jumped = !hasPose || timeReset || dist > JUMP_DIST;

      if (jumped) {
        prevPose = { x: pose.x, y: pose.y, theta: pose.theta };
        targetPose = { x: pose.x, y: pose.y, theta: pose.theta };
        renderPose = { x: pose.x, y: pose.y, theta: pose.theta };
        snapCamera = true;
        clearTrail();
        pushTrailPoint(pose.x, pose.y);
        hasPose = true;
      } else {
        prevPose = { x: renderPose.x, y: renderPose.y, theta: renderPose.theta };
        targetPose = { x: pose.x, y: pose.y, theta: pose.theta };
        pushTrailPoint(pose.x, pose.y);
      }
      lastSnapTime = performance.now();
      if (typeof snapshot.t === 'number') lastSimT = snapshot.t;
    }

    currV = Number(snapshot.v) || 0;
    currW = Number(snapshot.w) || 0;
    if (snapshot.fw && Number(snapshot.fw.trackWidthM) > 0) {
      trackWidthM = Number(snapshot.fw.trackWidthM);
    }

    // Collision indicator
    if (snapshot.collided) {
      haloMat.color.setHex(0xef4444);
      haloMat.opacity = 0.85;
    } else {
      haloMat.color.setHex(0x38bdf8);
      haloMat.opacity = 0.22;
    }

    updateSensors(snapshot);
  }

  function resize() {
    const w = container.clientWidth;
    const h = container.clientHeight;
    if (w <= 0 || h <= 0) return;
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    applyCameraFov();
    if (activeView === 'top') {
      positionTopCamera();
    }
  }

  renderer.domElement.addEventListener('webglcontextlost', (e) => {
    e.preventDefault();
  });

  // Initial sizing and camera
  resize();
  roverGroup.position.set(renderPose.x, 0, -renderPose.y);
  roverGroup.rotation.y = renderPose.theta;
  setView('follow');

  function animate(now) {
    requestAnimationFrame(animate);
    const dt = Math.min(0.1, Math.max(0, (now - lastFrameTime) / 1000));
    lastFrameTime = now;

    if (hasPose) {
      const alpha = Math.min(1, Math.max(0, (now - lastSnapTime) / INTERP_MS));
      renderPose.x = prevPose.x + (targetPose.x - prevPose.x) * alpha;
      renderPose.y = prevPose.y + (targetPose.y - prevPose.y) * alpha;
      renderPose.theta = lerpAngle(prevPose.theta, targetPose.theta, alpha);
      roverGroup.position.set(renderPose.x, 0, -renderPose.y);
      roverGroup.rotation.y = renderPose.theta;
    }

    // Spin left/right wheels according to linear wheel speeds
    const vL = currV - (currW * trackWidthM) / 2;
    const vR = currV + (currW * trackWidthM) / 2;
    leftWheel.rotation.z -= (vL * dt) / WHEEL_RADIUS;
    rightWheel.rotation.z -= (vR * dt) / WHEEL_RADIUS;

    updateCameraForView(dt);
    renderer.render(scene, camera);
  }

  requestAnimationFrame(animate);

  return {
    update,
    setView,
    resize,
  };
}
