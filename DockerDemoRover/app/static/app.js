// Shoprover control room: 3D view (three.js) + control of the rover over the REST API of web_bridge.py.
// All objects live in the group `world`, which uses ROS coordinates (x forward, y left, z up, metres).

import * as THREE from 'three';
import { OrbitControls } from 'three/addons/OrbitControls.js';
import { STLLoader } from 'three/addons/STLLoader.js';

const $ = (id) => document.getElementById(id);
const COLORS = {
  floor: 0x131c2e, unknown: 0x0a0f1a, wall: 0x3b4a63, wallTop: 0x5eead4,
  scan: 0xf43f5e, plan: 0x4ade80, local: 0x38bdf8, trail: 0x2dd4bf, goal: 0xfacc15,
  person: 0xfb923c, loop: 0xa78bfa, loopCurrent: 0xe9d5ff, frame: 0xc8d2de, pose: 0x38bdf8,
};
const WALL_HEIGHT = 0.6;
const LASER_HEIGHT = 0.28;
const POLL_MS = 200;
const CMD_MS = 100;

// ------------------------------------------------------------------ state
let state = null;
let connected = false;
let mapVersion = -1, costVersion = -1;
let draft = null;               // edited checkpoints (not yet sent), null = show the rover's list
let tool = null;                // 'points' | 'goal' | 'pose' | null
let camMode = 'follow';
const layers = { walls: true, scan: true, costmap: false, plan: true, local: true, trail: true, person: true, loop: true };
const robotShown = { x: 0, y: 0, yaw: 0, init: false };
let pendingMode = null;

// ------------------------------------------------------------------ three.js setup
const canvas = $('scene');
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.05;

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x070b14);
scene.fog = new THREE.Fog(0x070b14, 30, 80);

const camera = new THREE.PerspectiveCamera(50, 1, 0.05, 400);
camera.position.set(-4, 5, 5);

// pointer handling for the tools is registered before OrbitControls, so it runs first
canvas.addEventListener('pointerdown', onPointerDown);
canvas.addEventListener('pointermove', onPointerMove);
window.addEventListener('pointerup', onPointerUp);
canvas.addEventListener('contextmenu', (e) => e.preventDefault());

const controls = new OrbitControls(camera, canvas);
controls.enableDamping = true;
controls.dampingFactor = 0.08;
controls.maxPolarAngle = Math.PI * 0.49;
controls.minDistance = 1.2;
controls.maxDistance = 120;
controls.addEventListener('start', () => { if (camMode === 'top') setCam('free', false); });

scene.add(new THREE.HemisphereLight(0xbcd7ff, 0x0b1220, 1.1));
const sun = new THREE.DirectionalLight(0xffffff, 1.6);
sun.castShadow = true;
sun.shadow.mapSize.set(2048, 2048);
Object.assign(sun.shadow.camera, { left: -8, right: 8, top: 8, bottom: -8, near: 0.5, far: 40 });
sun.shadow.bias = -0.0005;
scene.add(sun, sun.target);

const world = new THREE.Group();
world.rotation.x = -Math.PI / 2;          // ROS z-up -> three.js y-up
scene.add(world);

// ground (for picking even without a map) + 1 m grid
const ground = new THREE.Mesh(new THREE.PlaneGeometry(400, 400),
  new THREE.MeshStandardMaterial({ color: 0x0a101c, roughness: 1 }));
ground.position.z = -0.01;
ground.receiveShadow = true;
world.add(ground);
const grid = new THREE.GridHelper(200, 200, 0x1e2a3f, 0x141d2e);
grid.rotation.x = Math.PI / 2;
grid.position.z = 0.002;
world.add(grid);

// ------------------------------------------------------------------ helpers
function z(obj, h) { obj.position.z = h; return obj; }

function textSprite(text, { color = '#e2e8f0', bg = 'rgba(15,22,38,0.85)', size = 0.32, border = null } = {}) {
  const c = document.createElement('canvas');
  const ctx = c.getContext('2d');
  const font = 'bold 44px ui-sans-serif, system-ui, sans-serif';
  ctx.font = font;
  const w = Math.ceil(ctx.measureText(text).width) + 40;
  c.width = w; c.height = 68;
  ctx.font = font;
  ctx.fillStyle = bg;
  ctx.beginPath(); ctx.roundRect(2, 2, w - 4, 64, 30); ctx.fill();
  if (border) { ctx.strokeStyle = border; ctx.lineWidth = 4; ctx.stroke(); }
  ctx.fillStyle = color; ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
  ctx.fillText(text, w / 2, 36);
  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  // constant size on screen (fraction of the view height), readable from near and far
  const sp = new THREE.Sprite(new THREE.SpriteMaterial({ map: tex, depthTest: false, transparent: true, sizeAttenuation: false }));
  const hScreen = size * 0.09;
  sp.scale.set(hScreen * w / 68, hScreen, 1);
  sp.renderOrder = 10;
  return sp;
}

function disposeTree(obj) {
  obj.traverse((o) => {
    o.geometry?.dispose();
    if (o.material) {
      (Array.isArray(o.material) ? o.material : [o.material]).forEach((m) => { m.map?.dispose(); m.dispose(); });
    }
  });
}

/** flat band along a polyline (thick lines that work everywhere) */
function ribbonGeometry(pts, width, closed = false) {
  const g = new THREE.BufferGeometry();
  if (!pts || pts.length < 2) return g;
  const p = closed ? [...pts, pts[0]] : pts;
  const pos = [], idx = [];
  for (let i = 0; i < p.length; i++) {
    const a = p[Math.max(i - 1, 0)], b = p[Math.min(i + 1, p.length - 1)];
    let dx = b[0] - a[0], dy = b[1] - a[1];
    const l = Math.hypot(dx, dy) || 1; dx /= l; dy /= l;
    const nx = -dy * width / 2, ny = dx * width / 2;
    pos.push(p[i][0] + nx, p[i][1] + ny, 0, p[i][0] - nx, p[i][1] - ny, 0);
    if (i > 0) { const k = i * 2; idx.push(k - 2, k - 1, k, k - 1, k + 1, k); }
  }
  g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  g.setIndex(idx);
  return g;
}

function pathLength(pts) {
  let s = 0;
  for (let i = 1; i < (pts?.length || 0); i++) s += Math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]);
  return s;
}

function shortAngle(a) { return Math.atan2(Math.sin(a), Math.cos(a)); }

// ------------------------------------------------------------------ map, walls, costmap
const mapGroup = new THREE.Group();
world.add(mapGroup);
let mapPlane = null, walls = null, costPlane = null;

function loadMap(meta) {
  const img = new Image();
  img.onload = () => {
    const w = meta.width, h = meta.height, res = meta.resolution;
    const src = document.createElement('canvas'); src.width = w; src.height = h;
    const sctx = src.getContext('2d'); sctx.drawImage(img, 0, 0);
    const data = sctx.getImageData(0, 0, w, h).data;

    // recolour for the dark theme: free = floor, unknown = dark, occupied = wall colour
    const out = sctx.createImageData(w, h);
    const floor = new THREE.Color(COLORS.floor), unk = new THREE.Color(COLORS.unknown), wall = new THREE.Color(COLORS.wall);
    const runs = [];
    for (let r = 0; r < h; r++) {
      let start = -1;
      for (let c = 0; c <= w; c++) {
        const v = c < w ? data[(r * w + c) * 4] : 255;
        const occ = c < w && v < 100;
        if (c < w) {
          const col = occ ? wall : (v > 230 ? floor : unk);
          const k = (r * w + c) * 4;
          out.data[k] = col.r * 255; out.data[k + 1] = col.g * 255; out.data[k + 2] = col.b * 255; out.data[k + 3] = 255;
        }
        if (occ && start < 0) start = c;
        if (!occ && start >= 0) { runs.push([r, start, c - 1]); start = -1; }
      }
    }
    sctx.putImageData(out, 0, 0);

    if (mapPlane) { mapGroup.remove(mapPlane); disposeTree(mapPlane); }
    if (walls) { mapGroup.remove(walls); disposeTree(walls); }

    const tex = new THREE.CanvasTexture(src);
    tex.colorSpace = THREE.SRGBColorSpace;
    tex.magFilter = THREE.NearestFilter;
    tex.anisotropy = renderer.capabilities.getMaxAnisotropy();
    mapPlane = new THREE.Mesh(new THREE.PlaneGeometry(w * res, h * res),
      new THREE.MeshStandardMaterial({ map: tex, roughness: 0.95, metalness: 0 }));
    mapPlane.position.set(w * res / 2, h * res / 2, 0);
    mapPlane.receiveShadow = true;
    mapGroup.add(mapPlane);

    // walls: one box per run of occupied cells in a row
    const geo = new THREE.BoxGeometry(1, 1, 1);
    const mat = new THREE.MeshStandardMaterial({ color: COLORS.wall, roughness: 0.6, metalness: 0.1 });
    walls = new THREE.InstancedMesh(geo, mat, Math.max(runs.length, 1));
    const m = new THREE.Matrix4(), q = new THREE.Quaternion(), s = new THREE.Vector3(), p = new THREE.Vector3();
    runs.forEach(([r, c0, c1], i) => {
      const y = (h - 1 - r + 0.5) * res;
      p.set((c0 + c1 + 1) / 2 * res, y, WALL_HEIGHT / 2);
      s.set((c1 - c0 + 1) * res, res, WALL_HEIGHT);
      walls.setMatrixAt(i, m.compose(p, q, s));
    });
    walls.count = runs.length;
    walls.castShadow = true; walls.receiveShadow = true;
    walls.visible = layers.walls;
    mapGroup.add(walls);

    mapGroup.position.set(meta.origin[0], meta.origin[1], 0);
    mapGroup.rotation.z = meta.origin[2] || 0;
    if (!robotShown.init) setCam(camMode, true);
  };
  img.src = `/api/map.png?v=${meta.version}`;
}

function loadCostmap(meta) {
  const loader = new THREE.TextureLoader();
  loader.load(`/api/costmap.png?v=${meta.version}`, (tex) => {
    tex.colorSpace = THREE.SRGBColorSpace;
    tex.magFilter = THREE.NearestFilter;
    if (!costPlane) {
      costPlane = new THREE.Mesh(new THREE.PlaneGeometry(1, 1),
        new THREE.MeshBasicMaterial({ transparent: true, depthWrite: false, opacity: 0.85 }));
      costPlane.renderOrder = 1;
      world.add(costPlane);
    }
    costPlane.material.map?.dispose();
    costPlane.material.map = tex;
    costPlane.material.needsUpdate = true;
    const w = meta.width * meta.resolution, h = meta.height * meta.resolution;
    costPlane.scale.set(w, h, 1);
    const c = Math.cos(meta.origin[2] || 0), s = Math.sin(meta.origin[2] || 0);
    costPlane.position.set(meta.origin[0] + c * w / 2 - s * h / 2, meta.origin[1] + s * w / 2 + c * h / 2, 0.015);
    costPlane.rotation.z = meta.origin[2] || 0;
    costPlane.visible = layers.costmap;
  });
}

// ------------------------------------------------------------------ rover model
const rover = new THREE.Group();
world.add(rover);
const roverBody = new THREE.Group();
rover.add(roverBody);
const anchorGlows = [];

function buildRover(footprint) {
  const metal = new THREE.MeshStandardMaterial({ color: COLORS.frame, metalness: 0.35, roughness: 0.38 });
  const rubber = new THREE.MeshStandardMaterial({ color: 0x1a1d24, roughness: 0.85 });
  const hub = new THREE.MeshStandardMaterial({ color: 0x9aa4b2, metalness: 0.4, roughness: 0.35 });
  const dark = new THREE.MeshStandardMaterial({ color: 0x111827, roughness: 0.6, metalness: 0.2 });
  const deck = new THREE.MeshStandardMaterial({ color: 0x8b6a45, roughness: 0.8 });
  const FRAME_Z = 0.11;

  const loader = new STLLoader();
  loader.load('models/rover_frame.stl', (geo) => {
    geo.computeBoundingBox();
    const bb = geo.boundingBox;
    // STL in mm, z up, x = length: centre it on base_link, bottom at FRAME_Z
    geo.translate(-(bb.min.x + bb.max.x) / 2, -(bb.min.y + bb.max.y) / 2, -bb.min.z);
    geo.scale(0.001, 0.001, 0.001);
    // The STL holds aluminium profiles, floor plates and the side walls of the basket.
    // Big triangles are plates/walls: split them off so each gets its own material.
    const pos = geo.attributes.position.array;
    const parts = { profile: [], deck: [], wall: [] };
    const a = new THREE.Vector3(), b = new THREE.Vector3(), c = new THREE.Vector3(), n = new THREE.Vector3();
    for (let i = 0; i < pos.length; i += 9) {
      a.fromArray(pos, i); b.fromArray(pos, i + 3); c.fromArray(pos, i + 6);
      n.crossVectors(b.clone().sub(a), c.clone().sub(a));
      const area = n.length() / 2;                    // m²
      const kind = area < 0.06 ? 'profile' : Math.abs(n.normalize().z) > 0.9 ? 'deck' : 'wall';
      for (let k = 0; k < 9; k++) parts[kind].push(pos[i + k]);
    }
    const glass = new THREE.MeshStandardMaterial({ color: 0x7dd3fc, transparent: true, opacity: 0.16,
      roughness: 0.1, metalness: 0, side: THREE.DoubleSide, depthWrite: false });
    const mats = { profile: metal, deck, wall: glass };
    for (const [kind, arr] of Object.entries(parts)) {
      if (!arr.length) continue;
      const g = new THREE.BufferGeometry();
      g.setAttribute('position', new THREE.Float32BufferAttribute(arr, 3));
      g.computeVertexNormals();
      const mesh = new THREE.Mesh(g, mats[kind]);
      mesh.position.z = FRAME_Z;
      mesh.castShadow = kind !== 'wall';
      mesh.receiveShadow = true;
      roverBody.add(mesh);
      if (kind !== 'deck') {
        const edges = new THREE.LineSegments(new THREE.EdgesGeometry(g, 30),
          new THREE.LineBasicMaterial({ color: kind === 'wall' ? 0x7dd3fc : 0x334155, transparent: true, opacity: kind === 'wall' ? 0.5 : 0.6 }));
        edges.position.z = FRAME_Z;
        roverBody.add(edges);
      }
    }
  }, undefined, () => {
    // fallback without the STL: a simple box frame
    const box = new THREE.Mesh(new THREE.BoxGeometry(1.0, 0.66, 0.12), metal);
    box.position.z = FRAME_Z + 0.06; box.castShadow = true; roverBody.add(box);
  });

  // hub motors (6.5") in the middle, casters at the corners
  for (const side of [-1, 1]) {
    const wheel = new THREE.Group();
    const tyre = new THREE.Mesh(new THREE.CylinderGeometry(0.0825, 0.0825, 0.055, 40), rubber);
    const rim = new THREE.Mesh(new THREE.CylinderGeometry(0.055, 0.055, 0.058, 32), hub);
    wheel.add(tyre, rim);
    wheel.position.set(0, side * 0.37, 0.0825);
    tyre.castShadow = true;
    wheel.userData.spin = true;
    roverBody.add(wheel);
  }
  for (const [x, y] of [[0.42, 0.26], [0.42, -0.26], [-0.42, 0.26], [-0.42, -0.26]]) {
    const caster = new THREE.Mesh(new THREE.CylinderGeometry(0.035, 0.035, 0.025, 20), rubber);
    caster.position.set(x, y, 0.035);
    const fork = new THREE.Mesh(new THREE.BoxGeometry(0.03, 0.04, 0.06), hub);
    fork.position.set(x, y, 0.08);
    caster.castShadow = true;
    roverBody.add(caster, fork);
  }

  // RPLIDAR on the front (laser frame at x = 0.35)
  const lidar = new THREE.Group();
  const base = new THREE.Mesh(new THREE.BoxGeometry(0.1, 0.1, 0.04), dark);
  base.position.z = 0.02;
  const head = new THREE.Mesh(new THREE.CylinderGeometry(0.035, 0.035, 0.035, 32), dark);
  head.rotation.x = Math.PI / 2; head.position.z = 0.058;
  const ring = new THREE.Mesh(new THREE.TorusGeometry(0.036, 0.004, 8, 40),
    new THREE.MeshBasicMaterial({ color: COLORS.scan }));
  ring.position.z = 0.058;
  lidar.add(base, head, ring);
  lidar.position.set(0.35, 0, FRAME_Z + 0.045);
  lidar.userData.ring = ring;
  roverBody.add(lidar);
  rover.userData.lidar = lidar;

  // Raspberry Pi box + battery
  const pi = new THREE.Mesh(new THREE.BoxGeometry(0.1, 0.07, 0.035), new THREE.MeshStandardMaterial({ color: 0x0f766e, roughness: 0.5 }));
  pi.position.set(-0.1, 0.12, FRAME_Z + 0.06); pi.castShadow = true;
  const battery = new THREE.Mesh(new THREE.BoxGeometry(0.36, 0.1, 0.09), dark);
  battery.position.set(-0.15, -0.12, FRAME_Z + 0.09); battery.castShadow = true;
  roverBody.add(pi, battery);

  // UWB anchors on the posts (positions as in uwb.launch.py)
  const anchors = [[0.52, -0.255], [0.52, 0.255], [-0.52, -0.18]];
  loader.load('models/uwb_shell.stl', (geo) => {
    geo.computeBoundingBox();
    const bb = geo.boundingBox;
    geo.translate(-(bb.min.x + bb.max.x) / 2, -(bb.min.y + bb.max.y) / 2, -bb.min.z);
    geo.scale(0.001, 0.001, 0.001);
    geo.computeVertexNormals();
    const shellMat = new THREE.MeshStandardMaterial({ color: 0xf1f5f9, roughness: 0.5 });
    for (const [x, y] of anchors) {
      const shell = new THREE.Mesh(geo, shellMat);
      shell.position.set(Math.sign(x) * 0.47, Math.sign(y) * 0.30, FRAME_Z + 0.735);
      shell.castShadow = true;
      roverBody.add(shell);
    }
  });
  for (const [x, y] of anchors) {
    const glow = new THREE.Mesh(new THREE.SphereGeometry(0.018, 16, 12),
      new THREE.MeshBasicMaterial({ color: COLORS.person, transparent: true, opacity: 0.9 }));
    glow.position.set(Math.sign(x) * 0.47, Math.sign(y) * 0.30, FRAME_Z + 0.78);
    roverBody.add(glow);
    anchorGlows.push(glow);
  }

  // footprint (Nav2) + heading arrow on the floor
  const fp = footprint || { length: 1.02, width: 0.62 };
  const fpLine = new THREE.LineLoop(new THREE.BufferGeometry().setFromPoints([
    new THREE.Vector3(fp.length / 2, fp.width / 2, 0), new THREE.Vector3(-fp.length / 2, fp.width / 2, 0),
    new THREE.Vector3(-fp.length / 2, -fp.width / 2, 0), new THREE.Vector3(fp.length / 2, -fp.width / 2, 0)]),
  new THREE.LineBasicMaterial({ color: COLORS.trail, transparent: true, opacity: 0.8 }));
  fpLine.position.z = 0.012;
  rover.add(fpLine);
  const glowTex = radialTexture('rgba(45,212,191,0.55)');
  const shadowGlow = new THREE.Mesh(new THREE.PlaneGeometry(2.0, 1.5),
    new THREE.MeshBasicMaterial({ map: glowTex, transparent: true, depthWrite: false }));
  shadowGlow.position.z = 0.008;
  rover.add(shadowGlow);
  const arrowShape = new THREE.Shape();
  arrowShape.moveTo(0.0, -0.12); arrowShape.lineTo(0.22, 0); arrowShape.lineTo(0.0, 0.12); arrowShape.lineTo(0.05, 0);
  const arrow = new THREE.Mesh(new THREE.ShapeGeometry(arrowShape),
    new THREE.MeshBasicMaterial({ color: COLORS.trail, transparent: true, opacity: 0.9 }));
  arrow.position.set(fp.length / 2 + 0.08, 0, 0.012);
  rover.add(arrow);
}

function radialTexture(inner) {
  const c = document.createElement('canvas'); c.width = c.height = 128;
  const ctx = c.getContext('2d');
  const g = ctx.createRadialGradient(64, 64, 4, 64, 64, 64);
  g.addColorStop(0, inner); g.addColorStop(1, 'rgba(0,0,0,0)');
  ctx.fillStyle = g; ctx.fillRect(0, 0, 128, 128);
  const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace;
  return t;
}

// ------------------------------------------------------------------ dynamic objects
const scanGeo = new THREE.BufferGeometry();
const scanPts = new THREE.Points(scanGeo, new THREE.PointsMaterial({
  color: COLORS.scan, size: 0.09, sizeAttenuation: true, transparent: true, opacity: 0.95, depthTest: false,
  map: radialTexture('rgba(255,255,255,1)'), depthWrite: false }));
scanPts.position.z = LASER_HEIGHT;
scanPts.renderOrder = 5;
world.add(scanPts);

function ribbonMesh(color, opacity, h) {
  const m = new THREE.Mesh(new THREE.BufferGeometry(),
    new THREE.MeshBasicMaterial({ color, transparent: true, opacity, depthWrite: false, side: THREE.DoubleSide }));
  m.position.z = h; m.renderOrder = 2;
  world.add(m);
  return m;
}
const planMesh = ribbonMesh(COLORS.plan, 0.85, 0.025);
const localMesh = ribbonMesh(COLORS.local, 0.95, 0.03);
const trailMesh = ribbonMesh(COLORS.trail, 0.28, 0.02);
const loopLine = ribbonMesh(COLORS.loop, 0.35, 0.018);

// goal flag
const goal = new THREE.Group();
{
  const pole = new THREE.Mesh(new THREE.CylinderGeometry(0.015, 0.015, 0.9, 12), new THREE.MeshStandardMaterial({ color: 0xe5e7eb }));
  pole.rotation.x = Math.PI / 2; pole.position.z = 0.45;
  const flagShape = new THREE.Shape(); flagShape.moveTo(0, 0); flagShape.lineTo(0.32, 0.11); flagShape.lineTo(0, 0.22);
  const flag = new THREE.Mesh(new THREE.ShapeGeometry(flagShape),
    new THREE.MeshStandardMaterial({ color: COLORS.goal, emissive: COLORS.goal, emissiveIntensity: 0.4, side: THREE.DoubleSide }));
  flag.rotation.x = Math.PI / 2; flag.position.set(0, 0, 0.66);
  const ring = new THREE.Mesh(new THREE.RingGeometry(0.22, 0.27, 40),
    new THREE.MeshBasicMaterial({ color: COLORS.goal, transparent: true, opacity: 0.7, side: THREE.DoubleSide }));
  ring.position.z = 0.02;
  pole.castShadow = flag.castShadow = true;
  goal.add(pole, flag, ring);
  goal.userData.ring = ring;
  goal.visible = false;
  world.add(goal);
}

// person with UWB tag
const person = new THREE.Group();
{
  const mat = new THREE.MeshStandardMaterial({ color: COLORS.person, roughness: 0.5, emissive: COLORS.person, emissiveIntensity: 0.15 });
  const body = new THREE.Mesh(new THREE.CapsuleGeometry(0.16, 0.85, 6, 16), mat);
  body.rotation.x = Math.PI / 2; body.position.z = 0.6;
  const head = new THREE.Mesh(new THREE.SphereGeometry(0.12, 24, 16), mat);
  head.position.z = 1.32;
  const tag = new THREE.Mesh(new THREE.BoxGeometry(0.06, 0.04, 0.08), new THREE.MeshBasicMaterial({ color: 0xffffff }));
  tag.position.set(0.17, 0, 0.95);
  body.castShadow = head.castShadow = true;
  const pulse = new THREE.Mesh(new THREE.RingGeometry(0.3, 0.34, 48),
    new THREE.MeshBasicMaterial({ color: COLORS.person, transparent: true, opacity: 0.6, side: THREE.DoubleSide, depthWrite: false }));
  pulse.position.z = 0.02;
  person.add(body, head, tag, pulse);
  person.userData.pulse = pulse;
  person.visible = false;
  world.add(person);
}
const personLabel = textSprite('Person', { color: '#fed7aa' });
personLabel.position.z = 1.75;
person.add(personLabel);
const tether = new THREE.Line(new THREE.BufferGeometry(),
  new THREE.LineDashedMaterial({ color: COLORS.person, dashSize: 0.15, gapSize: 0.1, transparent: true, opacity: 0.8 }));
tether.position.z = 0.04;
world.add(tether);

// checkpoints
const pinGroup = new THREE.Group();
world.add(pinGroup);
let pinSignature = '';

function pinObject(i, name, current, editing) {
  const g = new THREE.Group();
  const color = current ? COLORS.loopCurrent : COLORS.loop;
  const mat = new THREE.MeshStandardMaterial({ color, emissive: color, emissiveIntensity: current ? 0.7 : 0.35, roughness: 0.4 });
  const stem = new THREE.Mesh(new THREE.CylinderGeometry(0.02, 0.02, 0.7, 10), mat);
  stem.rotation.x = Math.PI / 2; stem.position.z = 0.35;
  const head = new THREE.Mesh(new THREE.SphereGeometry(0.09, 20, 14), mat);
  head.position.z = 0.75;
  const disc = new THREE.Mesh(new THREE.CircleGeometry(0.28, 40),
    new THREE.MeshBasicMaterial({ color, transparent: true, opacity: editing ? 0.18 : 0.28, depthWrite: false }));
  disc.position.z = 0.014;
  const ring = new THREE.Mesh(new THREE.RingGeometry(0.26, 0.3, 40),
    new THREE.MeshBasicMaterial({ color, transparent: true, opacity: 0.9, side: THREE.DoubleSide, depthWrite: false }));
  ring.position.z = 0.016;
  stem.castShadow = head.castShadow = true;
  const label = textSprite(`${i + 1}  ${name}`, { color: current ? '#1e1b4b' : '#ede9fe',
    bg: current ? 'rgba(233,213,255,0.95)' : 'rgba(46,16,101,0.85)', size: 0.26,
    border: editing ? 'rgba(250,204,21,0.9)' : null });
  label.position.z = 1.05;
  g.add(stem, head, disc, ring, label);
  g.userData = { index: i, ring, current };
  return g;
}

// tool preview (goal / start pose arrow)
const preview = new THREE.Group();
{
  const shape = new THREE.Shape();
  shape.moveTo(0, -0.08); shape.lineTo(0.55, -0.08); shape.lineTo(0.55, -0.18); shape.lineTo(0.85, 0);
  shape.lineTo(0.55, 0.18); shape.lineTo(0.55, 0.08); shape.lineTo(0, 0.08);
  const arrow = new THREE.Mesh(new THREE.ShapeGeometry(shape),
    new THREE.MeshBasicMaterial({ color: COLORS.goal, transparent: true, opacity: 0.85, side: THREE.DoubleSide, depthWrite: false }));
  arrow.position.z = 0.04;
  const dot = new THREE.Mesh(new THREE.CircleGeometry(0.12, 32), arrow.material);
  dot.position.z = 0.04;
  preview.add(arrow, dot);
  preview.visible = false;
  world.add(preview);
}

// ------------------------------------------------------------------ apply state to the scene
function updateScene(s) {
  const r = s.robot;
  if (r) {
    if (!robotShown.init) { Object.assign(robotShown, { x: r.x, y: r.y, yaw: r.yaw, init: true }); setCam(camMode, true); }
    rover.visible = true;
  } else {
    rover.visible = false;
  }

  // scan
  if (s.scan && layers.scan) {
    const arr = new Float32Array(s.scan.length * 3);
    s.scan.forEach((p, i) => { arr[i * 3] = p[0]; arr[i * 3 + 1] = p[1]; });
    scanGeo.setAttribute('position', new THREE.BufferAttribute(arr, 3));
    scanGeo.computeBoundingSphere();
    scanPts.visible = true;
  } else {
    scanPts.visible = false;
  }

  setRibbon(planMesh, layers.plan ? s.plan : null, 0.07);
  setRibbon(localMesh, layers.local ? s.local_plan : null, 0.11);
  setRibbon(trailMesh, layers.trail ? s.trail : null, 0.05);

  // goal
  goal.visible = !!s.goal && ['aktiv', 'angenommen'].includes(s.nav_status);
  if (s.goal) { goal.position.set(s.goal.x, s.goal.y, 0); goal.rotation.z = s.goal.yaw || 0; }

  // person
  person.visible = !!s.tag && layers.person;
  if (s.tag) {
    person.position.set(s.tag.x, s.tag.y, 0);
    if (s.tag.dist != null && person.userData.lastDist !== s.tag.dist.toFixed(1)) {
      person.userData.lastDist = s.tag.dist.toFixed(1);
      const fresh = textSprite(`Person · ${s.tag.dist.toFixed(1)} m`, { color: '#fed7aa' });
      personLabel.material.map?.dispose();
      personLabel.material.dispose();
      personLabel.material = fresh.material;
      personLabel.scale.copy(fresh.scale);
    }
  }
  tether.visible = person.visible && !!r;
  if (tether.visible) {
    tether.geometry.setFromPoints([new THREE.Vector3(r.x, r.y, 0), new THREE.Vector3(s.tag.x, s.tag.y, 0)]);
    tether.computeLineDistances();
  }

  updatePins();
}

function setRibbon(mesh, pts, width) {
  mesh.geometry.dispose();
  mesh.geometry = ribbonGeometry(pts, width);
  mesh.visible = !!pts && pts.length > 1;
}

function currentPoints() {
  if (draft) return draft;
  return (state?.loop?.items || (state?.loop?.points || []).map((p, i) => ({ name: `P${i + 1}`, x: p[0], y: p[1] })));
}

function updatePins(force = false) {
  const pts = layers.loop ? currentPoints() : [];
  const cur = draft ? null : state?.loop?.current;
  const sig = JSON.stringify([pts.map((p) => [p.name, p.x.toFixed(3), p.y.toFixed(3)]), cur, !!draft]);
  if (sig === pinSignature && !force) return;
  pinSignature = sig;
  pinGroup.children.slice().forEach((c) => { pinGroup.remove(c); disposeTree(c); });
  pts.forEach((p, i) => {
    const pin = pinObject(i, p.name, i === cur, !!draft);
    pin.position.set(p.x, p.y, 0);
    pinGroup.add(pin);
  });
  loopLine.geometry.dispose();
  loopLine.geometry = ribbonGeometry(pts.map((p) => [p.x, p.y]), 0.05, pts.length > 2);
  loopLine.visible = pts.length > 1;
  renderPointList();
}

// ------------------------------------------------------------------ camera
function setCam(mode, jump) {
  camMode = mode;
  document.querySelectorAll('#camera button').forEach((b) => b.classList.toggle('on', b.dataset.cam === mode));
  const target = robotShown.init ? toThree(robotShown.x, robotShown.y) : mapCenter();
  if (mode === 'top') {
    const c = mapCenter();
    const span = state?.map ? Math.max(state.map.width, state.map.height) * state.map.resolution : 20;
    controls.target.copy(c);
    camera.position.set(c.x, span * 1.05, c.z + 0.01);
  } else if (mode === 'follow' && jump) {
    controls.target.copy(target);
    const back = new THREE.Vector3(-Math.cos(robotShown.yaw), 0, Math.sin(robotShown.yaw)).multiplyScalar(5.5);
    camera.position.copy(target).add(back).add(new THREE.Vector3(0, 4.2, 0));
  }
  controls.update();
}

function toThree(x, y, h = 0) { return new THREE.Vector3(x, h, -y); }

function mapCenter() {
  const m = state?.map;
  if (!m) return new THREE.Vector3();
  return toThree(m.origin[0] + m.width * m.resolution / 2, m.origin[1] + m.height * m.resolution / 2);
}

document.querySelectorAll('#camera button').forEach((b) => b.addEventListener('click', () => setCam(b.dataset.cam, true)));

// ------------------------------------------------------------------ picking + tools
const raycaster = new THREE.Raycaster();
const ndc = new THREE.Vector2();
let drag = null;     // {kind: 'pin'|'arrow'|'click', index, start: [x,y], sx, sy}

function pick(e, objects) {
  const rect = canvas.getBoundingClientRect();
  ndc.set(((e.clientX - rect.left) / rect.width) * 2 - 1, -((e.clientY - rect.top) / rect.height) * 2 + 1);
  raycaster.setFromCamera(ndc, camera);
  return raycaster.intersectObjects(objects, true);
}

function groundPoint(e) {
  const hit = pick(e, [ground])[0];
  if (!hit) return null;
  const local = world.worldToLocal(hit.point.clone());
  return [local.x, local.y];
}

function pinAt(e) {
  const hit = pick(e, pinGroup.children)[0];
  if (!hit) return null;
  let o = hit.object;
  while (o && o.parent !== pinGroup) o = o.parent;
  return o ? o.userData.index : null;
}

function onPointerDown(e) {
  if (e.button !== 0 || !tool) return;
  const g = groundPoint(e);
  if (!g) return;
  if (tool === 'points') {
    const idx = pinAt(e);
    if (idx != null) {
      startDraft();
      drag = { kind: 'pin', index: idx };
      controls.enabled = false;
      canvas.style.cursor = 'grabbing';
    } else {
      drag = { kind: 'click', start: g, sx: e.clientX, sy: e.clientY };
    }
  } else {
    drag = { kind: 'arrow', start: g };
    controls.enabled = false;
    preview.position.set(g[0], g[1], 0); preview.rotation.z = 0; preview.visible = true;
  }
}

function onPointerMove(e) {
  if (!drag) {
    if (tool === 'points') canvas.style.cursor = pinAt(e) != null ? 'grab' : 'crosshair';
    return;
  }
  const g = groundPoint(e);
  if (!g) return;
  if (drag.kind === 'pin') {
    draft[drag.index].x = g[0]; draft[drag.index].y = g[1];
    updatePins(true); markDirty();
  } else if (drag.kind === 'arrow') {
    const dx = g[0] - drag.start[0], dy = g[1] - drag.start[1];
    if (Math.hypot(dx, dy) > 0.05) preview.rotation.z = Math.atan2(dy, dx);
  }
}

function onPointerUp(e) {
  if (!drag) return;
  const d = drag; drag = null;
  controls.enabled = true;
  if (d.kind === 'pin') { canvas.style.cursor = 'grab'; return; }
  if (d.kind === 'click') {
    if (Math.hypot(e.clientX - d.sx, e.clientY - d.sy) < 6) {
      startDraft();
      draft.push({ name: `P${draft.length + 1}`, x: d.start[0], y: d.start[1] });
      updatePins(true); markDirty();
    }
    return;
  }
  if (d.kind === 'arrow') {
    const yaw = preview.rotation.z;
    preview.visible = false;
    const body = { x: d.start[0], y: d.start[1], yaw };
    if (tool === 'goal') {
      post('/api/goal', body, 'Ziel gesendet – Nav2 fährt hin');
    } else {
      post('/api/initialpose', body, 'Startpose gesetzt');
      robotShown.init = false;
    }
    setTool(null);
  }
}

function setTool(t) {
  tool = tool === t ? null : t;
  document.querySelectorAll('.tool').forEach((b) => b.classList.toggle('on', b.dataset.tool === tool));
  canvas.style.cursor = tool ? 'crosshair' : '';
  const hint = $('hint');
  const text = {
    points: '<b>Punkte setzen:</b> auf den Boden klicken = neuer Punkt · Punkt ziehen = verschieben',
    goal: '<b>Ziel:</b> auf den Boden klicken und in Fahrtrichtung ziehen',
    pose: '<b>Startpose:</b> wo steht der Rover wirklich? Klicken und in Blickrichtung ziehen',
  }[tool];
  hint.innerHTML = text || '';
  hint.classList.toggle('show', !!text);
}
document.querySelectorAll('.tool').forEach((b) => b.addEventListener('click', () => setTool(b.dataset.tool)));

// ------------------------------------------------------------------ checkpoints editing
function startDraft() {
  if (!draft) draft = currentPoints().map((p) => ({ ...p }));
}

function markDirty() {
  const dirty = !!draft;
  $('loop-dirty').classList.toggle('hidden', !dirty);
  $('btn-save').disabled = !dirty;
  $('btn-revert').disabled = !dirty;
}

function renderPointList() {
  const list = $('points');
  const pts = currentPoints();
  const cur = draft ? null : state?.loop?.current;
  // keep focus while typing a name
  const focused = document.activeElement?.closest?.('#points li')?.dataset.index;
  if (focused != null && list.children.length === pts.length) {
    pts.forEach((p, i) => {
      const li = list.children[i];
      li.classList.toggle('current', i === cur);
      li.querySelector('.xy').textContent = `${p.x.toFixed(1)}, ${p.y.toFixed(1)}`;
    });
    return;
  }
  list.innerHTML = '';
  pts.forEach((p, i) => {
    const li = document.createElement('li');
    li.dataset.index = i;
    li.classList.toggle('current', i === cur);
    li.innerHTML = `<span class="num">${i + 1}</span><input value="" aria-label="Name"><span class="xy"></span><button class="del" title="Löschen">✕</button>`;
    const input = li.querySelector('input');
    input.value = p.name;
    li.querySelector('.xy').textContent = `${p.x.toFixed(1)}, ${p.y.toFixed(1)}`;
    input.addEventListener('input', () => { startDraft(); draft[i].name = input.value || `P${i + 1}`; markDirty(); });
    input.addEventListener('change', () => updatePins(true));
    input.addEventListener('keydown', (e) => { if (e.key === 'Enter') input.blur(); e.stopPropagation(); });
    li.querySelector('.del').addEventListener('click', () => { startDraft(); draft.splice(i, 1); updatePins(true); markDirty(); });
    list.appendChild(li);
  });
  $('points-empty').classList.toggle('hidden', pts.length > 0);
}

$('btn-clear').addEventListener('click', () => {
  if (!currentPoints().length) return;
  draft = []; updatePins(true); markDirty();
});
$('btn-revert').addEventListener('click', () => { draft = null; updatePins(true); markDirty(); });
$('btn-save').addEventListener('click', async () => {
  if (!draft) return;
  if (state && state.frame !== 'map') return toast('Erst Startpose setzen: Rover ist nicht lokalisiert', true);
  const ok = await post('/api/checkpoints', { points: draft }, `${draft.length} Checkpoints gesendet und gespeichert`);
  if (ok) { draft = null; markDirty(); updatePins(true); }
});
$('btn-loop').addEventListener('click', async () => {
  const running = state?.loop?.running && state?.rover_mode?.mode === 'loop';
  if (running) return post('/api/mode', { mode: 'idle' }, 'Loop angehalten');
  if (draft) {
    const ok = await post('/api/checkpoints', { points: draft }, 'Checkpoints gesendet');
    if (!ok) return;
    draft = null; markDirty();
  }
  if (currentPoints().length < 2) return toast('Mindestens 2 Checkpoints nötig', true);
  setMode('loop');
});

// ------------------------------------------------------------------ modes + stop
async function setMode(mode) {
  const body = { mode };
  if (mode === 'uwb') body.follow_mode = $('follow-mode').value;
  pendingMode = mode;
  renderModes();
  const names = { idle: 'Stopp', manual: 'Manuell', uwb: 'UWB folgen', loop: 'Loop' };
  const ok = await post('/api/mode', body, `Modus: ${names[mode]}`);
  if (!ok) { pendingMode = null; renderModes(); }
}
document.querySelectorAll('#modes button').forEach((b) => b.addEventListener('click', () => setMode(b.dataset.mode)));
$('follow-mode').addEventListener('change', () => { if (state?.rover_mode?.mode === 'uwb') setMode('uwb'); });

async function emergencyStop() {
  joyCmd = { vx: 0, wz: 0 }; keys.clear();
  await post('/api/stop', {}, 'STOPP – alles angehalten');
}
$('btn-stop').addEventListener('click', emergencyStop);

function renderModes() {
  const rm = state?.rover_mode;
  const mode = rm?.mode;
  if (pendingMode && pendingMode === mode) pendingMode = null;
  document.querySelectorAll('#modes button').forEach((b) => {
    b.classList.toggle('on', b.dataset.mode === mode);
    b.classList.toggle('pending', b.dataset.mode === pendingMode);
  });
  $('uwb-opts').classList.toggle('hidden', mode !== 'uwb' && pendingMode !== 'uwb');
  if (rm?.follow_mode && document.activeElement !== $('follow-mode')) $('follow-mode').value = rm.follow_mode;
  const states = { starting: 'startet …', running: 'aktiv', stopping: 'wird beendet …', error: 'Fehler' };
  $('mode-detail').textContent = rm
    ? `${states[rm.state] || rm.state || ''}${rm.detail ? ' · ' + rm.detail : ''}`
    : 'Kein mode_manager gefunden – auf dem Rover „ros2 launch controller_package rover_control.launch.py“ starten. Manuelles Fahren geht trotzdem.';
  const badge = $('b-mode');
  const names = { idle: 'Stopp', manual: 'Manuell', uwb: 'UWB folgen', loop: 'Loop' };
  badge.textContent = mode ? `Modus: ${names[mode] || mode}` : 'Modus –';
  badge.className = 'badge ' + (rm?.state === 'error' ? 'bad' : mode && mode !== 'idle' ? 'mode' : '');
  const manual = mode === 'manual' || (!rm && connected);
  $('joy-wrap').classList.toggle('hidden', !manual);
}

// ------------------------------------------------------------------ manual driving (joystick + keys)
let joyCmd = { vx: 0, wz: 0 };
const keys = new Set();
let lastSent = { vx: 0, wz: 0 };
{
  const joy = $('joy'), knob = $('knob');
  let active = null;
  const move = (e) => {
    const r = joy.getBoundingClientRect();
    const R = r.width / 2;
    let dx = e.clientX - (r.left + R), dy = e.clientY - (r.top + R);
    const l = Math.hypot(dx, dy);
    if (l > R) { dx *= R / l; dy *= R / l; }
    knob.style.transform = `translate(${dx}px, ${dy}px)`;
    const lim = state?.limits || { vx: 0.5, wz: 1.0 };
    const fy = -dy / R, fx = -dx / R;
    joyCmd = { vx: Math.abs(fy) < 0.08 ? 0 : fy * lim.vx, wz: Math.abs(fx) < 0.08 ? 0 : fx * lim.wz };
  };
  joy.addEventListener('pointerdown', (e) => { active = e.pointerId; joy.setPointerCapture(e.pointerId); joy.classList.add('active'); move(e); });
  joy.addEventListener('pointermove', (e) => { if (e.pointerId === active) move(e); });
  const end = (e) => {
    if (e.pointerId !== active) return;
    active = null; joy.classList.remove('active');
    knob.style.transform = ''; joyCmd = { vx: 0, wz: 0 };
  };
  joy.addEventListener('pointerup', end);
  joy.addEventListener('pointercancel', end);
}

const KEYMAP = { KeyW: 'f', ArrowUp: 'f', KeyS: 'b', ArrowDown: 'b', KeyA: 'l', ArrowLeft: 'l', KeyD: 'r', ArrowRight: 'r' };
window.addEventListener('keydown', (e) => {
  if (!$('settings').classList.contains('hidden')) {
    if (e.code === 'Escape') closeSettings();
    return;
  }
  if (e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT' || e.target.tagName === 'TEXTAREA') return;
  if (e.code === 'Space' || e.code === 'Escape') {
    e.preventDefault();
    if (e.code === 'Escape' && tool) return setTool(null);
    return emergencyStop();
  }
  if (KEYMAP[e.code] && state?.rover_mode?.mode === 'manual') { keys.add(KEYMAP[e.code]); e.preventDefault(); }
});
window.addEventListener('keyup', (e) => { if (KEYMAP[e.code]) keys.delete(KEYMAP[e.code]); });
window.addEventListener('blur', () => keys.clear());

setInterval(() => {
  const lim = state?.limits || { vx: 0.5, wz: 1.0 };
  let cmd = joyCmd;
  if (keys.size) {
    cmd = { vx: (keys.has('f') ? 1 : 0) - (keys.has('b') ? 0.5 : 0), wz: (keys.has('l') ? 1 : 0) - (keys.has('r') ? 1 : 0) };
    cmd = { vx: cmd.vx * lim.vx, wz: cmd.wz * lim.wz * 0.8 };
  }
  const moving = cmd.vx !== 0 || cmd.wz !== 0;
  const wasMoving = lastSent.vx !== 0 || lastSent.wz !== 0;
  if (moving || wasMoving) {
    fetch('/api/cmd_vel', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(cmd) }).catch(() => {});
    lastSent = cmd;
  }
}, CMD_MS);

// ------------------------------------------------------------------ layers
document.querySelectorAll('#layers input').forEach((cb) => cb.addEventListener('change', () => {
  layers[cb.dataset.layer] = cb.checked;
  if (walls) walls.visible = layers.walls;
  if (costPlane) costPlane.visible = layers.costmap;
  if (layers.costmap && state?.costmap) loadCostmap(state.costmap);
  if (state) updateScene(state);
  updatePins(true);
}));

// ------------------------------------------------------------------ telemetry panel
function renderTelemetry(s) {
  const r = s.robot;
  const lim = s.limits?.vx || 0.5;
  $('t-speed').textContent = r ? r.vx.toFixed(2) : '–';
  $('t-speed-bar').style.width = r ? `${Math.min(100, Math.abs(r.vx) / lim * 100)}%` : '0';
  $('t-turn').textContent = r ? `${(r.wz * 180 / Math.PI).toFixed(0)} °/s` : '–';
  $('t-pos').textContent = r ? `${r.x.toFixed(2)}, ${r.y.toFixed(2)} (${s.frame})` : '–';
  $('t-dist').textContent = s.tag?.dist != null ? `${s.tag.dist.toFixed(2)} m` : '–';
  $('t-nav').textContent = s.follow_status ? `${s.nav_status || '–'} / Following ${s.follow_status}` : (s.nav_status || '–');
  $('t-plan').textContent = s.plan ? `${pathLength(s.plan).toFixed(1)} m` : '–';
  $('t-uwb').textContent = s.uwb_status || '–';

  const loop = s.loop;
  const running = loop?.running && s.rover_mode?.mode === 'loop';
  const btn = $('btn-loop');
  btn.textContent = running ? '■ Loop anhalten' : '▶ Loop starten';
  btn.classList.toggle('running', !!running);
  $('loop-status').textContent = loop?.status || (loop ? '–' : 'loop_node nicht gefunden');

  const ul = $('topics');
  ul.innerHTML = '';
  for (const [name, age] of Object.entries(s.topics || {})) {
    const li = document.createElement('li');
    const cls = age == null ? 'no' : age < 3 ? 'ok' : 'old';
    const txt = age == null ? 'fehlt' : age < 3 ? 'live' : `${age.toFixed(0)} s alt`;
    li.innerHTML = `<code></code><span class="${cls}">${txt}</span>`;
    li.querySelector('code').textContent = name;
    ul.appendChild(li);
  }
}

// ------------------------------------------------------------------ network
async function post(url, body, okText) {
  try {
    const res = await fetch(url, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) });
    const data = await res.json().catch(() => ({}));
    if (!res.ok) { toast(data.message || `Fehler ${res.status}`, true); return false; }
    if (okText) toast(okText);
    return true;
  } catch (e) {
    toast('Keine Verbindung zum Rover', true);
    return false;
  }
}

let toastTimer = null;
function toast(text, err = false) {
  const t = $('toast');
  t.textContent = text;
  t.classList.toggle('err', err);
  t.classList.add('show');
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => t.classList.remove('show'), 2600);
}

let built = false;
async function poll() {
  try {
    const res = await fetch('/api/state', { cache: 'no-store' });
    const s = await res.json();
    state = s;
    connected = true;
    if (!built) { buildRover(s.footprint); built = true; }
    if (s.map && s.map.version !== mapVersion) { mapVersion = s.map.version; loadMap(s.map); }
    if (s.costmap && layers.costmap && s.costmap.version !== costVersion) { costVersion = s.costmap.version; loadCostmap(s.costmap); }
    updateScene(s);
    renderTelemetry(s);
    renderModes();
    $('loading').classList.toggle('gone', !!(s.map || s.robot));
    const conn = $('b-conn');
    const live = s.robot != null;
    conn.className = 'badge ' + (live ? 'ok' : 'warn');
    conn.querySelector('span').textContent = live ? (s.frame === 'map' ? 'verbunden' : 'verbunden · nicht lokalisiert') : 'verbunden, kein Rover';
    const sim = $('b-sim');
    sim.textContent = s.mode;
    sim.className = 'badge ' + (s.mode === 'Simulation' ? 'sim' : '');
  } catch (e) {
    connected = false;
    const conn = $('b-conn');
    conn.className = 'badge bad';
    conn.querySelector('span').textContent = 'keine Verbindung';
  }
  setTimeout(poll, POLL_MS);
}

// ------------------------------------------------------------------ settings
// Parameters come from the config_server on the rover (/api/config), see
// controller_package/config_server.py. Each change is sent on its own.
const CFG_NOTES = {
  nav2: 'Wirkt sofort am laufenden Nav2. Datei: ',
  uwb: 'uwb_node liest die Werte beim Start: sie wirken beim nächsten Start von „UWB folgen“. Datei: ',
  loop: 'Wirkt sofort am loop_node. Wartezeit an den Checkpoints: links im Checkpoint-Editor. Datei: ',
};
let cfgTab = 'nav2';
let cfgParams = null;
const cfgEdits = {};           // key -> value typed but not applied
let cfgTimer = null;
let cfgFiles = null;           // {dir, files}
let cfgFileOrig = '';

function fmt(v, step) {
  if (v === null || v === undefined) return '–';
  const d = step >= 1 ? 0 : Math.max(0, Math.ceil(-Math.log10(step)));
  return Number(v).toFixed(d);
}

async function loadConfig() {
  try {
    const res = await fetch('/api/config', { cache: 'no-store' });
    cfgParams = await res.json();
  } catch (e) { cfgParams = null; }
  $('cfg-offline').classList.toggle('hidden', !!cfgParams);
  renderConfig();
}

function renderConfig() {
  if (cfgTab === 'files') return;
  const list = $('cfg-list');
  const items = Object.entries(cfgParams || {}).filter(([, p]) => p.group === cfgTab)
    .sort((a, b) => (a[1].order ?? 0) - (b[1].order ?? 0));
  const file = items[0]?.[1].file;
  $('cfg-note').textContent = cfgParams ? CFG_NOTES[cfgTab] + (file || '–') : '';
  $('cfg-uwb-restart-row').classList.toggle('hidden', cfgTab !== 'uwb');
  // rebuild only when the set of rows changes, so typing is not interrupted
  const sig = cfgTab + items.map(([k]) => k).join();
  if (list.dataset.sig !== sig) {
    list.dataset.sig = sig;
    list.innerHTML = '';
    for (const [key, p] of items) {
      const row = document.createElement('div');
      row.className = 'param';
      row.dataset.key = key;
      row.innerHTML = `<b></b><input type="range"><span class="num"><input type="number"><small></small></span>
        <span class="meta"></span>
        <span class="apply"><button class="ghost" data-act="reset">Zurück</button><button class="primary" data-act="apply">Übernehmen</button></span>`;
      row.querySelector('b').textContent = p.label;
      row.querySelector('small').textContent = p.unit;
      for (const inp of row.querySelectorAll('input')) {
        Object.assign(inp, { min: p.min, max: p.max, step: p.step });
        inp.addEventListener('input', () => { cfgEdits[key] = Number(inp.value); renderConfig(); });
        inp.addEventListener('keydown', (e) => { if (e.key === 'Enter') applyParam(key); });
      }
      row.querySelector('[data-act=apply]').addEventListener('click', () => applyParam(key));
      row.querySelector('[data-act=reset]').addEventListener('click', () => { delete cfgEdits[key]; renderConfig(); });
      list.appendChild(row);
    }
  }
  if (!items.length) {
    list.innerHTML = cfgParams ? '' : '<p class="empty">Keine Daten vom Rover.</p>';
    list.dataset.sig = '';
  }
  for (const row of list.querySelectorAll('.param')) {
    const p = cfgParams[row.dataset.key];
    const current = p.live ?? p.saved;
    const edit = cfgEdits[row.dataset.key];
    const value = edit ?? current ?? p.min;
    for (const inp of row.querySelectorAll('input')) {
      if (document.activeElement !== inp) inp.value = inp.type === 'number' ? fmt(value, p.step) : value;
    }
    row.classList.toggle('changed', edit !== undefined && edit !== current);
    let tag;
    if (p.applies === 'start') tag = '<span class="tag start">beim nächsten Start</span>';
    else if (p.live === null) tag = '<span class="tag off">Node läuft nicht</span>';
    else tag = '<span class="tag live">live</span>';
    const differs = p.live !== null && p.saved !== null && Math.abs(p.live - p.saved) > 1e-9;
    row.querySelector('.meta').innerHTML =
      `aktuell <b>${fmt(p.live, p.step)}</b> · in Datei <b class="${differs ? 'diff' : ''}">${fmt(p.saved, p.step)}</b>${tag}`;
  }
}

async function applyParam(key) {
  const value = cfgEdits[key];
  if (value === undefined) return;
  const save = $('cfg-save').checked;
  try {
    const res = await fetch('/api/config/set', { method: 'POST', headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ key, value, save, live: true }) });
    const data = await res.json().catch(() => ({}));
    toast(data.message || `Fehler ${res.status}`, !res.ok);
    if (res.ok) delete cfgEdits[key];
  } catch (e) { toast('Keine Verbindung', true); }
  setTimeout(loadConfig, 300);
}

async function loadFiles(keepSelection = true) {
  try {
    const res = await fetch('/api/config/files', { cache: 'no-store' });
    cfgFiles = await res.json();
  } catch (e) { cfgFiles = null; }
  $('cfg-offline').classList.toggle('hidden', !!cfgFiles);
  const sel = $('cfg-file');
  const before = sel.value;
  sel.innerHTML = '';
  for (const name of Object.keys(cfgFiles?.files || {})) {
    const o = document.createElement('option');
    o.value = o.textContent = name;
    sel.appendChild(o);
  }
  if (keepSelection && before && cfgFiles?.files?.[before] !== undefined) sel.value = before;
  showFile();
}

function showFile() {
  const name = $('cfg-file').value;
  cfgFileOrig = cfgFiles?.files?.[name] ?? '';
  $('cfg-editor').value = cfgFileOrig;
  $('cfg-editor').disabled = !name;
  fileDirty();
}

function fileDirty() {
  const dirty = $('cfg-editor').value !== cfgFileOrig;
  $('cfg-file-save').disabled = !dirty;
  $('cfg-file-revert').disabled = !dirty;
  const st = $('cfg-file-state');
  st.textContent = dirty ? 'geändert' : (cfgFiles ? cfgFiles.dir : '');
  st.className = 'pill' + (dirty ? ' warn' : '');
}

async function saveFile() {
  const name = $('cfg-file').value;
  const content = $('cfg-editor').value;
  try {
    const res = await fetch('/api/config/write', { method: 'POST', headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ file: name, content }) });
    const data = await res.json().catch(() => ({}));
    toast(data.message || `Fehler ${res.status}`, !res.ok);
    if (res.ok) { cfgFileOrig = content; fileDirty(); setTimeout(() => loadFiles(), 500); }
  } catch (e) { toast('Keine Verbindung', true); }
}

function setCfgTab(tab) {
  if (cfgTab === 'files' && tab !== 'files' && $('cfg-editor').value !== cfgFileOrig
      && !confirm('Änderungen an der Datei verwerfen?')) return;
  cfgTab = tab;
  document.querySelectorAll('#cfg-tabs button').forEach((b) => b.classList.toggle('on', b.dataset.tab === tab));
  $('cfg-params').classList.toggle('hidden', tab === 'files');
  $('cfg-files').classList.toggle('hidden', tab !== 'files');
  if (tab === 'files') loadFiles();
  else renderConfig();
}

function openSettings() {
  $('settings').classList.remove('hidden');
  keys.clear();
  loadConfig();
  if (cfgTab === 'files') loadFiles();
  cfgTimer = setInterval(loadConfig, 1500);
}

function closeSettings() {
  if (cfgTab === 'files' && $('cfg-editor').value !== cfgFileOrig && !confirm('Änderungen an der Datei verwerfen?')) return;
  $('settings').classList.add('hidden');
  clearInterval(cfgTimer);
}

$('btn-settings').addEventListener('click', openSettings);
$('cfg-close').addEventListener('click', closeSettings);
$('settings').addEventListener('pointerdown', (e) => { if (e.target.id === 'settings') closeSettings(); });
document.querySelectorAll('#cfg-tabs button').forEach((b) => b.addEventListener('click', () => setCfgTab(b.dataset.tab)));
$('cfg-file').addEventListener('change', () => {
  if ($('cfg-editor').value !== cfgFileOrig && !confirm('Änderungen an der Datei verwerfen?')) return;
  showFile();
});
$('cfg-editor').addEventListener('input', fileDirty);
$('cfg-editor').addEventListener('keydown', (e) => {
  if (e.key === 'Tab') {                 // two spaces instead of leaving the field
    e.preventDefault();
    const t = e.target, a = t.selectionStart;
    t.setRangeText('  ', a, t.selectionEnd, 'end');
    fileDirty();
  }
  if ((e.ctrlKey || e.metaKey) && e.key === 's') { e.preventDefault(); if (!$('cfg-file-save').disabled) saveFile(); }
});
$('cfg-file-save').addEventListener('click', saveFile);
$('cfg-file-revert').addEventListener('click', showFile);
$('cfg-uwb-restart').addEventListener('click', async () => {
  const follow = state?.rover_mode?.follow_mode || $('follow-mode').value;
  if (state?.rover_mode?.mode !== 'uwb') return toast('UWB folgen läuft gerade nicht: die Werte gelten beim nächsten Start');
  await post('/api/mode', { mode: 'idle' });
  setTimeout(() => post('/api/mode', { mode: 'uwb', follow_mode: follow }, 'UWB folgen startet neu'), 400);
});

// ------------------------------------------------------------------ render loop
const clock = new THREE.Clock();
function resize() {
  const w = window.innerWidth, h = window.innerHeight;
  renderer.setSize(w, h, false);
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
}
window.addEventListener('resize', resize);
resize();

function animate() {
  requestAnimationFrame(animate);
  const dt = Math.min(clock.getDelta(), 0.1);
  const t = clock.elapsedTime;

  // smooth robot pose
  const r = state?.robot;
  if (r && robotShown.init) {
    const k = 1 - Math.exp(-dt * 10);
    const before = toThree(robotShown.x, robotShown.y);
    robotShown.x += (r.x - robotShown.x) * k;
    robotShown.y += (r.y - robotShown.y) * k;
    robotShown.yaw += shortAngle(r.yaw - robotShown.yaw) * k;
    rover.position.set(robotShown.x, robotShown.y, 0);
    rover.rotation.z = robotShown.yaw;
    // wheels spin, lidar ring pulses
    roverBody.children.forEach((c) => { if (c.userData.spin) c.children[0].rotation.y += (r.vx || 0) * dt / 0.0825; });
    const ring = rover.userData.lidar?.userData.ring;
    if (ring) ring.material.color.setHSL(0.97, 0.9, 0.5 + 0.15 * Math.sin(t * 8));
    const uwbOn = state?.rover_mode?.mode === 'uwb' || !!state?.tag;
    anchorGlows.forEach((g, i) => { g.visible = uwbOn; g.material.opacity = 0.5 + 0.5 * Math.sin(t * 5 + i * 2); });

    // camera follows: move target and camera by the same offset
    if (camMode === 'follow') {
      const now = toThree(robotShown.x, robotShown.y);
      const delta = now.clone().sub(before);
      camera.position.add(delta);
      controls.target.add(delta);
      controls.target.lerp(now, 1 - Math.exp(-dt * 2));
    }
    sun.position.copy(toThree(robotShown.x - 4, robotShown.y + 3, 10));
    sun.target.position.copy(toThree(robotShown.x, robotShown.y));
  }

  // pulses
  const p = 1 + 0.25 * ((t * 0.8) % 1);
  person.userData.pulse.scale.setScalar(p);
  person.userData.pulse.material.opacity = 0.7 * (1 - ((t * 0.8) % 1));
  goal.userData.ring.scale.setScalar(1 + 0.1 * Math.sin(t * 4));
  pinGroup.children.forEach((pin) => {
    if (pin.userData.current) {
      const f = (t * 0.9) % 1;
      pin.userData.ring.scale.setScalar(1 + 0.8 * f);
      pin.userData.ring.material.opacity = 0.9 * (1 - f);
    }
  });

  controls.update();
  renderer.render(scene, camera);
}

renderPointList();
markDirty();
animate();
poll();
