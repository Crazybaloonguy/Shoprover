// Shoprover live view: polls /api/state and draws everything in world coordinates (m, y up).
'use strict';

const POLL_MS = 200;
const canvas = document.getElementById('canvas');
const ctx = canvas.getContext('2d');
const $ = (id) => document.getElementById(id);

const layers = {};
document.querySelectorAll('[data-layer]').forEach((box) => {
  layers[box.dataset.layer] = box.checked;
  box.addEventListener('change', () => { layers[box.dataset.layer] = box.checked; draw(); });
});
const followBox = $('follow');

let state = null;
let connected = false;
const images = { map: { img: null, version: -1 }, costmap: { img: null, version: -1 } };
const view = { cx: 0, cy: 0, scale: 40, initialised: false };   // scale = px per m

// ---------------------------------------------------------------- data
async function poll() {
  try {
    const res = await fetch('/api/state', { cache: 'no-store' });
    state = await res.json();
    connected = true;
    loadImage('map', '/api/map.png');
    loadImage('costmap', '/api/costmap.png');
    updatePanel();
  } catch (e) {
    connected = false;
  }
  updateBadges();
  draw();
  setTimeout(poll, POLL_MS);
}

function loadImage(key, url) {
  const meta = state && state[key];
  if (!meta || meta.version === images[key].version) return;
  images[key].version = meta.version;
  const img = new Image();
  img.onload = () => { images[key].img = img; images[key].meta = meta; fitOnce(); draw(); };
  img.src = `${url}?v=${meta.version}`;
}

function fitOnce() {
  const m = images.map.meta;
  if (view.initialised || !m) return;
  const w = m.width * m.resolution, h = m.height * m.resolution;
  view.cx = m.origin[0] + w / 2;
  view.cy = m.origin[1] + h / 2;
  view.scale = Math.min(canvas.clientWidth / w, canvas.clientHeight / h) * 0.95;
  // following the rover: show about 14 m around it instead of the whole map
  if (followBox.checked) view.scale = Math.max(view.scale, canvas.clientWidth / 14);
  view.initialised = true;
}

// ---------------------------------------------------------------- panel
const fmt = (v, unit, digits = 2) => (v == null ? '–' : `${v.toFixed(digits)} ${unit}`);

function updateBadges() {
  const conn = $('conn');
  const live = connected && state && state.robot;
  conn.textContent = !connected ? 'keine Verbindung' : live ? 'verbunden' : 'verbunden, kein Rover';
  conn.className = 'badge ' + (live ? 'on' : 'off');
  const mode = $('mode');
  mode.textContent = state ? state.mode : '–';
  mode.className = 'badge' + (state && state.mode === 'Simulation' ? ' sim' : '');
  $('nomap').classList.toggle('hidden', !!(state && (state.robot || state.map)));
}

function updatePanel() {
  const r = state.robot;
  $('speed').textContent = r ? fmt(r.vx, 'm/s') : '–';
  $('turn').textContent = r ? fmt(r.wz * 180 / Math.PI, '°/s', 0) : '–';
  $('dist').textContent = state.tag && state.tag.dist != null ? fmt(state.tag.dist, 'm') : '–';
  const nav = [];
  if (state.nav_status) nav.push(`Planer: ${state.nav_status}`);
  if (state.follow_status) nav.push(`Folgen: ${state.follow_status}`);
  $('nav').textContent = nav.length ? nav.join(' · ') : '–';
  $('planlen').textContent = state.plan ? fmt(pathLength(state.plan), 'm') : '–';
  $('uwb').textContent = state.uwb_status || '–';
  $('loop').textContent = state.loop ? (state.loop.status || `${state.loop.points.length} Checkpoints`) : '–';

  const list = $('topics');
  list.innerHTML = '';
  for (const [name, age] of Object.entries(state.topics || {})) {
    const li = document.createElement('li');
    const fresh = age != null && (age < 3 || name.includes('map') || name.includes('status'));
    li.innerHTML = `<span></span><span class="${fresh ? 'ok' : 'bad'}">${
      age == null ? 'fehlt' : fresh ? 'ok' : `vor ${age.toFixed(0)} s`}</span>`;
    li.firstChild.textContent = name;
    list.appendChild(li);
  }
}

function pathLength(pts) {
  let len = 0;
  for (let i = 1; i < pts.length; i++) len += Math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]);
  return len;
}

// ---------------------------------------------------------------- drawing
function resize() {
  const dpr = window.devicePixelRatio || 1;
  canvas.width = canvas.clientWidth * dpr;
  canvas.height = canvas.clientHeight * dpr;
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  draw();
}

const sx = (x) => canvas.clientWidth / 2 + (x - view.cx) * view.scale;
const sy = (y) => canvas.clientHeight / 2 - (y - view.cy) * view.scale;

function draw() {
  const W = canvas.clientWidth, H = canvas.clientHeight;
  ctx.fillStyle = '#0f1419';
  ctx.fillRect(0, 0, W, H);
  if (followBox.checked && state && state.robot) {
    view.cx += (state.robot.x - view.cx) * 0.25;
    view.cy += (state.robot.y - view.cy) * 0.25;
  }
  drawGrid(W, H);
  if (layers.map) drawImage('map', 1, 'invert(0.86) hue-rotate(180deg)');   // dark map
  if (layers.costmap) drawImage('costmap', 0.85);
  if (!state) return;
  if (layers.trail) drawLine(state.trail, 'rgba(139,152,165,.55)', 2, [4, 6]);
  if (layers.scan && state.scan) {
    ctx.fillStyle = '#ff5d5d';
    for (const [x, y] of state.scan) ctx.fillRect(sx(x) - 2, sy(y) - 2, 4, 4);
  }
  if (layers.loop && state.loop) drawLoop(state.loop);
  if (layers.plan) drawLine(state.plan, '#3fb950', 3);
  if (layers.local_plan) drawLine(state.local_plan, '#39c5ff', 5);
  if (layers.tag && state.tag && state.robot) drawLink(state.robot, state.tag);
  if (layers.goal && state.goal) drawGoal(state.goal);
  if (layers.tag && state.tag) drawPerson(state.tag);
  if (state.robot) drawRobot(state.robot, state.footprint);
  drawScale(W, H);
}

function drawGrid(W, H) {
  const step = view.scale > 25 ? 1 : 5;
  ctx.strokeStyle = 'rgba(255,255,255,.04)';
  ctx.lineWidth = 1;
  ctx.beginPath();
  const x0 = view.cx - W / 2 / view.scale, x1 = view.cx + W / 2 / view.scale;
  const y0 = view.cy - H / 2 / view.scale, y1 = view.cy + H / 2 / view.scale;
  for (let x = Math.floor(x0 / step) * step; x < x1; x += step) { ctx.moveTo(sx(x), 0); ctx.lineTo(sx(x), H); }
  for (let y = Math.floor(y0 / step) * step; y < y1; y += step) { ctx.moveTo(0, sy(y)); ctx.lineTo(W, sy(y)); }
  ctx.stroke();
}

function drawImage(key, alpha, filter) {
  const { img, meta } = images[key];
  if (!img || !meta) return;
  const w = meta.width * meta.resolution, h = meta.height * meta.resolution;
  ctx.save();
  ctx.globalAlpha = alpha;
  if (filter) ctx.filter = filter;
  ctx.imageSmoothingEnabled = false;
  // the PNG's top row is the largest y; origin rotation is ignored (0 for map_server maps)
  ctx.drawImage(img, sx(meta.origin[0]), sy(meta.origin[1] + h), w * view.scale, h * view.scale);
  ctx.restore();
}

function drawLine(pts, color, width, dash) {
  if (!pts || pts.length < 2) return;
  ctx.save();
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  ctx.lineJoin = ctx.lineCap = 'round';
  if (dash) ctx.setLineDash(dash);
  ctx.beginPath();
  ctx.moveTo(sx(pts[0][0]), sy(pts[0][1]));
  for (const [x, y] of pts) ctx.lineTo(sx(x), sy(y));
  ctx.stroke();
  ctx.restore();
}

function drawLoop(loop) {
  const pts = loop.points;
  if (pts.length > 1) drawLine(pts.concat([pts[0]]), 'rgba(196,140,255,.55)', 2, [8, 6]);
  pts.forEach(([x, y], i) => {
    const active = i === loop.current;
    ctx.save();
    ctx.fillStyle = active ? '#c48cff' : '#2a2140';
    ctx.strokeStyle = '#c48cff';
    ctx.lineWidth = 2;
    ctx.beginPath(); ctx.arc(sx(x), sy(y), active ? 13 : 11, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
    ctx.fillStyle = active ? '#0f1419' : '#e6edf3';
    ctx.font = '700 12px system-ui, sans-serif';
    ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
    ctx.fillText(String(i + 1), sx(x), sy(y) + 1);
    ctx.restore();
  });
}

function drawRobot(r, fp) {
  const L = fp.length * view.scale, B = fp.width * view.scale;
  ctx.save();
  ctx.translate(sx(r.x), sy(r.y));
  ctx.rotate(-r.yaw);
  ctx.fillStyle = 'rgba(57,197,255,.25)';
  ctx.strokeStyle = '#39c5ff';
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.roundRect(-L / 2, -B / 2, L, B, Math.min(8, B / 4));
  ctx.fill();
  ctx.stroke();
  ctx.fillStyle = '#39c5ff';               // direction arrow
  ctx.beginPath();
  ctx.moveTo(L / 2 + 10, 0);
  ctx.lineTo(L / 2 - 8, -9);
  ctx.lineTo(L / 2 - 8, 9);
  ctx.closePath();
  ctx.fill();
  ctx.restore();
  label('Shoprover', sx(r.x), sy(r.y) + B / 2 + 18, '#39c5ff');
}

function drawPerson(t) {
  const x = sx(t.x), y = sy(t.y);
  const pulse = 10 + 6 * (0.5 + 0.5 * Math.sin(Date.now() / 250));
  ctx.save();
  ctx.strokeStyle = 'rgba(255,159,67,.5)';
  ctx.lineWidth = 2;
  ctx.beginPath(); ctx.arc(x, y, pulse + 6, 0, Math.PI * 2); ctx.stroke();
  ctx.fillStyle = '#ff9f43';
  ctx.beginPath(); ctx.arc(x, y, 8, 0, Math.PI * 2); ctx.fill();
  ctx.restore();
  label('Person', x, y - 24, '#ff9f43');
}

function drawGoal(g) {
  const x = sx(g.x), y = sy(g.y);
  ctx.save();
  ctx.strokeStyle = '#f2cc60';
  ctx.fillStyle = '#f2cc60';
  ctx.lineWidth = 2;
  ctx.beginPath(); ctx.moveTo(x, y); ctx.lineTo(x, y - 26); ctx.stroke();
  ctx.beginPath(); ctx.moveTo(x, y - 26); ctx.lineTo(x + 16, y - 20); ctx.lineTo(x, y - 14); ctx.fill();
  ctx.beginPath(); ctx.arc(x, y, 3, 0, Math.PI * 2); ctx.fill();
  ctx.restore();
}

function drawLink(r, t) {
  ctx.save();
  ctx.strokeStyle = 'rgba(255,159,67,.45)';
  ctx.setLineDash([3, 5]);
  ctx.beginPath(); ctx.moveTo(sx(r.x), sy(r.y)); ctx.lineTo(sx(t.x), sy(t.y)); ctx.stroke();
  ctx.restore();
  if (t.dist != null) label(`${t.dist.toFixed(2)} m`, (sx(r.x) + sx(t.x)) / 2, (sy(r.y) + sy(t.y)) / 2 - 8, '#ff9f43');
}

function label(text, x, y, color) {
  ctx.save();
  ctx.font = '600 12px system-ui, sans-serif';
  ctx.textAlign = 'center';
  ctx.lineWidth = 4;
  ctx.strokeStyle = 'rgba(15,20,25,.85)';
  ctx.strokeText(text, x, y);
  ctx.fillStyle = color;
  ctx.fillText(text, x, y);
  ctx.restore();
}

function drawScale(W, H) {
  const meters = view.scale > 60 ? 1 : view.scale > 15 ? 2 : 5;
  const px = meters * view.scale;
  ctx.save();
  ctx.strokeStyle = ctx.fillStyle = '#8b98a5';
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(W - 20 - px, H - 20); ctx.lineTo(W - 20, H - 20);
  ctx.moveTo(W - 20 - px, H - 25); ctx.lineTo(W - 20 - px, H - 15);
  ctx.moveTo(W - 20, H - 25); ctx.lineTo(W - 20, H - 15);
  ctx.stroke();
  ctx.font = '12px system-ui, sans-serif';
  ctx.textAlign = 'center';
  ctx.fillText(`${meters} m`, W - 20 - px / 2, H - 28);
  ctx.restore();
}

// ---------------------------------------------------------------- interaction
let drag = null;
canvas.addEventListener('pointerdown', (e) => { drag = { x: e.clientX, y: e.clientY }; canvas.setPointerCapture(e.pointerId); });
canvas.addEventListener('pointermove', (e) => {
  if (!drag) return;
  followBox.checked = false;
  view.cx -= (e.clientX - drag.x) / view.scale;
  view.cy += (e.clientY - drag.y) / view.scale;
  drag = { x: e.clientX, y: e.clientY };
  draw();
});
canvas.addEventListener('pointerup', () => { drag = null; });
canvas.addEventListener('wheel', (e) => {
  e.preventDefault();
  const rect = canvas.getBoundingClientRect();
  const mx = e.clientX - rect.left, my = e.clientY - rect.top;
  const wx = view.cx + (mx - canvas.clientWidth / 2) / view.scale;
  const wy = view.cy - (my - canvas.clientHeight / 2) / view.scale;
  view.scale = Math.min(400, Math.max(3, view.scale * Math.exp(-e.deltaY * 0.0015)));
  view.cx = wx - (mx - canvas.clientWidth / 2) / view.scale;
  view.cy = wy + (my - canvas.clientHeight / 2) / view.scale;
  draw();
}, { passive: false });
canvas.addEventListener('dblclick', () => {
  followBox.checked = true;
  if (state && state.robot) { view.cx = state.robot.x; view.cy = state.robot.y; }
  draw();
});

window.addEventListener('resize', resize);
resize();
poll();
setInterval(draw, 50);   // smooth camera and pulsing person between polls
