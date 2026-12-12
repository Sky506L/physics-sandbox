// Application controller: tools, input, panels, stats and the main loop.
import {
  World, Body, MouseJoint, DistanceJoint, CIRCLE, POLYGON, circleShape, boxShape, regularPolygonShape,
} from './engine.js';
import { Renderer } from './render.js';
import {
  SCENES, MATERIALS, STATIC_COLOR, nextColor, addBox, addCircle, addPolygon, addRegular, randomConvex,
  addSpring, addRope, addHinge, addWeld, materialOpts,
} from './scenes.js';

// ---------------------------------------------------------------------------
//  State
// ---------------------------------------------------------------------------

const FIXED_DT = 1 / 60;
const MAX_STEPS_PER_FRAME = 8;
const WORLD_DEFAULTS = {
  gravityX: 0, gravityY: -9.81, velocityIterations: 8, positionIterations: 3, substeps: 1,
  warmStarting: true, allowSleep: true, enableFracture: true, airDrag: 0, baumgarte: 0.2, restitutionThreshold: 1,
  margin: 0.02, slop: 0.005,
};

const world = new World();
const canvas = document.getElementById('view');
const renderer = new Renderer(canvas);
const cam = renderer.cam;

const state = {
  running: true,
  timeScale: 1,
  tool: 'select',
  material: 'toy',
  createStatic: false,
  springMode: 'medium',
  hingeMotor: false,
  weldStrength: 'strong',
  blast: 'medium',
  selected: null,
  selectedJoint: null,
  hover: null,
  scene: 'playground',
  interpolate: true,
  mouse: { x: 0, y: 0, sx: 0, sy: 0, inside: false },
  drag: null,
  spaceDown: false,
  spawn: { count: 300, shape: 'mixed', size: 0.35 },
};

const $ = (id) => document.getElementById(id);

// ---------------------------------------------------------------------------
//  Icons
// ---------------------------------------------------------------------------

const ICONS = {
  play: '<path d="M7 4.5v15l12-7.5z" fill="currentColor" stroke="none"/>',
  pause: '<rect x="6" y="4.5" width="4" height="15" rx="1" fill="currentColor" stroke="none"/><rect x="14" y="4.5" width="4" height="15" rx="1" fill="currentColor" stroke="none"/>',
  step: '<path d="M6 5v14l9-7z"/><path d="M18 5v14"/>',
  reset: '<path d="M4 12a8 8 0 1 0 2.4-5.7"/><path d="M4 4v5h5"/>',
  clear: '<path d="M4 7h16"/><path d="M9 7V4h6v3"/><path d="M6 7l1 13h10l1-13"/>',
  help: '<circle cx="12" cy="12" r="9"/><path d="M9.5 9.5a2.5 2.5 0 1 1 3.5 2.3c-.6.3-1 .8-1 1.5v.7"/><circle cx="12" cy="17.2" r=".6" fill="currentColor"/>',
  panel: '<rect x="3" y="4" width="18" height="16" rx="2"/><path d="M15 4v16"/>',
  collapse: '<path d="M6 15l6-6 6 6"/>',
  expand: '<path d="M6 9l6 6 6-6"/>',
  select: '<path d="M5 3l6 17 2.5-7.5L21 10z"/>',
  box: '<rect x="4.5" y="4.5" width="15" height="15" rx="2"/>',
  circle: '<circle cx="12" cy="12" r="8"/><path d="M12 12h8"/>',
  polygon: '<path d="M12 3l8.5 6.2-3.2 10H6.7L3.5 9.2z"/>',
  spring: '<path d="M4 20l3-3"/><path d="M7 17l2-6 3 6 3-6 2 6"/><path d="M17 17l3-14"/>',
  rope: '<path d="M5 3c0 6 14 4 14 10s-10 4-10 8"/><circle cx="9" cy="21" r="1.4" fill="currentColor"/>',
  hinge: '<circle cx="12" cy="12" r="3"/><path d="M12 9V3M12 15v6M9 12H3"/><path d="M15 12h6"/>',
  weld: '<rect x="3" y="6" width="8" height="12" rx="1"/><rect x="13" y="6" width="8" height="12" rx="1"/><path d="M11 9h2M11 12h2M11 15h2"/>',
  explode: '<path d="M12 2l2 5 5-2-2 5 5 2-5 2 2 5-5-2-2 5-2-5-5 2 2-5-5-2 5-2-2-5 5 2z"/>',
  erase: '<path d="M16 3l5 5-11 11H5v-5z"/><path d="M13 6l5 5"/><path d="M5 21h14"/>',
};
const icon = (name) => `<svg viewBox="0 0 24 24" aria-hidden="true">${ICONS[name]}</svg>`;

// ---------------------------------------------------------------------------
//  DOM helpers
// ---------------------------------------------------------------------------

function el(tag, attrs = {}, ...children) {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (k === 'class') e.className = v;
    else if (k === 'html') e.innerHTML = v;
    else if (k.startsWith('on')) e.addEventListener(k.slice(2), v);
    else e.setAttribute(k, v);
  }
  for (const c of children) if (c != null) e.append(c);
  return e;
}

let refreshers = [];

function slider({ label, min, max, step = 0.01, get, set, fmt = (v) => v.toFixed(2), log = false }) {
  const toS = (v) => (log ? Math.log10(v) : v);
  const fromS = (s) => (log ? 10 ** s : s);
  const input = el('input', { type: 'range', min: toS(min), max: toS(max), step: log ? 0.01 : step });
  const out = el('output');
  const sync = () => { const v = get(); if (document.activeElement !== input) input.value = toS(v); out.textContent = fmt(v); };
  input.addEventListener('input', () => { let v = fromS(parseFloat(input.value)); if (!log) v = Math.round(v / step) * step; set(v); out.textContent = fmt(get()); });
  sync();
  refreshers.push(sync);
  return el('div', { class: 'row' }, el('label', {}, label), input, out);
}

function toggle({ label, get, set }) {
  const input = el('input', { type: 'checkbox' });
  input.checked = get();
  input.addEventListener('change', () => set(input.checked));
  refreshers.push(() => { input.checked = get(); });
  return el('div', { class: 'toggle-row' }, el('span', {}, label), el('label', { class: 'switch' }, input, el('span')));
}

function section(title, ...children) {
  return el('div', { class: 'section' }, el('h4', {}, title), ...children);
}

function button(label, onclick, cls = 'btn') { return el('button', { class: cls, onclick }, label); }

function chips(options, get, set, container) {
  const wrap = container || el('div', { style: 'display:flex;flex-wrap:wrap;gap:6px' });
  const btns = options.map(([value, label, dot]) => {
    const b = el('button', { class: 'chip' });
    if (dot) b.append(el('span', { class: 'dot' + (dot === 'rainbow' ? ' rainbow' : ''), style: dot === 'rainbow' ? '' : `background:${dot}` }));
    b.append(label);
    b.addEventListener('click', () => { set(value); upd(); });
    return [value, b];
  });
  const upd = () => { for (const [v, b] of btns) b.classList.toggle('on', get() === v); };
  upd();
  refreshers.push(upd);
  btns.forEach(([, b]) => wrap.append(b));
  return wrap;
}

let toastTimer = 0;
function toast(msg) {
  const t = $('toast');
  t.textContent = msg;
  t.classList.add('show');
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => t.classList.remove('show'), 1600);
}

const fmtN = (v, d = 2) => (Math.abs(v) >= 1e4 ? v.toExponential(1) : v.toFixed(d));

// ---------------------------------------------------------------------------
//  Tools
// ---------------------------------------------------------------------------

const TOOLS = [
  { id: 'select', key: 'V', tip: 'Select & drag', hint: 'Click to inspect · drag to grab and throw · drag empty space to pan' },
  { sep: true },
  { id: 'box', key: 'B', tip: 'Box', hint: 'Drag to size a box · click for a 1 m box · <kbd>Shift</kbd> for a square' },
  { id: 'circle', key: 'C', tip: 'Circle', hint: 'Drag out the radius · click for a 0.5 m ball' },
  { id: 'polygon', key: 'P', tip: 'Polygon', hint: 'Sketch a shape (convex hull is taken) · click for a random polygon' },
  { sep: true },
  { id: 'spring', key: 'S', tip: 'Spring / rod', hint: 'Drag between two points — empty space anchors to the world' },
  { id: 'rope', key: 'O', tip: 'Rope', hint: 'Drag from anchor to end · release on a body to tie it, in empty space for a free end' },
  { id: 'hinge', key: 'H', tip: 'Hinge', hint: 'Click where two bodies overlap to pin them · on one body to pin it to the world' },
  { id: 'weld', key: 'W', tip: 'Weld', hint: 'Click where two bodies overlap to glue them · on one body to fix it in place' },
  { sep: true },
  { id: 'explode', key: 'E', tip: 'Explode', hint: 'Click to detonate · shatters breakable materials (stone, glass)' },
  { id: 'erase', key: 'X', tip: 'Erase', hint: 'Click or drag over bodies and joints to delete them' },
];

const SHAPE_TOOLS = new Set(['box', 'circle', 'polygon']);

function setTool(id) {
  state.tool = id;
  for (const b of document.querySelectorAll('.tool')) b.classList.toggle('on', b.dataset.tool === id);
  const t = TOOLS.find((x) => x.id === id);
  $('hint').innerHTML = t.hint;
  canvas.className = id === 'select' ? 'grab' : id === 'erase' ? 'erase' : '';
  buildToolOptions();
}

function buildToolbar() {
  const bar = $('toolbar');
  for (const t of TOOLS) {
    if (t.sep) { bar.append(el('div', { class: 'sep' })); continue; }
    const b = el('button', { class: 'tool', 'data-tool': t.id, 'data-tip': `${t.tip}  (${t.key})`, html: icon(t.id) + `<span class="k">${t.key}</span>` });
    b.addEventListener('click', () => setTool(t.id));
    bar.append(b);
  }
  $('help-tools').innerHTML = TOOLS.filter((t) => !t.sep).map((t) => `<li><kbd>${t.key}</kbd> <b>${t.tip}</b> — ${t.hint}</li>`).join('');
}

function buildToolOptions() {
  const box = $('tool-options');
  box.innerHTML = '';
  const t = state.tool;
  const lbl = (s) => el('span', { class: 'lbl' }, s);
  if (SHAPE_TOOLS.has(t)) {
    box.append(lbl('Material'));
    chips(Object.entries(MATERIALS).map(([k, m]) => [k, m.label, m.color || 'rainbow']), () => state.material, (v) => { state.material = v; }, box);
    box.append(lbl('Body'));
    chips([[false, 'Dynamic'], [true, 'Static']], () => state.createStatic, (v) => { state.createStatic = v; }, box);
  } else if (t === 'spring') {
    box.append(lbl('Type'));
    chips([['soft', 'Soft', '#fde047'], ['medium', 'Medium', '#fb923c'], ['stiff', 'Stiff', '#f43f5e'], ['rod', 'Rigid rod', '#cbd5e1']], () => state.springMode, (v) => { state.springMode = v; }, box);
  } else if (t === 'hinge') {
    box.append(lbl('Motor'));
    chips([[false, 'Free'], ['cw', 'Motor ↻'], ['ccw', 'Motor ↺']], () => state.hingeMotor, (v) => { state.hingeMotor = v; }, box);
  } else if (t === 'weld') {
    box.append(lbl('Strength'));
    chips([['unbreakable', 'Unbreakable'], ['strong', 'Strong'], ['weak', 'Weak']], () => state.weldStrength, (v) => { state.weldStrength = v; }, box);
  } else if (t === 'explode') {
    box.append(lbl('Blast'));
    chips([['small', 'Small'], ['medium', 'Medium'], ['big', 'Big']], () => state.blast, (v) => { state.blast = v; }, box);
  } else if (t === 'select') {
    box.append(el('span', { class: 'lbl' }, 'Tip'), el('span', { style: 'color:#aab6c8;font-size:12px' }, state.running ? 'Grab bodies to throw them around' : 'Paused: drag moves bodies directly'));
  } else {
    box.append(el('span', { style: 'color:#aab6c8;font-size:12px;padding:0 4px' }, TOOLS.find((x) => x.id === t).tip));
  }
}

function newBodyOpts() {
  return state.createStatic ? { isStatic: true, color: STATIC_COLOR } : {};
}

/** Body at point, else the world anchor. */
function anchorAt(p) {
  const b = world.queryPoint(p.x, p.y);
  return b || world.staticBody;
}

function jointAt(p, radiusPx = 8) {
  const r = radiusPx / cam.zoom;
  let best = null, bestD = r;
  for (const j of world.joints) {
    if (j.type === 'mouse' || j.kind === 'tether') continue;
    const [ax, ay, bx, by] = j.anchors();
    const dx = bx - ax, dy = by - ay, L2 = dx * dx + dy * dy;
    let t = L2 > 0 ? ((p.x - ax) * dx + (p.y - ay) * dy) / L2 : 0;
    t = Math.max(0, Math.min(1, t));
    const d = Math.hypot(ax + dx * t - p.x, ay + dy * t - p.y);
    if (d < bestD) { bestD = d; best = j; }
  }
  // a rope link resolves to the whole rope for selection purposes
  return best;
}

function wakeNeighbours(b) {
  for (const arb of b.arbs) { world.wakeBody(arb.a); world.wakeBody(arb.b); }
  world.wakeBody(b);
}

function select(b, j = null) {
  state.selected = b;
  state.selectedJoint = j;
  buildInspector();
  if (b || j) showTab('inspect');
}

const toolHandlers = {
  select: {
    down(p) {
      const b = world.queryPoint(p.x, p.y);
      if (b) {
        select(b);
        if (!b.isStatic && state.running) {
          const mj = new MouseJoint(b, p.x, p.y);
          world.addJoint(mj);
          state.drag = { kind: 'mouse', joint: mj };
          canvas.classList.add('grabbing');
        } else {
          state.drag = { kind: 'move', body: b, ox: b.x - p.x, oy: b.y - p.y };
        }
        return;
      }
      const j = jointAt(p);
      if (j) { select(null, j); return; }
      select(null);
      state.drag = { kind: 'pan', sx: state.mouse.sx, sy: state.mouse.sy, cx: cam.x, cy: cam.y };
      canvas.classList.add('panning');
    },
    move(p) {
      const d = state.drag;
      if (!d) return;
      if (d.kind === 'mouse') { d.joint.tx = p.x; d.joint.ty = p.y; }
      else if (d.kind === 'move') {
        const b = d.body;
        b.x = p.x + d.ox; b.y = p.y + d.oy; b.vx = b.vy = b.w = 0;
        b.updateTransform();
        b.px = b.x; b.py = b.y; b.pa = b.angle;
        wakeNeighbours(b);
      }
    },
    up() {
      const d = state.drag;
      if (d && d.kind === 'mouse') world.removeJoint(d.joint);
      canvas.classList.remove('grabbing');
    },
  },
  box: {
    down(p) { state.drag = { kind: 'shape', p0: p, p1: p }; },
    move(p, e) { if (state.drag) { state.drag.p1 = squareIf(state.drag.p0, p, e.shiftKey); } },
    up(p, e) {
      const { p0 } = state.drag;
      const p1 = squareIf(p0, p, e.shiftKey);
      let w = Math.abs(p1.x - p0.x), h = Math.abs(p1.y - p0.y);
      let cx = (p0.x + p1.x) / 2, cy = (p0.y + p1.y) / 2;
      if (w < 0.08 && h < 0.08) { w = h = 1; cx = p0.x; cy = p0.y; }
      w = Math.max(w, 0.08); h = Math.max(h, 0.08);
      select(addBox(world, cx, cy, w, h, state.material, newBodyOpts()));
    },
  },
  circle: {
    down(p) { state.drag = { kind: 'shape', p0: p, p1: p }; },
    move(p) { if (state.drag) state.drag.p1 = p; },
    up(p) {
      const { p0 } = state.drag;
      let r = Math.hypot(p.x - p0.x, p.y - p0.y);
      if (r < 0.05) r = 0.5;
      select(addCircle(world, p0.x, p0.y, Math.max(0.05, r), state.material, newBodyOpts()));
    },
  },
  polygon: {
    down(p) { state.drag = { kind: 'stroke', pts: [p] }; },
    move(p) {
      const d = state.drag;
      if (!d) return;
      const last = d.pts[d.pts.length - 1];
      if (Math.hypot(p.x - last.x, p.y - last.y) > 6 / cam.zoom) d.pts.push(p);
    },
    up(p) {
      const d = state.drag;
      let pts = d.pts;
      const xs = pts.map((q) => q.x), ys = pts.map((q) => q.y);
      const ext = Math.max(Math.max(...xs) - Math.min(...xs), Math.max(...ys) - Math.min(...ys));
      if (pts.length < 3 || ext < 0.15) pts = randomConvex(pts[0].x, pts[0].y, 0.6);
      const b = addPolygon(world, pts, state.material, newBodyOpts());
      if (b) select(b); else toast('Shape too thin');
    },
  },
  spring: {
    down(p) { state.drag = { kind: 'link', a: anchorAt(p), p0: p, p1: p }; },
    move(p) { if (state.drag) state.drag.p1 = p; },
    up(p) {
      const { a, p0 } = state.drag;
      const b = anchorAt(p);
      if (a === b) { toast(a === world.staticBody ? 'Start or end on a body' : 'Pick two different bodies'); return; }
      if (Math.hypot(p.x - p0.x, p.y - p0.y) < 0.05) return;
      let j;
      if (state.springMode === 'rod') {
        j = world.addJoint(new DistanceJoint(a, b, p0.x, p0.y, p.x, p.y, { mode: 'rod', kind: 'rod' }));
      } else {
        const hz = { soft: 0.8, medium: 1.8, stiff: 4 }[state.springMode];
        j = addSpring(world, a, b, p0.x, p0.y, p.x, p.y, { hz, zeta: 0.1 });
      }
      select(null, j);
    },
  },
  rope: {
    down(p) { state.drag = { kind: 'link', a: anchorAt(p), p0: p, p1: p }; },
    move(p) { if (state.drag) state.drag.p1 = p; },
    up(p) {
      const { a, p0 } = state.drag;
      if (Math.hypot(p.x - p0.x, p.y - p0.y) < 0.3) { toast('Drag further to make a rope'); return; }
      let b = world.queryPoint(p.x, p.y);
      if (b === a) b = null;
      addRope(world, p0.x, p0.y, p.x, p.y, a, b);
    },
  },
  hinge: {
    down(p) {
      const hits = world.queryPointAll(p.x, p.y).filter((b) => b.kind !== 'rope');
      if (!hits.length) { toast('Click on a body'); return; }
      const a = hits[1] || world.staticBody, b = hits[0];
      if (a.isStatic && b.isStatic) { toast('Both bodies are static'); return; }
      const motor = state.hingeMotor;
      const j = addHinge(world, a, b, p.x, p.y, motor ? { enableMotor: true, motorSpeed: motor === 'cw' ? -3 : 3, maxMotorTorque: 400 * Math.max(1, b.mass) } : {});
      select(null, j);
      renderer.spawnBurst(p.x, p.y, '#facc15', 6, 1.5);
    },
  },
  weld: {
    down(p) {
      const hits = world.queryPointAll(p.x, p.y).filter((b) => b.kind !== 'rope');
      if (!hits.length) { toast('Click on a body'); return; }
      const a = hits[1] || world.staticBody, b = hits[0];
      if (a.isStatic && b.isStatic) { toast('Both bodies are static'); return; }
      const breakForce = { unbreakable: Infinity, strong: 4000, weak: 300 }[state.weldStrength];
      const j = addWeld(world, a, b, p.x, p.y, { breakForce });
      select(null, j);
      renderer.spawnBurst(p.x, p.y, '#e2e8f0', 6, 1.5);
    },
  },
  explode: {
    down(p) {
      const [r, s] = { small: [2, 9], medium: [3.5, 14], big: [6, 22] }[state.blast];
      world.explode(p.x, p.y, r, s);
      renderer.spawnRing(p.x, p.y, r);
      renderer.spawnBurst(p.x, p.y, '#fdba74', 24, s * 0.6);
    },
  },
  erase: {
    down(p) { state.drag = { kind: 'erase' }; eraseAt(p); },
    move(p) { if (state.drag) eraseAt(p); },
    up() {},
  },
};

function squareIf(p0, p, shift) {
  if (!shift) return p;
  const s = Math.max(Math.abs(p.x - p0.x), Math.abs(p.y - p0.y));
  return { x: p0.x + Math.sign(p.x - p0.x || 1) * s, y: p0.y + Math.sign(p.y - p0.y || 1) * s };
}

function eraseAt(p) {
  const b = world.queryPoint(p.x, p.y);
  if (b) {
    renderer.spawnBurst(b.x, b.y, b.color, 8, 2);
    world.removeBody(b);
    if (state.selected === b) select(null);
    return;
  }
  const j = jointAt(p);
  if (j) {
    world.removeJoint(j);
    if (state.selectedJoint === j) select(null);
  }
}

// ---------------------------------------------------------------------------
//  Input
// ---------------------------------------------------------------------------

function worldPoint(e) {
  const r = canvas.getBoundingClientRect();
  const sx = e.clientX - r.left, sy = e.clientY - r.top;
  state.mouse.sx = sx; state.mouse.sy = sy;
  const p = cam.toWorld(sx, sy, renderer.w, renderer.h);
  state.mouse.x = p.x; state.mouse.y = p.y;
  return p;
}

const touches = new Map(); // pointerId -> {x, y} (canvas coords) for active touch pointers
const INSTANT_TOOLS = new Set(['hinge', 'weld', 'explode']);
let pending = null; // instant-tool tap deferred until the finger lifts (so a pinch never fires it)

function canvasXY(e) {
  const r = canvas.getBoundingClientRect();
  return { x: e.clientX - r.left, y: e.clientY - r.top };
}

function abortDrag() {
  const d = state.drag;
  if (d && d.kind === 'mouse') world.removeJoint(d.joint);
  canvas.classList.remove('grabbing', 'panning');
  state.drag = null;
  pending = null;
}

function startPinch() {
  const [a, b] = [...touches.values()];
  const mx = (a.x + b.x) / 2, my = (a.y + b.y) / 2;
  state.drag = { kind: 'pinch', d0: Math.max(1, Math.hypot(a.x - b.x, a.y - b.y)), z0: cam.zoom, wm: cam.toWorld(mx, my, renderer.w, renderer.h) };
}

function updatePinch() {
  const d = state.drag;
  const [a, b] = [...touches.values()];
  const mx = (a.x + b.x) / 2, my = (a.y + b.y) / 2;
  cam.zoom = Math.max(3, Math.min(400, d.z0 * Math.hypot(a.x - b.x, a.y - b.y) / d.d0));
  const after = cam.toWorld(mx, my, renderer.w, renderer.h);
  cam.x += d.wm.x - after.x; cam.y += d.wm.y - after.y;
}

canvas.addEventListener('pointerdown', (e) => {
  canvas.focus({ preventScroll: true });
  canvas.setPointerCapture(e.pointerId);
  if (e.pointerType === 'touch') {
    touches.set(e.pointerId, canvasXY(e));
    if (touches.size >= 2) { abortDrag(); if (touches.size === 2) startPinch(); return; }
  }
  const p = worldPoint(e);
  if (e.button === 1 || e.button === 2 || (e.button === 0 && state.spaceDown)) {
    state.drag = { kind: 'pan', sx: state.mouse.sx, sy: state.mouse.sy, cx: cam.x, cy: cam.y, external: true };
    canvas.classList.add('panning');
    e.preventDefault();
    return;
  }
  if (e.button !== 0) return;
  state.drag = null;
  if (e.pointerType === 'touch' && INSTANT_TOOLS.has(state.tool)) {
    pending = { p, e, sx: state.mouse.sx, sy: state.mouse.sy };
    state.drag = { kind: 'none' };
    return;
  }
  toolHandlers[state.tool].down(p, e);
  if (!state.drag) state.drag = { kind: 'none' };
});

canvas.addEventListener('pointermove', (e) => {
  if (e.pointerType === 'touch') {
    if (!touches.has(e.pointerId)) return;
    touches.set(e.pointerId, canvasXY(e));
    const d = state.drag;
    if (d && d.kind === 'pinch') { if (touches.size >= 2) updatePinch(); return; }
    if (d && d.kind === 'pinch-done') return;
  }
  const p = worldPoint(e);
  state.mouse.inside = true;
  const d = state.drag;
  if (pending && Math.hypot(state.mouse.sx - pending.sx, state.mouse.sy - pending.sy) > 12) pending = null; // a drag, not a tap
  if (d && d.kind === 'pan') {
    cam.x = d.cx - (state.mouse.sx - d.sx) / cam.zoom;
    cam.y = d.cy + (state.mouse.sy - d.sy) / cam.zoom;
    return;
  }
  if (d && d.kind !== 'none') toolHandlers[state.tool].move?.(p, e);
  if (state.tool === 'select' || state.tool === 'erase') {
    state.hover = (!d || d.kind === 'none') ? world.queryPoint(p.x, p.y) : state.hover;
  } else state.hover = null;
});

function endDrag(e) {
  if (e.pointerType === 'touch') {
    if (!touches.delete(e.pointerId)) return;
    const d = state.drag;
    if (d && (d.kind === 'pinch' || d.kind === 'pinch-done')) {
      if (touches.size >= 2) startPinch();
      else state.drag = touches.size ? { kind: 'pinch-done' } : null;
      return;
    }
  }
  const d = state.drag;
  if (!d) return;
  const p = worldPoint(e);
  canvas.classList.remove('panning');
  if (pending) {
    const q = pending; pending = null;
    toolHandlers[state.tool].down(q.p, q.e);
    state.drag = null;
    if (e.pointerType === 'touch') state.hover = null;
    return;
  }
  if (d.kind !== 'pan' && d.kind !== 'none') toolHandlers[state.tool].up?.(p, e);
  else if (d.kind === 'none') toolHandlers[state.tool].up?.(p, e);
  state.drag = null;
  if (e.pointerType === 'touch') state.hover = null;
}
canvas.addEventListener('pointerup', endDrag);
canvas.addEventListener('pointercancel', endDrag);
canvas.addEventListener('pointerleave', () => { state.mouse.inside = false; state.hover = null; });
canvas.addEventListener('contextmenu', (e) => e.preventDefault());

canvas.addEventListener('wheel', (e) => {
  e.preventDefault();
  const before = worldPoint(e);
  const f = Math.exp(-e.deltaY * (e.deltaMode === 1 ? 0.05 : 0.0015));
  cam.zoom = Math.max(3, Math.min(400, cam.zoom * f));
  const after = cam.toWorld(state.mouse.sx, state.mouse.sy, renderer.w, renderer.h);
  cam.x += before.x - after.x; cam.y += before.y - after.y;
}, { passive: false });

window.addEventListener('keydown', (e) => {
  if (e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT') return;
  if ($('help').open) return;
  const k = e.key;
  if (k === ' ') { e.preventDefault(); if (!state.spaceDown) { state.spaceDown = true; togglePlay(); } return; }
  if (k === '.') { stepOnce(); return; }
  if (k === 'Tab') { e.preventDefault(); $('panel').classList.toggle('hidden'); updateViewOffset(); return; }
  if (k === '?') { $('help').showModal(); return; }
  if ((k === 'd' || k === 'D') && (e.ctrlKey || e.metaKey)) { e.preventDefault(); duplicateSelected(); return; }
  if (k === 'Delete' || k === 'Backspace') { deleteSelected(); return; }
  if (k === 'Escape') { select(null); setTool('select'); return; }
  if (k >= '1' && k <= '6') { setSpeed(SPEEDS[+k - 1]); return; }
  if (e.ctrlKey || e.metaKey || e.altKey) return;
  const up = k.toUpperCase();
  if (up === 'R') { loadScene(state.scene); return; }
  if (up === 'F') { fitView(); return; }
  const t = TOOLS.find((x) => x.key === up);
  if (t) setTool(t.id);
});
window.addEventListener('keyup', (e) => { if (e.key === ' ') state.spaceDown = false; });

// ---------------------------------------------------------------------------
//  Selection actions
// ---------------------------------------------------------------------------

function duplicateSelected() {
  const b = state.selected;
  if (!b || !b.shape) return;
  const c = new Body(b.shape, b.x + 0.4, b.y + Math.max(0.6, b.shape.radius * 2.1), {
    angle: b.angle, density: b.density, friction: b.friction, restitution: b.restitution, isStatic: b.isStatic,
    breakable: b.breakable, toughness: b.toughness, color: b.color, linearDamping: b.linearDamping, angularDamping: b.angularDamping,
  });
  c.material = b.material;
  world.addBody(c);
  select(c);
}

function deleteSelected() {
  if (state.selected) { world.removeBody(state.selected); select(null); }
  else if (state.selectedJoint) { world.removeJoint(state.selectedJoint); select(null); }
}

/** Screen-space rectangle not covered by the toolbar / right column. */
function viewRect() {
  if (isCompact()) {
    const top = $('topbar').getBoundingClientRect().bottom + 6;
    let bottom = $('toolbar').getBoundingClientRect().top - 6;
    const opts = $('tool-options');
    if (opts.childElementCount) bottom = Math.min(bottom, opts.getBoundingClientRect().top - 6);
    return { left: 8, right: renderer.w - 8, top, bottom: Math.max(top + 100, bottom) };
  }
  const left = 76;
  const rc = $('rightcol').getBoundingClientRect();
  const panelShown = !$('panel').classList.contains('hidden') && getComputedStyle($('panel')).display !== 'none';
  const right = panelShown ? Math.max(left + 200, rc.left - 8) : renderer.w - 12;
  return { left, right, top: 76, bottom: renderer.h - 12 };
}

function isCompact() { return window.matchMedia('(max-width: 760px)').matches; }

function updateViewOffset() {
  const r = viewRect();
  const before = cam.toWorld(renderer.w / 2 + cam.offX, renderer.h / 2, renderer.w, renderer.h);
  cam.offX = (r.left + r.right) / 2 - renderer.w / 2;
  cam.x = before.x; // keep the same world point centred in the visible area
}

function fitView() {
  const bs = world.bodies.filter((b) => b.shape && (b.maxX - b.minX) < 60);
  if (!bs.length) return;
  let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
  for (const b of bs) { x0 = Math.min(x0, b.minX); y0 = Math.min(y0, b.minY); x1 = Math.max(x1, b.maxX); y1 = Math.max(y1, b.maxY); }
  const pad = 1.5, r = viewRect();
  cam.x = (x0 + x1) / 2; cam.y = (y0 + y1) / 2;
  cam.zoom = Math.max(4, Math.min(120, Math.min((r.right - r.left) / (x1 - x0 + pad * 2), (r.bottom - r.top) / (y1 - y0 + pad * 2))));
}

// ---------------------------------------------------------------------------
//  Inspector
// ---------------------------------------------------------------------------

let inspectorRefreshers = [];

function buildInspector() {
  const host = $('tab-inspect');
  host.innerHTML = '';
  const saved = refreshers;
  refreshers = [];
  const b = state.selected, j = state.selectedJoint;
  if (b && !b.removed) host.append(...bodyInspector(b));
  else if (j && !j.removed) host.append(...jointInspector(j));
  else {
    host.append(el('div', { class: 'empty', html: 'Nothing selected.<br>Use the <b>Select</b> tool (V) and click a body or joint to edit its properties.<br><br>Grab bodies to throw them; right-drag to pan; scroll to zoom.' }));
    host.append(sceneInfo());
  }
  inspectorRefreshers = refreshers;
  refreshers = saved;
}

function sceneInfo() {
  const counts = { bodies: 0, static: 0, joints: world.joints.length };
  for (const b of world.bodies) { if (b.isStatic) counts.static++; else counts.bodies++; }
  return section('Scene', el('div', { class: 'readout' },
    el('div', {}, el('small', {}, 'Dynamic'), el('span', {}, String(counts.bodies))),
    el('div', {}, el('small', {}, 'Static'), el('span', {}, String(counts.static))),
    el('div', {}, el('small', {}, 'Joints'), el('span', {}, String(counts.joints))),
    el('div', {}, el('small', {}, 'Scene'), el('span', {}, SCENES[state.scene]?.label || '—')),
  ));
}

function readout(label, fn) {
  const span = el('span');
  refreshers.push(() => { span.textContent = fn(); });
  span.textContent = fn();
  return el('div', {}, el('small', {}, label), span);
}

function shapeName(b) {
  if (b.shape.type === CIRCLE) return 'Circle';
  const n = b.shape.count;
  return n === 4 ? 'Quad' : n === 3 ? 'Triangle' : `Polygon · ${n} sides`;
}

function bodyInspector(b) {
  const badges = el('div', { style: 'display:flex;gap:6px;flex-wrap:wrap;margin-top:4px' });
  const updBadges = () => {
    badges.innerHTML = '';
    if (b.isStatic) badges.append(el('span', { class: 'badge static' }, 'static'));
    else badges.append(el('span', { class: 'badge' + (b.awake ? '' : ' sleep') }, b.awake ? 'awake' : 'sleeping'));
    if (b.breakable) badges.append(el('span', { class: 'badge', style: 'color:#fecaca;border-color:rgba(248,113,113,.35);background:rgba(248,113,113,.1)' }, 'breakable'));
    if (b.kind === 'debris') badges.append(el('span', { class: 'badge sleep' }, 'debris'));
  };
  updBadges();
  refreshers.push(updBadges);
  const sw = el('div', { class: 'sw', style: `background:${b.color || '#94a3b8'}` });
  const head = el('div', { class: 'inspect-head' }, sw, el('div', {}, el('div', { class: 'name' }, `${shapeName(b)}`), el('div', { class: 'sub' }, `Body #${b.id} · ${b.material ? MATERIALS[b.material]?.label || b.material : 'custom'}`), badges));

  const read = section('Live', el('div', { class: 'readout' },
    readout('Mass', () => (b.isStatic ? '∞' : `${fmtN(b.mass)} kg`)),
    readout('Inertia', () => (b.isStatic ? '∞' : `${fmtN(b.inertia, 3)} kg·m²`)),
    readout('Speed', () => `${fmtN(Math.hypot(b.vx, b.vy))} m/s`),
    readout('Angular vel.', () => `${fmtN(b.w)} rad/s`),
    readout('Position', () => `${b.x.toFixed(2)}, ${b.y.toFixed(2)}`),
    readout('Angle', () => `${((b.angle * 180 / Math.PI) % 360).toFixed(1)}°`),
    readout('Kinetic energy', () => `${fmtN(b.kineticEnergy())} J`),
    readout('Contacts · joints', () => `${b.arbs.length} · ${b.joints.length}`),
  ));

  const matSel = el('select', { style: 'width:100%;height:30px' });
  matSel.append(el('option', { value: '' }, 'Custom'));
  for (const [k, m] of Object.entries(MATERIALS)) matSel.append(el('option', { value: k }, m.label));
  matSel.value = b.material || '';
  matSel.addEventListener('change', () => {
    if (!matSel.value) return;
    const o = materialOpts(matSel.value);
    b.material = matSel.value;
    b.friction = o.friction; b.restitution = o.restitution; b.breakable = o.breakable; b.toughness = o.toughness;
    if (!b.isStatic) { b.color = o.color; sw.style.background = b.color; colorIn.value = toHex(b.color); }
    b.setDensity(o.density);
    world.wakeBody(b);
    buildInspector();
  });
  const colorIn = el('input', { type: 'color', value: toHex(b.color) });
  colorIn.addEventListener('input', () => { b.color = colorIn.value; sw.style.background = b.color; });

  const custom = () => { b.material = null; matSel.value = ''; world.wakeBody(b); };
  const props = section('Material',
    el('div', { class: 'row two' }, el('label', {}, 'Preset'), matSel),
    slider({ label: 'Density', min: 0.1, max: 20, log: true, get: () => b.density, set: (v) => { b.setDensity(v); custom(); }, fmt: (v) => v.toFixed(2) }),
    slider({ label: 'Friction', min: 0, max: 1.5, step: 0.01, get: () => b.friction, set: (v) => { b.friction = v; custom(); } }),
    slider({ label: 'Restitution', min: 0, max: 1, step: 0.01, get: () => b.restitution, set: (v) => { b.restitution = v; custom(); } }),
    el('div', { class: 'row two' }, el('label', {}, 'Colour'), colorIn),
  );
  const dyn = section('Dynamics',
    toggle({ label: 'Static (immovable)', get: () => b.isStatic, set: (v) => { b.setStatic(v); if (v) b.color = STATIC_COLOR; else { b.color = b.material && MATERIALS[b.material]?.color || nextColor(); } wakeNeighbours(b); buildInspector(); } }),
    toggle({ label: 'Breakable', get: () => b.breakable, set: (v) => { b.breakable = v; } }),
    slider({ label: 'Toughness', min: 1, max: 40, step: 0.5, get: () => b.toughness, set: (v) => { b.toughness = v; }, fmt: (v) => `${v.toFixed(1)} m/s` }),
    slider({ label: 'Linear damp', min: 0, max: 5, step: 0.05, get: () => b.linearDamping, set: (v) => { b.linearDamping = v; } }),
    slider({ label: 'Angular damp', min: 0, max: 5, step: 0.05, get: () => b.angularDamping, set: (v) => { b.angularDamping = v; } }),
  );
  const actions = section('Actions',
    el('div', { class: 'btn-row three' },
      button('Duplicate', duplicateSelected),
      button('Shatter', () => { if (b.isStatic) b.setStatic(false); const ps = world.fracture(b, b.x, b.y); if (ps.length) { renderer.spawnBurst(b.x, b.y, b.color, 18, 3); select(null); } }),
      button('Stop', () => { b.vx = b.vy = b.w = 0; }),
    ),
    el('div', { class: 'btn-row' },
      button('Spin', () => { world.wakeBody(b); b.w += 10; }),
      button('Delete', deleteSelected, 'btn danger'),
    ),
  );
  return [head, read, props, dyn, actions];
}

function toHex(c) {
  if (!c) return '#94a3b8';
  if (c[0] === '#' && c.length === 7) return c;
  return '#94a3b8';
}

function jointInspector(j) {
  const names = { spring: 'Spring', rod: 'Rigid rod', rope: 'Rope link', hinge: 'Hinge', weld: 'Weld' };
  const name = j.type === 'distance' ? names[j.mode === 'spring' ? 'spring' : j.mode === 'rope' ? 'rope' : 'rod'] : names[j.kind] || j.type;
  const head = el('div', { class: 'inspect-head' },
    el('div', { class: 'sw', style: 'background:linear-gradient(135deg,#facc15,#fb923c)' }),
    el('div', {}, el('div', { class: 'name' }, name), el('div', { class: 'sub' }, `Joint #${j.id} · bodies #${j.a.id || 'world'} ↔ #${j.b?.id || 'world'}`)));
  const live = section('Live', el('div', { class: 'readout' },
    readout('Force', () => `${fmtN(j.force)} N`),
    readout('Break at', () => (j.breakForce === Infinity ? '∞' : `${fmtN(j.breakForce)} N`)),
    ...(j.type === 'distance' ? [readout('Length', () => `${(j.currentLength ?? j.length).toFixed(3)} m`), readout('Rest length', () => `${j.length.toFixed(3)} m`)] : []),
    ...(j.type === 'revolute' ? [readout('Relative ω', () => `${fmtN(j.b.w - j.a.w)} rad/s`), readout('Motor', () => (j.enableMotor ? 'on' : 'off'))] : []),
  ));
  const wake = () => { world.wakeBody(j.a); if (j.b) world.wakeBody(j.b); };
  const params = [];
  if (j.type === 'distance') {
    params.push(slider({ label: 'Rest length', min: 0.05, max: 30, log: true, get: () => j.length, set: (v) => { j.length = v; wake(); }, fmt: (v) => `${v.toFixed(2)} m` }));
    if (j.mode === 'spring') {
      params.push(slider({ label: 'Stiffness', min: 0.5, max: 50000, log: true, get: () => j.stiffness, set: (v) => { j.stiffness = v; wake(); }, fmt: (v) => `${fmtN(v, 0)}` }));
      params.push(slider({ label: 'Damping', min: 0.01, max: 2000, log: true, get: () => Math.max(0.01, j.damping), set: (v) => { j.damping = v; wake(); }, fmt: (v) => fmtN(v, 2) }));
    }
  }
  if (j.type === 'revolute') {
    params.push(toggle({ label: 'Motor', get: () => j.enableMotor, set: (v) => { j.enableMotor = v; wake(); } }));
    params.push(slider({ label: 'Motor speed', min: -20, max: 20, step: 0.1, get: () => j.motorSpeed, set: (v) => { j.motorSpeed = v; wake(); }, fmt: (v) => `${v.toFixed(1)} r/s` }));
    params.push(slider({ label: 'Max torque', min: 1, max: 100000, log: true, get: () => j.maxMotorTorque, set: (v) => { j.maxMotorTorque = v; wake(); }, fmt: (v) => fmtN(v, 0) }));
  }
  const breakable = section('Breaking',
    toggle({ label: 'Can break', get: () => j.breakForce !== Infinity, set: (v) => { j.breakForce = v ? 2000 : Infinity; if (j.type === 'weld') j.breakTorque = v ? 500 : Infinity; buildInspector(); } }),
    ...(j.breakForce !== Infinity ? [slider({ label: 'Break force', min: 10, max: 100000, log: true, get: () => j.breakForce, set: (v) => { j.breakForce = v; if (j.type === 'weld') j.breakTorque = v * 0.25; }, fmt: (v) => `${fmtN(v, 0)} N` })] : []),
    toggle({ label: 'Bodies collide', get: () => j.collideConnected, set: (v) => { j.collideConnected = v; wake(); } }),
  );
  const actions = section('Actions', el('div', { class: 'btn-row' },
    button('Select body A', () => select(j.a === world.staticBody ? null : j.a)),
    button('Delete joint', deleteSelected, 'btn danger')));
  return [head, live, ...(params.length ? [section('Parameters', ...params)] : []), breakable, actions];
}

// ---------------------------------------------------------------------------
//  World / Spawn / Debug tabs
// ---------------------------------------------------------------------------

function buildWorldTab() {
  const host = $('tab-world');
  host.innerHTML = '';
  host.append(
    section('Gravity',
      chips([['earth', 'Earth'], ['moon', 'Moon'], ['jupiter', 'Jupiter'], ['zero', 'Zero-g'], ['flip', 'Inverted'], ['side', 'Sideways']],
        () => gravityPreset(), (v) => { const g = { earth: [0, -9.81], moon: [0, -1.62], jupiter: [0, -24.8], zero: [0, 0], flip: [0, 9.81], side: [6, -6] }[v]; world.gravityX = g[0]; world.gravityY = g[1]; world.wakeAll(); }),
      slider({ label: 'Gravity X', min: -30, max: 30, step: 0.1, get: () => world.gravityX, set: (v) => { world.gravityX = v; world.wakeAll(); }, fmt: (v) => `${v.toFixed(1)}` }),
      slider({ label: 'Gravity Y', min: -30, max: 30, step: 0.1, get: () => world.gravityY, set: (v) => { world.gravityY = v; world.wakeAll(); }, fmt: (v) => `${v.toFixed(2)}` }),
      slider({ label: 'Air drag', min: 0, max: 3, step: 0.01, get: () => world.airDrag, set: (v) => { world.airDrag = v; }, fmt: (v) => `${v.toFixed(2)} /s` }),
    ),
    section('Time',
      slider({ label: 'Time scale', min: 0, max: 4, step: 0.05, get: () => state.timeScale, set: (v) => setSpeed(v), fmt: (v) => `${v.toFixed(2)}×` }),
      slider({ label: 'Substeps', min: 1, max: 8, step: 1, get: () => world.substeps, set: (v) => { world.substeps = v; }, fmt: (v) => `${v} (${Math.round(60 * v)} Hz)` }),
      toggle({ label: 'Render interpolation', get: () => state.interpolate, set: (v) => { state.interpolate = v; } }),
    ),
    section('Solver',
      slider({ label: 'Velocity iters', min: 1, max: 40, step: 1, get: () => world.velocityIterations, set: (v) => { world.velocityIterations = v; }, fmt: (v) => `${v}` }),
      slider({ label: 'Position iters', min: 0, max: 10, step: 1, get: () => world.positionIterations, set: (v) => { world.positionIterations = v; }, fmt: (v) => `${v}` }),
      slider({ label: 'Correction β', min: 0.02, max: 0.8, step: 0.01, get: () => world.baumgarte, set: (v) => { world.baumgarte = v; } }),
      toggle({ label: 'Warm starting', get: () => world.warmStarting, set: (v) => { world.warmStarting = v; } }),
      toggle({ label: 'Island sleeping', get: () => world.allowSleep, set: (v) => { world.allowSleep = v; if (!v) world.wakeAll(); } }),
      toggle({ label: 'Fracture', get: () => world.enableFracture, set: (v) => { world.enableFracture = v; } }),
      el('div', { class: 'btn-row' }, button('Reset solver', () => { Object.assign(world, WORLD_DEFAULTS); world.wakeAll(); }), button('Wake all', () => world.wakeAll())),
    ),
  );
}

function gravityPreset() {
  const g = [world.gravityX, world.gravityY];
  const eq = (a, b) => Math.abs(a[0] - b[0]) < 1e-6 && Math.abs(a[1] - b[1]) < 1e-6;
  for (const [k, v] of Object.entries({ earth: [0, -9.81], moon: [0, -1.62], jupiter: [0, -24.8], zero: [0, 0], flip: [0, 9.81], side: [6, -6] })) if (eq(g, v)) return k;
  return null;
}

function buildSpawnTab() {
  const host = $('tab-spawn');
  host.innerHTML = '';
  const sp = state.spawn;
  host.append(
    section('Drop objects',
      slider({ label: 'Count', min: 10, max: 2000, step: 10, get: () => sp.count, set: (v) => { sp.count = v; }, fmt: (v) => `${v}` }),
      slider({ label: 'Size', min: 0.12, max: 1.2, step: 0.01, get: () => sp.size, set: (v) => { sp.size = v; }, fmt: (v) => `${v.toFixed(2)} m` }),
      el('div', { style: 'margin:8px 0' }, chips([['mixed', 'Mixed'], ['circles', 'Circles'], ['boxes', 'Boxes'], ['polys', 'Polygons']], () => sp.shape, (v) => { sp.shape = v; })),
      el('div', { style: 'margin:8px 0' }, chips(Object.entries(MATERIALS).map(([k, m]) => [k, m.label, m.color || 'rainbow']), () => state.material, (v) => { state.material = v; })),
      el('div', { class: 'btn-row' }, button(`Drop`, () => spawnMany(sp.count), 'btn primary'), button('+500 mixed', () => { const s = sp.shape; sp.shape = 'mixed'; spawnMany(500); sp.shape = s; })),
    ),
    section('Bulk',
      el('div', { class: 'btn-row' },
        button('Remove dynamic', () => { for (const b of world.bodies.slice()) if (!b.isStatic) world.removeBody(b); for (const j of world.joints.slice()) world.removeJoint(j); select(null); }),
        button('Shatter all', () => { let n = 0; for (const b of world.bodies.slice()) if (b.breakable && !b.isStatic && n < 60) { world.fracture(b, b.x, b.y); n++; } toast(n ? `Shattered ${n} bodies` : 'No breakable bodies'); }),
      ),
      el('div', { class: 'btn-row' },
        button('Wake all', () => world.wakeAll()),
        button('Make all breakable', () => { for (const b of world.bodies) if (!b.isStatic && b.shape && b.kind !== 'rope') { b.breakable = true; b.toughness = Math.min(b.toughness, 6); } toast('Everything is fragile now'); }),
      ),
    ),
    section('Scenes', ...Object.entries(SCENES).map(([k, s]) => el('button', { class: 'btn', style: 'width:100%;margin:3px 0;justify-content:flex-start', onclick: () => loadScene(k) }, s.label))),
  );
}

function spawnMany(n) {
  const sp = state.spawn;
  const r = viewRect();
  const left = cam.toWorld(r.left + 20, 0, renderer.w, renderer.h).x, right = cam.toWorld(r.right - 20, 0, renderer.w, renderer.h).x;
  const top = cam.toWorld(0, r.top + 60, renderer.w, renderer.h).y;
  const s = sp.size, gap = s * 2.3;
  const cols = Math.max(1, Math.floor((right - left) / gap));
  let made = 0;
  for (let i = 0; i < n; i++) {
    if (world.bodies.length >= world.maxBodies) { toast(`Body limit (${world.maxBodies}) reached`); break; }
    const x = left + (i % cols + 0.5) * gap + (Math.random() - 0.5) * s * 0.3;
    const y = top + Math.floor(i / cols) * gap;
    const r = s * (0.75 + Math.random() * 0.5);
    let kind = sp.shape;
    if (kind === 'mixed') kind = ['circles', 'boxes', 'polys'][(Math.random() * 3) | 0];
    if (kind === 'circles') addCircle(world, x, y, r, state.material);
    else if (kind === 'boxes') addBox(world, x, y, r * 1.6, r * (1.1 + Math.random() * 0.7), state.material, { angle: Math.random() * 3 });
    else addRegular(world, x, y, 3 + ((Math.random() * 6) | 0), r * 1.1, state.material, { angle: Math.random() * 3 });
    made++;
  }
  toast(`Dropped ${made} bodies`);
}

function buildDebugTab() {
  const host = $('tab-debug');
  host.innerHTML = '';
  const o = renderer.opts;
  const benchOut = el('div', { class: 'readout', style: 'grid-template-columns:1fr' });
  host.append(
    section('Draw',
      toggle({ label: 'Grid', get: () => o.grid, set: (v) => { o.grid = v; } }),
      toggle({ label: 'Joints & ropes', get: () => o.joints, set: (v) => { o.joints = v; } }),
      toggle({ label: 'Tint sleeping bodies', get: () => o.sleep, set: (v) => { o.sleep = v; } }),
      toggle({ label: 'Contact points & normals', get: () => o.contacts, set: (v) => { o.contacts = v; } }),
      toggle({ label: 'Bounding boxes (AABB)', get: () => o.aabbs, set: (v) => { o.aabbs = v; } }),
      toggle({ label: 'Velocity vectors', get: () => o.velocities, set: (v) => { o.velocities = v; } }),
      toggle({ label: 'Centres of mass', get: () => o.com, set: (v) => { o.com = v; } }),
    ),
    section('Engine counters', el('div', { class: 'readout' },
      readout('Broadphase pairs', () => String(world.stats.pairs)),
      readout('Contact points', () => String(world.stats.contacts)),
      readout('Arbiters', () => String(world.stats.arbiters)),
      readout('Sweep axis', () => (world.sapAxis ? 'Y' : 'X')),
      readout('Momentum |p|', () => { const m = world.totalMomentum(); return `${fmtN(Math.hypot(m.px, m.py))}`; }),
      readout('Total energy', () => `${fmtN(world.totalEnergy(), 1)} J`),
    )),
    section('Benchmark',
      el('p', { style: 'color:#aab6c8;margin:0 0 8px;font-size:12px;line-height:1.5' }, 'Runs headless piles of mixed bodies (all awake) in a separate world and reports the mean step time. The visible simulation pauses meanwhile.'),
      button('Run benchmark', () => runBenchmark(benchOut), 'btn primary'),
      el('div', { style: 'height:8px' }),
      benchOut,
    ),
  );
}

async function runBenchmark(out) {
  const wasRunning = state.running;
  state.running = false; syncPlay();
  out.innerHTML = '';
  for (const n of [500, 1000, 2000]) {
    const line = el('div', {}, el('small', {}, `${n} bodies`), el('span', {}, 'running…'));
    out.append(line);
    await new Promise((r) => setTimeout(r, 30));
    const w = new World();
    w.allowSleep = false;
    const width = Math.max(20, Math.sqrt(n) * 1.6);
    w.addBody(new Body(boxShape(width + 2, 1), 0, -0.5, { isStatic: true }));
    w.addBody(new Body(boxShape(1, 80), -width / 2 - 0.5, 40, { isStatic: true }));
    w.addBody(new Body(boxShape(1, 80), width / 2 + 0.5, 40, { isStatic: true }));
    const cols = Math.floor(width / 0.8);
    for (let i = 0; i < n; i++) {
      const r = 0.22 + Math.random() * 0.12;
      const s = Math.random() < 0.4 ? circleShape(r) : regularPolygonShape(3 + ((Math.random() * 6) | 0), r * 1.1);
      w.addBody(new Body(s, (i % cols - cols / 2 + 0.5) * 0.8, 1 + Math.floor(i / cols) * 0.8, { angle: Math.random() * 6 }));
    }
    for (let i = 0; i < 90; i++) w.step(FIXED_DT);
    let t = 0, worst = 0, contacts = 0;
    const N = 120;
    for (let i = 0; i < N; i++) { w.step(FIXED_DT); t += w.stats.total; worst = Math.max(worst, w.stats.total); contacts += w.stats.contacts; }
    line.lastChild.textContent = `${(t / N).toFixed(2)} ms/step · worst ${worst.toFixed(1)} · ${Math.round(contacts / N)} contacts · ${Math.round(1000 / (t / N))} steps/s`;
  }
  state.running = wasRunning; syncPlay();
}

// ---------------------------------------------------------------------------
//  Top bar
// ---------------------------------------------------------------------------

const SPEEDS = [0.1, 0.25, 0.5, 1, 2, 4];

function setSpeed(v) {
  state.timeScale = v;
  for (const b of $('speed-seg').children) b.classList.toggle('on', Math.abs(+b.dataset.v - v) < 1e-9);
}

function syncPlay() {
  $('btn-play').innerHTML = icon(state.running ? 'pause' : 'play');
  if (state.tool === 'select') buildToolOptions();
}

function togglePlay() { state.running = !state.running; syncPlay(); }

function stepOnce() {
  state.running = false; syncPlay();
  world.step(FIXED_DT);
  lastPhysMs = world.stats.total;
}

function buildTopbar() {
  $('btn-play').addEventListener('click', togglePlay);
  $('btn-step').innerHTML = icon('step');
  $('btn-step').addEventListener('click', stepOnce);
  $('btn-reset').innerHTML = icon('reset');
  $('btn-reset').addEventListener('click', () => loadScene(state.scene));
  $('btn-clear').innerHTML = icon('clear');
  $('btn-clear').addEventListener('click', () => {
    for (const j of world.joints.slice()) world.removeJoint(j);
    for (const b of world.bodies.slice()) if (!(b.isStatic && b.maxX - b.minX > 30)) world.removeBody(b);
    select(null);
    toast('Cleared');
  });
  $('btn-help').innerHTML = icon('help');
  $('btn-help').addEventListener('click', () => $('help').showModal());
  $('btn-panel').innerHTML = icon('panel');
  $('btn-panel').addEventListener('click', () => { $('panel').classList.toggle('hidden'); updateViewOffset(); });
  const seg = $('speed-seg');
  for (const v of SPEEDS) {
    const b = el('button', { 'data-v': v, title: `${v}× speed` }, `${v}×`);
    b.addEventListener('click', () => setSpeed(v));
    seg.append(b);
  }
  const sel = $('scene-select');
  for (const [k, s] of Object.entries(SCENES)) sel.append(el('option', { value: k }, s.label));
  sel.addEventListener('change', () => { loadScene(sel.value); canvas.focus(); });
  for (const t of document.querySelectorAll('.tab')) t.addEventListener('click', () => showTab(t.dataset.tab));
  $('btn-stats-collapse').innerHTML = icon('collapse');
  $('btn-stats-collapse').addEventListener('click', () => {
    const s = $('stats');
    s.classList.toggle('collapsed');
    $('btn-stats-collapse').innerHTML = icon(s.classList.contains('collapsed') ? 'expand' : 'collapse');
  });
  syncPlay();
  setSpeed(1);
}

function showTab(name) {
  for (const t of document.querySelectorAll('.tab')) t.classList.toggle('active', t.dataset.tab === name);
  for (const b of document.querySelectorAll('.tab-body')) b.classList.toggle('hidden', b.id !== `tab-${name}`);
  if (name === 'inspect' && !state.selected && !state.selectedJoint) buildInspector();
}

function loadScene(name) {
  if (!SCENES[name]) name = 'playground';
  state.scene = name;
  $('scene-select').value = name;
  world.clear();
  Object.assign(world, WORLD_DEFAULTS);
  const sc = SCENES[name];
  sc.setup?.(world);
  const c = sc.build(world);
  renderer.resize();
  updateViewOffset();
  if (c) {
    cam.x = c.x; cam.y = c.y; cam.zoom = c.zoom;
    // scene zooms are authored for a ~1050 px wide visible area
    const r = viewRect();
    cam.zoom *= Math.max(0.2, Math.min(1.25, (r.right - r.left) / 1050, (r.bottom - r.top) / 780));
  }
  renderer.particles.length = 0;
  select(null);
  refreshAll();
  history.replaceState(null, '', `#${name}`);
}

function refreshAll() { for (const f of refreshers) f(); for (const f of inspectorRefreshers) f(); }

// ---------------------------------------------------------------------------
//  Stats HUD
// ---------------------------------------------------------------------------

const PHASES = [['broad', 'broadphase', '#38bdf8'], ['narrow', 'narrowphase', '#a78bfa'], ['solve', 'solver', '#f472b6'], ['integrate', 'integrate', '#34d399'], ['post', 'post / sleep', '#fbbf24']];
const graphN = 180;
const graphPhys = new Float32Array(graphN), graphRender = new Float32Array(graphN);
let graphHead = 0;
const phaseAcc = { broad: 0, narrow: 0, solve: 0, integrate: 0, post: 0 };
let lastPhysMs = 0, smoothPhys = 0, smoothRender = 0, smoothFps = 60, stepsThisFrame = 0;

function buildStats() {
  const bd = $('st-breakdown'), lg = $('st-legend');
  for (const [k, label, col] of PHASES) {
    bd.append(el('i', { 'data-k': k, style: `background:${col};width:0` }));
    lg.append(el('span', {}, el('b', { style: `background:${col}` }), `${label} `, el('em', { 'data-k': k }, '0.00')));
  }
}

function updateStats(frameMs, renderMs) {
  smoothFps += (1000 / Math.max(frameMs, 0.1) - smoothFps) * 0.08;
  smoothPhys += (lastPhysMs - smoothPhys) * 0.15;
  smoothRender += (renderMs - smoothRender) * 0.15;
  graphPhys[graphHead] = lastPhysMs; graphRender[graphHead] = renderMs;
  graphHead = (graphHead + 1) % graphN;
  if (frameCount % 6) return;
  $('st-fps').textContent = Math.round(Math.min(smoothFps, 999));
  $('st-phys').textContent = smoothPhys.toFixed(2);
  $('st-render').textContent = smoothRender.toFixed(2);
  const tot = Object.values(phaseAcc).reduce((a, b) => a + b, 0) || 1;
  for (const [k] of PHASES) {
    $('st-breakdown').querySelector(`[data-k=${k}]`).style.width = `${(100 * phaseAcc[k] / tot).toFixed(1)}%`;
    $('st-legend').querySelector(`em[data-k=${k}]`).textContent = (phaseAcc[k] / Math.max(1, phaseFrames)).toFixed(2);
  }
  for (const k in phaseAcc) phaseAcc[k] = 0;
  phaseFrames = 0;
  if (!$('stats').classList.contains('collapsed')) drawGraph();
  const s = world.stats;
  let dynamic = 0, sleeping = 0;
  for (const b of world.bodies) if (!b.isStatic) { dynamic++; if (!b.awake) sleeping++; }
  $('st-kv').innerHTML = [
    ['bodies', world.bodies.length], ['awake', dynamic - sleeping], ['sleeping', sleeping],
    ['contacts', s.contacts], ['pairs', s.pairs], ['joints', world.joints.length],
    ['steps/frame', stepsThisFrame], ['sim time', `${world.time.toFixed(1)}s`], ['drawn', renderer.drawn ?? 0],
  ].map(([k, v]) => `<div>${k}<span>${v}</span></div>`).join('');
}

function drawGraph() {
  const c = $('st-graph'), g = c.getContext('2d');
  const W = c.width, H = c.height;
  g.clearRect(0, 0, W, H);
  let max = 16.7;
  for (let i = 0; i < graphN; i++) max = Math.max(max, graphPhys[i] + graphRender[i]);
  max *= 1.1;
  const x = (i) => (i / (graphN - 1)) * W;
  const y = (v) => H - (v / max) * H;
  // render (stacked on physics)
  const area = (top, bottom, col) => {
    g.beginPath();
    for (let i = 0; i < graphN; i++) { const k = (graphHead + i) % graphN; g.lineTo(x(i), y(top(k))); }
    for (let i = graphN - 1; i >= 0; i--) { const k = (graphHead + i) % graphN; g.lineTo(x(i), y(bottom(k))); }
    g.closePath(); g.fillStyle = col; g.fill();
  };
  area((k) => graphPhys[k] + graphRender[k], (k) => graphPhys[k], 'rgba(148,163,184,0.35)');
  area((k) => graphPhys[k], () => 0, 'rgba(124,156,255,0.75)');
  // 60 fps budget line
  g.strokeStyle = 'rgba(251,191,36,0.7)'; g.setLineDash([6, 6]); g.lineWidth = 2;
  g.beginPath(); g.moveTo(0, y(16.67)); g.lineTo(W, y(16.67)); g.stroke(); g.setLineDash([]);
  g.font = '19px ui-monospace, monospace';
  g.fillStyle = 'rgba(251,191,36,0.95)';
  g.fillText('16.7 ms', 8, Math.min(H - 6, y(16.67) + 22));
  g.textAlign = 'right';
  g.fillStyle = 'rgba(165,185,255,1)'; g.fillText('■ physics', W - 112, H - 8);
  g.fillStyle = 'rgba(170,182,200,0.95)'; g.fillText('■ render', W - 6, H - 8);
  g.textAlign = 'left';
}

// ---------------------------------------------------------------------------
//  Overlay (tool previews)
// ---------------------------------------------------------------------------

function drawOverlay(ctx, z) {
  const d = state.drag;
  ctx.lineWidth = 1.6 / z;
  ctx.strokeStyle = 'rgba(142,169,255,0.95)';
  ctx.fillStyle = 'rgba(124,156,255,0.16)';
  if (d && d.kind === 'shape' && state.tool === 'box') {
    const { p0, p1 } = d;
    ctx.beginPath(); ctx.rect(Math.min(p0.x, p1.x), Math.min(p0.y, p1.y), Math.abs(p1.x - p0.x), Math.abs(p1.y - p0.y));
    ctx.fill(); ctx.stroke();
    label(ctx, z, `${Math.abs(p1.x - p0.x).toFixed(2)} × ${Math.abs(p1.y - p0.y).toFixed(2)} m`, p1.x, p1.y);
  } else if (d && d.kind === 'shape' && state.tool === 'circle') {
    const r = Math.hypot(d.p1.x - d.p0.x, d.p1.y - d.p0.y);
    ctx.beginPath(); ctx.arc(d.p0.x, d.p0.y, r, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(d.p0.x, d.p0.y); ctx.lineTo(d.p1.x, d.p1.y); ctx.stroke();
    label(ctx, z, `r = ${r.toFixed(2)} m`, d.p1.x, d.p1.y);
  } else if (d && d.kind === 'stroke') {
    ctx.beginPath();
    d.pts.forEach((p, i) => (i ? ctx.lineTo(p.x, p.y) : ctx.moveTo(p.x, p.y)));
    ctx.stroke();
  } else if (d && d.kind === 'link') {
    ctx.setLineDash([8 / z, 6 / z]);
    ctx.beginPath(); ctx.moveTo(d.p0.x, d.p0.y); ctx.lineTo(d.p1.x, d.p1.y); ctx.stroke();
    ctx.setLineDash([]);
    for (const p of [d.p0, d.p1]) { ctx.beginPath(); ctx.arc(p.x, p.y, 4 / z, 0, Math.PI * 2); ctx.fillStyle = '#8ea9ff'; ctx.fill(); }
    label(ctx, z, `${Math.hypot(d.p1.x - d.p0.x, d.p1.y - d.p0.y).toFixed(2)} m`, d.p1.x, d.p1.y);
  }
  // cursor reticle for point tools
  if (state.mouse.inside && !d && ['hinge', 'weld', 'explode'].includes(state.tool)) {
    const m = state.mouse;
    if (state.tool === 'explode') {
      const r = { small: 2, medium: 3.5, big: 6 }[state.blast];
      ctx.beginPath(); ctx.arc(m.x, m.y, r, 0, Math.PI * 2);
      ctx.setLineDash([6 / z, 6 / z]); ctx.strokeStyle = 'rgba(253,186,116,0.7)'; ctx.stroke(); ctx.setLineDash([]);
    } else {
      ctx.beginPath(); ctx.arc(m.x, m.y, 6 / z, 0, Math.PI * 2); ctx.stroke();
    }
  }
}

function label(ctx, z, text, x, y) {
  ctx.save();
  ctx.translate(x, y);
  ctx.scale(1 / z, -1 / z);
  ctx.font = '12px ui-monospace, monospace';
  const w = ctx.measureText(text).width + 12;
  ctx.fillStyle = 'rgba(15,20,34,0.9)';
  ctx.fillRect(12, -28, w, 20);
  ctx.fillStyle = '#e2e8f0';
  ctx.fillText(text, 18, -14);
  ctx.restore();
}

// ---------------------------------------------------------------------------
//  Main loop
// ---------------------------------------------------------------------------

let acc = 0, last = performance.now(), frameCount = 0, phaseFrames = 0;
const uiState = { hover: null, selected: null, selectedJoint: null, drawOverlay, dt: 1 / 60 };

function frame(now) {
  const frameMs = now - last;
  const dt = Math.min(0.1, frameMs / 1000);
  last = now;
  frameCount++;

  stepsThisFrame = 0;
  let phys = 0;
  if (state.running) {
    acc += dt * state.timeScale;
    while (acc >= FIXED_DT && stepsThisFrame < MAX_STEPS_PER_FRAME) {
      world.step(FIXED_DT);
      acc -= FIXED_DT;
      stepsThisFrame++;
      phys += world.stats.total;
      for (const k in phaseAcc) phaseAcc[k] += world.stats[k];
    }
    if (stepsThisFrame === MAX_STEPS_PER_FRAME) acc = 0; // avoid spiral of death
    lastPhysMs = phys;
  }
  phaseFrames++;

  // visual effects for engine events
  if (world.events.length) {
    for (const ev of world.events) {
      if (ev.type === 'fracture') renderer.spawnBurst(ev.x, ev.y, ev.color, 10 + ev.n * 2, 3);
      else if (ev.type === 'break') renderer.spawnBurst(ev.x, ev.y, '#f8fafc', 6, 2);
    }
    world.events.length = 0;
  }
  if (state.selected?.removed) select(null);
  if (state.selectedJoint?.removed) select(null);

  const alpha = state.running && state.interpolate ? acc / FIXED_DT : 1;
  uiState.hover = state.hover; uiState.selected = state.selected; uiState.selectedJoint = state.selectedJoint;
  uiState.dt = state.running ? dt * Math.min(1, state.timeScale) : 0;
  const t0 = performance.now();
  renderer.render(world, alpha, uiState);
  const renderMs = performance.now() - t0;

  if (frameCount % 6 === 0) for (const f of inspectorRefreshers) f();
  if (frameCount % 15 === 0) for (const f of refreshers) f();
  updateStats(frameMs, renderMs);
  requestAnimationFrame(frame);
}

// ---------------------------------------------------------------------------
//  Boot
// ---------------------------------------------------------------------------

buildTopbar();
buildToolbar();
buildStats();
buildWorldTab();
buildSpawnTab();
buildDebugTab();
setTool('select');
if (isCompact()) {
  $('panel').classList.add('hidden');
  $('stats').classList.add('collapsed');
  $('btn-stats-collapse').innerHTML = icon('expand');
}
loadScene(location.hash.slice(1) || 'playground');
window.addEventListener('resize', () => { renderer.resize(); updateViewOffset(); });
window.addEventListener('hashchange', () => { const n = location.hash.slice(1); if (SCENES[n] && n !== state.scene) loadScene(n); });
window.__sandbox = { world, state, renderer, loadScene, setTool }; // handy for console tinkering & tests
requestAnimationFrame(frame);
