// Materials, construction helpers and the built-in scene library.
import {
  Body, circleShape, boxShape, polygonShape, regularPolygonShape,
  DistanceJoint, RevoluteJoint, WeldJoint,
} from './engine.js';

export const MATERIALS = {
  toy:    { label: 'Toy',    density: 1.0, friction: 0.5,  restitution: 0.2,  color: null },
  wood:   { label: 'Wood',   density: 0.7, friction: 0.6,  restitution: 0.15, color: '#c99a62' },
  stone:  { label: 'Stone',  density: 2.4, friction: 0.8,  restitution: 0.05, color: '#a3acb8', breakable: true, toughness: 7 },
  glass:  { label: 'Glass',  density: 2.5, friction: 0.3,  restitution: 0.2,  color: '#8fe3f0', breakable: true, toughness: 3.5 },
  rubber: { label: 'Rubber', density: 1.1, friction: 0.95, restitution: 0.85, color: '#ef6a83' },
  steel:  { label: 'Steel',  density: 7.8, friction: 0.4,  restitution: 0.1,  color: '#7f9cc4' },
  ice:    { label: 'Ice',    density: 0.9, friction: 0.02, restitution: 0.05, color: '#d4f0ff' },
};

export const PALETTE = ['#7aa2ff', '#ff8a7a', '#ffd166', '#6ee7b7', '#c08bff', '#5ad1e6', '#ff9fd2', '#a3e635', '#fbbf24', '#f472b6'];
export const STATIC_COLOR = '#334155';

let paletteIndex = 0;
export function nextColor() { return PALETTE[paletteIndex++ % PALETTE.length]; }

export function materialOpts(name = 'toy', extra = {}) {
  const m = MATERIALS[name] || MATERIALS.toy;
  return {
    density: m.density, friction: m.friction, restitution: m.restitution,
    breakable: !!m.breakable, toughness: m.toughness ?? 7,
    color: m.color || nextColor(), material: name, ...extra,
  };
}

function finish(world, body, opts) {
  body.material = opts.material || null;
  return world.addBody(body);
}

export function addBox(world, x, y, w, h, mat = 'toy', extra = {}) {
  const o = materialOpts(mat, extra);
  if (o.isStatic && !extra.color) o.color = STATIC_COLOR;
  return finish(world, new Body(boxShape(w, h), x, y, o), o);
}

export function addCircle(world, x, y, r, mat = 'toy', extra = {}) {
  const o = materialOpts(mat, extra);
  if (o.isStatic && !extra.color) o.color = STATIC_COLOR;
  return finish(world, new Body(circleShape(r), x, y, o), o);
}

export function addPolygon(world, worldPoints, mat = 'toy', extra = {}) {
  const shape = polygonShape(worldPoints);
  if (!shape) return null;
  const o = materialOpts(mat, extra);
  if (o.isStatic && !extra.color) o.color = STATIC_COLOR;
  return finish(world, new Body(shape, shape.cx, shape.cy, o), o);
}

export function addRegular(world, x, y, sides, r, mat = 'toy', extra = {}) {
  const o = materialOpts(mat, extra);
  return finish(world, new Body(regularPolygonShape(sides, r), x, y, o), o);
}

export function randomConvex(x, y, size, rnd = Math.random) {
  const n = 5 + ((rnd() * 4) | 0);
  const pts = [];
  for (let i = 0; i < n; i++) {
    const a = (i / n) * Math.PI * 2 + rnd() * 0.6;
    const r = size * (0.6 + rnd() * 0.5);
    pts.push({ x: x + Math.cos(a) * r, y: y + Math.sin(a) * r });
  }
  return pts;
}

export function ground(world, y = 0, w = 120, h = 2) {
  return addBox(world, 0, y - h / 2, w, h, 'stone', { isStatic: true, breakable: false, friction: 0.7, color: STATIC_COLOR });
}

/** Spring tuned to a natural frequency given the lighter attached mass. */
export function addSpring(world, a, b, ax, ay, bx, by, { hz = 1.6, zeta = 0.08, breakForce = Infinity } = {}) {
  const masses = [a, b].filter((x) => !x.isStatic).map((x) => x.mass);
  const m = masses.length ? Math.min(...masses) : 1;
  const omega = 2 * Math.PI * hz;
  const k = m * omega * omega;
  const c = 2 * zeta * Math.sqrt(k * m);
  return world.addJoint(new DistanceJoint(a, b, ax, ay, bx, by, { mode: 'spring', stiffness: k, damping: c, breakForce, kind: 'spring' }));
}

/**
 * Rope: a chain of particles linked by one-sided distance constraints.
 * Endpoints attach to `a`/`b` (bodies or world.staticBody) or hang free when null.
 *
 * Long-range tethers (one hidden one-sided constraint from the attached start to every
 * particle, length = rest length along the rope) keep the chain inextensible whatever the
 * iteration count or load; plain Gauss-Seidel would let a 30-link chain stretch like a spring.
 */
export function addRope(world, ax, ay, bx, by, a = null, b = null, { seg = 0.22, slack = 1.04, radius = 0.07, density = 3, color = '#d6b38a', breakForce = Infinity, tethers = true } = {}) {
  const len = Math.hypot(bx - ax, by - ay);
  const n = Math.max(2, Math.ceil(len / seg));
  const group = -(1000 + Math.floor(Math.random() * 1e9)); // particles never collide with each other
  const parts = [];
  for (let i = 1; i < n; i++) {
    const t = i / n;
    const p = new Body(circleShape(radius), ax + (bx - ax) * t, ay + (by - ay) * t, {
      density, friction: 0.6, restitution: 0, group, color, kind: 'rope', angularDamping: 0.5,
    });
    world.addBody(p);
    parts.push(p);
  }
  const linkLen = (len / n) * slack;
  const chain = [];
  let prev = a, px = ax, py = ay;
  if (!prev) { prev = parts.shift(); px = prev.x; py = prev.y; } // free start
  const start = prev, sx = px, sy = py;
  for (const p of parts) {
    chain.push(world.addJoint(new DistanceJoint(prev, p, px, py, p.x, p.y, { mode: 'rope', length: linkLen, kind: 'rope', color, breakForce })));
    prev = p; px = p.x; py = p.y;
  }
  if (b) chain.push(world.addJoint(new DistanceJoint(prev, b, px, py, bx, by, { mode: 'rope', length: linkLen, kind: 'rope', color, breakForce })));
  if (tethers && a) {
    const list = [];
    const targets = b ? [...parts, b] : parts;
    targets.forEach((t, i) => {
      const tx = t === b ? bx : t.x, ty = t === b ? by : t.y;
      const L = linkLen * (i + 1);
      list.push(world.addJoint(new DistanceJoint(start, t, sx, sy, tx, ty, { mode: 'rope', length: L, kind: 'tether' })));
    });
    for (const j of chain) j.linked = list;
  }
  return { parts, chain };
}

export function addHinge(world, a, b, x, y, opts = {}) {
  return world.addJoint(new RevoluteJoint(a, b, x, y, { kind: 'hinge', ...opts }));
}

export function addWeld(world, a, b, x, y, opts = {}) {
  // 30 Hz soft weld: visually rigid, but redundant weld lattices don't build up phantom stress
  return world.addJoint(new WeldJoint(a, b, x, y, { kind: 'weld', hz: 30, zeta: 1, ...opts }));
}

function seeded(seed) {
  return () => { seed = (seed * 1664525 + 1013904223) >>> 0; return seed / 4294967296; };
}

/** Running-bond brick wall glued with breakable welds. Left edge at x0 - bw/2. */
export function weldedWall(world, x0, y0, cols, rows, bw, bh, mat, breakForce, staticBase) {
  const bricks = [];
  const put = (cx, w, r) => {
    const b = addBox(world, cx, y0 + bh / 2 + r * bh, w - 0.01, bh - 0.01, mat);
    b._w = w; b._row = r;
    bricks.push(b);
  };
  for (let r = 0; r < rows; r++) {
    if (r % 2 === 0) {
      for (let c = 0; c < cols; c++) put(x0 + c * bw, bw, r);
    } else {
      put(x0 - bw / 4, bw / 2, r);
      for (let c = 0; c < cols - 1; c++) put(x0 + bw / 2 + c * bw, bw, r);
      put(x0 + (cols - 1) * bw + bw / 4, bw / 2, r);
    }
  }
  for (let i = 0; i < bricks.length; i++) {
    for (let j = i + 1; j < bricks.length; j++) {
      const a = bricks[i], b = bricks[j];
      const dx = Math.abs(a.x - b.x);
      if (a._row === b._row && Math.abs(dx - (a._w + b._w) / 2) < 1e-3) {
        addWeld(world, a, b, (a.x + b.x) / 2, a.y, { breakForce });
      } else if (Math.abs(a._row - b._row) === 1) {
        const overlap = Math.min(a.x + a._w / 2, b.x + b._w / 2) - Math.max(a.x - a._w / 2, b.x - b._w / 2);
        if (overlap > 0.1) {
          const cx = (Math.min(a.x + a._w / 2, b.x + b._w / 2) + Math.max(a.x - a._w / 2, b.x - b._w / 2)) / 2;
          addWeld(world, a, b, cx, (a.y + b.y) / 2, { breakForce });
        }
      }
    }
  }
  if (staticBase) for (const b of bricks) if (b._row === 0) addWeld(world, staticBase, b, b.x, y0, { breakForce: breakForce * 2 });
  return bricks;
}

// ---------------------------------------------------------------------------
//  Scenes. Each returns camera hints {x, y, zoom}.
// ---------------------------------------------------------------------------

export const SCENES = {
  playground: {
    label: 'Playground',
    build(w) {
      ground(w, 0, 120);
      // small pyramid
      for (let r = 0; r < 6; r++) for (let i = 0; i < 6 - r; i++) addBox(w, -12 + (i - (5 - r) / 2) * 1.02, 0.5 + r, 1, 1, 'wood');
      // pendulum
      const bob = addCircle(w, -2, 9, 0.6, 'steel');
      w.addJoint(new DistanceJoint(w.staticBody, bob, -5, 12, bob.x, bob.y, { mode: 'rod', kind: 'rod' }));
      // springy box
      const sb = addBox(w, 3, 7, 1.2, 1.2, 'toy');
      addSpring(w, w.staticBody, sb, 3, 12, 3, 7.6, { hz: 1.2 });
      // rope with a ball
      const ball = addCircle(w, 9, 6, 0.5, 'rubber');
      addRope(w, 7, 12, 9, 6.5, w.staticBody, ball);
      // breakable glass & stone
      addBox(w, 13, 1, 0.5, 2, 'glass'); addBox(w, 15, 1, 0.5, 2, 'glass');
      addBox(w, 14, 2.25, 3, 0.5, 'stone');
      addCircle(w, 14, 3.2, 0.4, 'rubber');
      // ramp
      addPolygon(w, [{ x: 18, y: 0 }, { x: 26, y: 0 }, { x: 26, y: 3 }], 'stone', { isStatic: true, breakable: false });
      return { x: 2, y: 6, zoom: 30 };
    },
  },

  pyramid: {
    label: 'Pyramid (210)',
    build(w) {
      ground(w, 0, 80);
      const rows = 20;
      for (let r = 0; r < rows; r++) for (let i = 0; i < rows - r; i++) {
        addBox(w, (i - (rows - r - 1) / 2) * 1.02, 0.5 + r, 1, 1, 'toy', { color: PALETTE[r % PALETTE.length], restitution: 0 });
      }
      addCircle(w, -30, 3, 1.2, 'steel', { vx: 22 });
      return { x: 0, y: 10, zoom: 22 };
    },
  },

  avalanche: {
    label: 'Avalanche (600)',
    build(w) {
      const rnd = seeded(5);
      ground(w, 0, 90);
      const wall = (pts) => addPolygon(w, pts, 'stone', { isStatic: true, breakable: false });
      // funnel
      wall([{ x: -16, y: 14 }, { x: -15, y: 14 }, { x: -2.2, y: 8 }, { x: -3, y: 7.5 }]);
      wall([{ x: 16, y: 14 }, { x: 15, y: 14 }, { x: 2.2, y: 8 }, { x: 3, y: 7.5 }]);
      // pegs
      for (let r = 0; r < 3; r++) for (let i = -5; i <= 5; i++) addCircle(w, i * 2 + (r % 2), 2 + r * 1.6, 0.18, 'steel', { isStatic: true });
      for (let i = 0; i < 600; i++) {
        const x = -13 + (i % 34) * 0.78, y = 16 + Math.floor(i / 34) * 0.8;
        const t = rnd();
        if (t < 0.4) addCircle(w, x, y, 0.2 + rnd() * 0.12, 'toy');
        else if (t < 0.7) addBox(w, x, y, 0.35 + rnd() * 0.25, 0.35 + rnd() * 0.25, 'toy', { angle: rnd() * 3 });
        else addRegular(w, x, y, 3 + ((rnd() * 5) | 0), 0.24 + rnd() * 0.1, 'toy', { angle: rnd() * 3 });
      }
      addBox(w, -26, 3, 1, 6, 'stone', { isStatic: true, breakable: false });
      addBox(w, 26, 3, 1, 6, 'stone', { isStatic: true, breakable: false });
      return { x: 0, y: 11, zoom: 19 };
    },
  },

  stress: {
    label: 'Stress test (1500)',
    build(w) {
      const rnd = seeded(9);
      ground(w, 0, 70);
      addBox(w, -30.5, 25, 1, 50, 'stone', { isStatic: true, breakable: false });
      addBox(w, 30.5, 25, 1, 50, 'stone', { isStatic: true, breakable: false });
      for (let i = 0; i < 1500; i++) {
        const x = -29 + (i % 72) * 0.8 + rnd() * 0.1, y = 1 + Math.floor(i / 72) * 0.85;
        const t = rnd();
        if (t < 0.45) addCircle(w, x, y, 0.2 + rnd() * 0.12, 'toy');
        else addRegular(w, x, y, 3 + ((rnd() * 6) | 0), 0.25 + rnd() * 0.1, 'toy', { angle: rnd() * 6 });
      }
      return { x: 0, y: 12, zoom: 15 };
    },
  },

  destruction: {
    label: 'Demolition',
    build(w) {
      const base = ground(w, 0, 100);
      // welded brick tower
      weldedWall(w, -3, 0, 6, 16, 1.0, 0.5, 'wood', 320, base);
      // stone colonnade with glass panes
      for (let i = 0; i < 4; i++) addBox(w, 9 + i * 2.4, 2, 0.6, 4, 'stone');
      addBox(w, 12.6, 4.3, 8.2, 0.6, 'stone');
      for (let i = 0; i < 3; i++) addBox(w, 10.2 + i * 2.4, 1.5, 0.15, 3, 'glass');
      for (let i = 0; i < 3; i++) addBox(w, 10.5 + i * 2.1, 5.1, 1, 1, 'glass');
      // wrecking ball on a chain
      // pivot sits left of the tower so the chain never passes through it; the ball's lowest
      // point overlaps the tower's left face, so it strikes the side at mid-height (~15 m/s)
      const px = -4.4, py = 22, L = 17, a0 = 70 * Math.PI / 180;
      const bx = px - Math.sin(a0) * L, by = py - Math.cos(a0) * L;
      const ball = addCircle(w, bx, by, 1.4, 'steel');
      // single inextensible cable (a 49-link chain would stretch under a 180:1 mass ratio)
      w.addJoint(new DistanceJoint(w.staticBody, ball, px, py, bx, by, { mode: 'rope', kind: 'cable' }));
      addBox(w, px, py + 0.2, 3, 0.4, 'steel', { isStatic: true });
      // a stack of stone blocks to topple
      for (let i = 0; i < 6; i++) addBox(w, 22, 0.6 + i * 1.2, 1.6, 1.2, 'stone');
      return { x: 3, y: 10, zoom: 22 };
    },
  },

  bridge: {
    label: 'Rope bridge',
    build(w) {
      ground(w, -6, 120);
      const left = addBox(w, -14, -1, 8, 10, 'stone', { isStatic: true, breakable: false });
      const right = addBox(w, 14, -1, 8, 10, 'stone', { isStatic: true, breakable: false });
      const planks = [];
      const n = 18, span = 20, pw = span / n;
      let prev = left, px = -10, py = 4;
      for (let i = 0; i < n; i++) {
        const p = addBox(w, -10 + pw * (i + 0.5), 4 - 0.1, pw - 0.06, 0.2, 'wood', { density: 6 });
        planks.push(p);
        addHinge(w, prev, p, px, py, { breakForce: 12000 });
        prev = p; px = -10 + pw * (i + 1);
      }
      addHinge(w, prev, right, px, py, { breakForce: 12000 });
      // hand rails (ropes)
      addRope(w, -10, 7, 10, 7, w.staticBody, w.staticBody, { slack: 1.12 });
      for (let i = 0; i < 6; i++) addBox(w, -6 + i * 2.4, 8 + i * 1.5, 0.8, 0.8, 'toy');
      addCircle(w, 6, 12, 0.7, 'rubber');
      // hanging ropes
      for (let i = 0; i < 4; i++) {
        const b = addRegular(w, -22 + i * 2.5, 6, 3 + i, 0.5, 'toy');
        addRope(w, -22 + i * 2.5, 12, b.x, b.y + 0.4, w.staticBody, b);
      }
      return { x: 0, y: 4, zoom: 26 };
    },
  },

  cradle: {
    label: "Newton's cradle",
    build(w) {
      ground(w, 0, 60);
      // 1 cm gaps + substeps make the collisions sequential, so momentum passes
      // cleanly down the row (simultaneous impulses would treat it as one block)
      const r = 0.5, n = 5, top = 9, L = 5, gap = 0.01;
      addBox(w, 0, top + 0.2, n * (2 * r + gap) + 3, 0.4, 'steel', { isStatic: true });
      for (let i = 0; i < n; i++) {
        const x = (i - (n - 1) / 2) * (2 * r + gap);
        let bx = x, by = top - L;
        if (i === 0) { const a = -0.9; bx = x + Math.sin(a) * L; by = top - Math.cos(a) * L; }
        const ball = addCircle(w, bx, by, r, 'steel', { restitution: 1, friction: 0, color: '#c3cfdd' });
        ball.angularDamping = 0;
        w.addJoint(new DistanceJoint(w.staticBody, ball, x, top, bx, by, { mode: 'rod', kind: 'rod' }));
      }
      return { x: 0, y: 6, zoom: 42 };
    },
    setup(w) { w.restitutionThreshold = 0.05; w.substeps = 8; w.margin = 0.002; w.allowSleep = false; },
  },

  machines: {
    label: 'Machines',
    build(w) {
      const rnd = seeded(3);
      ground(w, 0, 140);
      // windmill paddles stirring a pit of balls
      addBox(w, -12, 4.5, 0.6, 9, 'stone', { isStatic: true, breakable: false });
      addBox(w, 2, 4.5, 0.6, 9, 'stone', { isStatic: true, breakable: false });
      const hub = addBox(w, -5, 5, 8.6, 0.4, 'steel', { density: 2 });
      const hub2 = addBox(w, -5, 5, 0.4, 8.6, 'steel', { density: 2 });
      addWeld(w, hub, hub2, -5, 5);
      addHinge(w, w.staticBody, hub, -5, 5, { enableMotor: true, motorSpeed: -1.4, maxMotorTorque: 8000 });
      for (let i = 0; i < 140; i++) addCircle(w, -11 + (i % 16) * 0.75, 10 + Math.floor(i / 16) * 0.7, 0.25 + rnd() * 0.1, 'toy');
      // car on a bumpy road
      const road = [];
      for (let i = 0; i <= 30; i++) road.push({ x: 8 + i * 1.5, y: Math.sin(i * 0.7) * 0.35 + (i > 20 ? (i - 20) * 0.35 : 0) });
      for (let i = 0; i < road.length - 1; i++) {
        const p = road[i], q = road[i + 1];
        addPolygon(w, [p, q, { x: q.x, y: -1 }, { x: p.x, y: -1 }], 'stone', { isStatic: true, breakable: false });
      }
      const car = addPolygon(w, [{ x: 9, y: 1.4 }, { x: 13, y: 1.4 }, { x: 12.6, y: 2.2 }, { x: 10.6, y: 2.6 }, { x: 9.4, y: 2.1 }], 'steel', { density: 0.8, color: '#ff8a7a' });
      const wA = addCircle(w, 9.8, 1.1, 0.6, 'rubber', { color: '#2b3443', restitution: 0.1 });
      const wB = addCircle(w, 12.2, 1.1, 0.6, 'rubber', { color: '#2b3443', restitution: 0.1 });
      addHinge(w, car, wA, wA.x, wA.y, { enableMotor: true, motorSpeed: -6, maxMotorTorque: 160 });
      addHinge(w, car, wB, wB.x, wB.y, { enableMotor: true, motorSpeed: -6, maxMotorTorque: 160 });
      // seesaw
      const plank = addBox(w, -22, 2.2, 9, 0.3, 'wood');
      addPolygon(w, [{ x: -23, y: 0 }, { x: -21, y: 0 }, { x: -22, y: 2 }], 'stone', { isStatic: true, breakable: false });
      addHinge(w, w.staticBody, plank, -22, 2.05);
      addBox(w, -25.5, 3, 1, 1, 'toy');
      addCircle(w, -18, 9, 0.7, 'steel');
      return { x: 0, y: 4, zoom: 22 };
    },
  },

  soft: {
    label: 'Soft bodies',
    build(w) {
      ground(w, 0, 80);
      // jelly cube: grid of particles with spring lattice
      const jelly = (cx, cy, n, s, hz, color) => {
        const g = [];
        for (let i = 0; i < n; i++) {
          g.push([]);
          for (let j = 0; j < n; j++) g[i].push(addCircle(w, cx + (i - (n - 1) / 2) * s, cy + (j - (n - 1) / 2) * s, s * 0.45, 'toy', { color, friction: 0.8, restitution: 0 }));
        }
        const link = (a, b) => addSpring(w, a, b, a.x, a.y, b.x, b.y, { hz, zeta: 0.25 });
        for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) {
          if (i + 1 < n) link(g[i][j], g[i + 1][j]);
          if (j + 1 < n) link(g[i][j], g[i][j + 1]);
          if (i + 1 < n && j + 1 < n) { link(g[i][j], g[i + 1][j + 1]); link(g[i + 1][j], g[i][j + 1]); }
        }
      };
      jelly(-6, 4, 5, 0.6, 3.5, '#6ee7b7');
      jelly(0, 9, 4, 0.7, 2.5, '#c08bff');
      // blob: ring of particles springs to neighbours + centre
      const blob = (cx, cy, R, n, color) => {
        const c = addCircle(w, cx, cy, 0.3, 'toy', { color });
        const ring = [];
        for (let i = 0; i < n; i++) {
          const a = (i / n) * Math.PI * 2;
          ring.push(addCircle(w, cx + Math.cos(a) * R, cy + Math.sin(a) * R, 0.22, 'toy', { color, friction: 0.9 }));
        }
        for (let i = 0; i < n; i++) {
          const a = ring[i], b = ring[(i + 1) % n], d = ring[(i + 2) % n];
          addSpring(w, a, b, a.x, a.y, b.x, b.y, { hz: 6, zeta: 0.3 });
          addSpring(w, a, d, a.x, a.y, d.x, d.y, { hz: 3, zeta: 0.3 });
          addSpring(w, c, a, c.x, c.y, a.x, a.y, { hz: 1.8, zeta: 0.2 });
        }
      };
      blob(7, 5, 2, 16, '#ff8a7a');
      blob(12, 12, 1.5, 12, '#ffd166');
      addBox(w, 7, 14, 1.4, 1.4, 'steel');
      return { x: 2, y: 6, zoom: 30 };
    },
  },

  dominoes: {
    label: 'Dominoes',
    build(w) {
      ground(w, 0, 140);
      for (let i = 0; i < 40; i++) addBox(w, -24 + i * 1.2, 1, 0.22, 2, 'wood', { color: PALETTE[i % PALETTE.length], friction: 0.4 });
      // spiral finale: staircase of bigger dominoes
      for (let i = 0; i < 8; i++) addBox(w, 25 + i * 1.6, 0.5 + i * 0.32, 0.35, 1 + i * 0.6, 'stone', { breakable: false });
      // pendulum released horizontally; its lowest point clips the top of the first domino
      const ball = addCircle(w, -24.4 - 4.2, 6, 0.4, 'steel');
      w.addJoint(new DistanceJoint(w.staticBody, ball, -24.4, 6, ball.x, ball.y, { mode: 'rod', kind: 'rod' }));
      return { x: 2, y: 4, zoom: 20 };
    },
  },
};
