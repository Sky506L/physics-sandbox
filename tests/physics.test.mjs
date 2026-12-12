// Physics accuracy tests. Run: node --test tests/
import test from 'node:test';
import assert from 'node:assert/strict';
import {
  World, Body, circleShape, boxShape, polygonShape, regularPolygonShape,
  DistanceJoint, RevoluteJoint, WeldJoint, CIRCLE,
} from '../src/engine.js';

const DT = 1 / 60;

function ground(world, y = 0, w = 200, h = 1, opts = {}) {
  return world.addBody(new Body(boxShape(w, h), 0, y - h / 2, { isStatic: true, friction: 0.6, ...opts }));
}

function seeded(seed = 1) {
  return () => { seed = (seed * 1664525 + 1013904223) >>> 0; return seed / 4294967296; };
}

const rel = (a, b) => Math.abs(a - b) / Math.abs(b);

// ---------------------------------------------------------------------------
test('mass properties: box, circle, triangle', () => {
  const b = new Body(boxShape(2, 1), 0, 0, { density: 3 });
  assert.ok(rel(b.mass, 6) < 1e-12);
  assert.ok(rel(b.inertia, 6 * (4 + 1) / 12) < 1e-12, 'box inertia m(w²+h²)/12');
  const c = new Body(circleShape(0.5), 0, 0, { density: 2 });
  assert.ok(rel(c.mass, 2 * Math.PI * 0.25) < 1e-12);
  assert.ok(rel(c.inertia, 0.5 * c.mass * 0.25) < 1e-12);
  // right triangle legs 3,4 → centroid (1, 4/3), area 6
  const s = polygonShape([{ x: 0, y: 0 }, { x: 3, y: 0 }, { x: 0, y: 4 }]);
  assert.ok(rel(s.area, 6) < 1e-12);
  assert.ok(Math.abs(s.cx - 1) < 1e-12 && Math.abs(s.cy - 4 / 3) < 1e-12);
  // centroidal polar moment of right triangle: (a b /36)(a²+b²) = 12*25/36
  assert.ok(rel(s.inertia, (3 * 4 / 36) * 25) < 1e-9);
});

test('free fall matches y = ½gt² (semi-implicit Euler error bound)', () => {
  const w = new World({ gravityY: -9.81 });
  w.allowSleep = false;
  const b = w.addBody(new Body(circleShape(0.5), 0, 100));
  const steps = 120;
  for (let i = 0; i < steps; i++) w.step(DT);
  const t = steps * DT;
  const exact = 100 - 0.5 * 9.81 * t * t;
  // symplectic Euler: y_n = y0 - g dt² n(n+1)/2  → error g·dt·t/2
  const discrete = 100 - 9.81 * DT * DT * steps * (steps + 1) / 2;
  assert.ok(Math.abs(b.y - discrete) < 1e-9, `discrete solution ${b.y} vs ${discrete}`);
  assert.ok(Math.abs(b.y - exact) < 9.81 * DT * t / 2 + 1e-9);
  assert.ok(Math.abs(b.vy + 9.81 * t) < 1e-9);
});

test('elastic head-on collision conserves momentum and kinetic energy', () => {
  const w = new World({ gravityY: 0 });
  w.allowSleep = false;
  const a = w.addBody(new Body(circleShape(0.5), -3, 0, { density: 1, restitution: 1, friction: 0, vx: 6 }));
  const b = w.addBody(new Body(circleShape(0.5), 3, 0, { density: 3, restitution: 1, friction: 0, vx: -2 }));
  const p0 = a.mass * a.vx + b.mass * b.vx;
  const e0 = a.kineticEnergy() + b.kineticEnergy();
  for (let i = 0; i < 120; i++) w.step(DT);
  const p1 = a.mass * a.vx + b.mass * b.vx;
  const e1 = a.kineticEnergy() + b.kineticEnergy();
  assert.ok(Math.abs(p1 - p0) < 1e-9, `momentum drift ${p1 - p0}`);
  assert.ok(rel(e1, e0) < 0.02, `energy error ${(rel(e1, e0) * 100).toFixed(2)}%`);
  // analytic 1D result: va' = ((ma-mb)va + 2mb vb)/(ma+mb)
  const ma = a.mass, mb = b.mass;
  const va = ((ma - mb) * 6 + 2 * mb * -2) / (ma + mb);
  const vb = ((mb - ma) * -2 + 2 * ma * 6) / (ma + mb);
  assert.ok(Math.abs(a.vx - va) < 0.15 && Math.abs(b.vx - vb) < 0.15, `got ${a.vx},${b.vx} want ${va},${vb}`);
});

test('off-centre frictionless box collision conserves linear + angular momentum', () => {
  const run = (positionIterations) => {
    const w = new World({ gravityY: 0, positionIterations });
    w.allowSleep = false;
    w.addBody(new Body(boxShape(1, 1), -2, 0.3, { vx: 4, w: 1, friction: 0, restitution: 0.5, angularDamping: 0 }));
    w.addBody(new Body(boxShape(1.5, 0.6), 2, -0.2, { vx: -3, w: -2, friction: 0, restitution: 0.5, density: 2, angularDamping: 0 }));
    const m0 = w.totalMomentum();
    let hit = false;
    for (let i = 0; i < 180; i++) { w.step(DT); hit ||= w.stats.contacts > 0; }
    return { m0, m1: w.totalMomentum(), hit };
  };
  // pure velocity solver: equal & opposite impulses at a shared point → exact conservation
  const exact = run(0);
  assert.ok(exact.hit, 'bodies collided');
  assert.ok(Math.abs(exact.m1.px - exact.m0.px) < 1e-9 && Math.abs(exact.m1.py - exact.m0.py) < 1e-9);
  assert.ok(Math.abs(exact.m1.L - exact.m0.L) < 1e-9, `angular momentum drift ${exact.m1.L - exact.m0.L}`);
  // with split-impulse penetration recovery, positions shift non-physically by ~slop: L stays within 1%
  const full = run(3);
  assert.ok(Math.abs(full.m1.px - full.m0.px) < 1e-9 && Math.abs(full.m1.py - full.m0.py) < 1e-9);
  assert.ok(rel(full.m1.L, full.m0.L) < 0.01, `L drift ${(rel(full.m1.L, full.m0.L) * 100).toFixed(2)}%`);
});

test('tall single column (12 boxes) stands without rocking', () => {
  const w = new World();
  w.allowSleep = false;
  ground(w);
  const col = [];
  for (let i = 0; i < 12; i++) col.push(w.addBody(new Body(boxShape(1, 1), 0, 0.5 + i, { restitution: 0 })));
  let maxW = 0;
  for (let i = 0; i < 600; i++) { w.step(DT); if (i > 60) for (const b of col) maxW = Math.max(maxW, Math.abs(b.w)); }
  assert.ok(maxW < 0.01, `max |ω| ${maxW}`);
  assert.ok(Math.abs(col[11].x) < 0.01 && Math.abs(col[11].y - 11.5) < 0.05, `top at ${col[11].x}, ${col[11].y}`);
});

test('confined random pile comes to rest (no energy injection from warm starting)', () => {
  const w = new World({ random: seeded(2) });
  w.allowSleep = false;
  const wall = (x, y, ww, hh) => w.addBody(new Body(boxShape(ww, hh), x, y, { isStatic: true, friction: 0.6 }));
  wall(0, -0.5, 14, 1); wall(-7.5, 10, 1, 22); wall(7.5, 10, 1, 22);
  const rnd = seeded(4);
  for (let i = 0; i < 200; i++) {
    const r = 0.2 + rnd() * 0.15;
    const s = rnd() < 0.4 ? circleShape(r) : regularPolygonShape(3 + ((rnd() * 6) | 0), r * 1.1);
    w.addBody(new Body(s, -6 + (i % 16) * 0.8, 1 + Math.floor(i / 16) * 0.8, { angle: rnd() * 6, restitution: 0.1 }));
  }
  for (let i = 0; i < 60 * 12; i++) w.step(DT);
  let ke = 0;
  for (const b of w.bodies) ke += b.kineticEnergy();
  assert.ok(ke < 1e-3, `residual kinetic energy ${ke}`);
});

test('restitution: bounce height ≈ e² · drop height', () => {
  for (const e of [0.5, 0.8]) {
    const w = new World();
    w.allowSleep = false;
    ground(w, 0, 20, 1, { restitution: 0 });
    const b = w.addBody(new Body(circleShape(0.25), 0, 5.25, { restitution: e, friction: 0 }));
    let bounced = false, maxY = 0;
    for (let i = 0; i < 300; i++) {
      w.step(DT);
      if (b.vy > 0) bounced = true;
      if (bounced) maxY = Math.max(maxY, b.y - 0.25);
      if (bounced && b.vy < 0) break;
    }
    const want = 5 * e * e;
    assert.ok(rel(maxY, want) < 0.08, `e=${e}: bounce ${maxY.toFixed(3)} want ${want.toFixed(3)}`);
  }
});

function incline(theta, mu) {
  const w = new World();
  w.allowSleep = false;
  const rampLen = 40;
  const ramp = w.addBody(new Body(boxShape(rampLen, 1), 0, 0, { isStatic: true, angle: theta, friction: mu }));
  // place box on the surface
  const nx = -Math.sin(theta), ny = Math.cos(theta);
  const box = w.addBody(new Body(boxShape(1, 1), nx * 1.0, ny * 1.0, { angle: theta, friction: mu, restitution: 0 }));
  ramp.updateTransform();
  return { w, box, nx, ny };
}

test('friction: box holds on incline when μ > tanθ', () => {
  const theta = 20 * Math.PI / 180;
  const { w, box } = incline(theta, 0.5); // tan20° = 0.364
  for (let i = 0; i < 60; i++) w.step(DT);
  const x0 = box.x, y0 = box.y;
  for (let i = 0; i < 180; i++) w.step(DT);
  const drift = Math.hypot(box.x - x0, box.y - y0);
  assert.ok(drift < 0.01, `box crept ${drift.toFixed(4)} m`);
});

test('friction: sliding acceleration = g(sinθ − μcosθ)', () => {
  const theta = 30 * Math.PI / 180, mu = 0.2;
  const { w, box } = incline(theta, mu);
  for (let i = 0; i < 20; i++) w.step(DT); // settle contact
  const v0 = Math.hypot(box.vx, box.vy);
  const n = 60;
  for (let i = 0; i < n; i++) w.step(DT);
  const v1 = Math.hypot(box.vx, box.vy);
  const acc = (v1 - v0) / (n * DT);
  const want = 9.81 * (Math.sin(theta) - mu * Math.cos(theta));
  assert.ok(rel(acc, want) < 0.03, `a=${acc.toFixed(3)} want ${want.toFixed(3)}`);
});

test('pendulum (rigid rod) period ≈ 2π√(L/g) for small amplitude', () => {
  const w = new World();
  w.allowSleep = false;
  const L = 2;
  const amp = 5 * Math.PI / 180;
  const bob = w.addBody(new Body(circleShape(0.05), L * Math.sin(amp), 10 - L * Math.cos(amp), { density: 50 }));
  bob.angularDamping = 0;
  w.addJoint(new DistanceJoint(w.staticBody, bob, 0, 10, bob.x, bob.y, { mode: 'rod' }));
  // measure zero crossings of x (from + to -)
  const crossings = [];
  let prev = bob.x;
  for (let i = 0; i < 60 * 12; i++) {
    w.step(DT);
    if (prev > 0 && bob.x <= 0) crossings.push(w.time - DT * bob.x / (bob.x - prev));
    prev = bob.x;
  }
  const T = (crossings[crossings.length - 1] - crossings[0]) / (crossings.length - 1);
  // finite-amplitude correction: T ≈ T0 (1 + θ²/16)
  const want = 2 * Math.PI * Math.sqrt(L / 9.81) * (1 + amp * amp / 16);
  assert.ok(rel(T, want) < 0.01, `T=${T.toFixed(4)} want ${want.toFixed(4)}`);
  const len = Math.hypot(bob.x, bob.y - 10);
  assert.ok(Math.abs(len - L) < 0.01, `rod length held: ${len}`);
});

test('spring oscillator period ≈ 2π√(m/k) and equilibrium mg/k', () => {
  const w = new World();
  w.allowSleep = false;
  const m = 2, k = 200;
  const bob = w.addBody(new Body(boxShape(0.2, 0.2), 0, 5, { density: m / 0.04 }));
  bob.angularDamping = 0;
  const rest = 1;
  w.addJoint(new DistanceJoint(w.staticBody, bob, 0, 6, 0, 5, { mode: 'spring', length: rest, stiffness: k, damping: 0 }));
  const ys = [];
  for (let i = 0; i < 60 * 10; i++) { w.step(DT); ys.push(bob.y); }
  const eq = 6 - rest - m * 9.81 / k;
  const mean = ys.reduce((s, y) => s + y, 0) / ys.length;
  assert.ok(Math.abs(mean - eq) < 0.01, `equilibrium ${mean.toFixed(4)} want ${eq.toFixed(4)}`);
  const cr = [];
  for (let i = 1; i < ys.length; i++) if (ys[i - 1] > eq && ys[i] <= eq) cr.push(i);
  const T = (cr[cr.length - 1] - cr[0]) / (cr.length - 1) * DT;
  const want = 2 * Math.PI * Math.sqrt(m / k);
  assert.ok(rel(T, want) < 0.03, `T=${T.toFixed(4)} want ${want.toFixed(4)}`);
});

test('pyramid of 120 boxes is stable and falls asleep', () => {
  const w = new World();
  ground(w);
  const rows = 15;
  const boxes = [];
  for (let r = 0; r < rows; r++) {
    for (let i = 0; i < rows - r; i++) {
      boxes.push(w.addBody(new Body(boxShape(1, 1), (i - (rows - r - 1) / 2) * 1.05, 0.5 + r * 1.0, { friction: 0.6, restitution: 0 })));
    }
  }
  const start = boxes.map((b) => [b.x, b.y]);
  let slept = -1;
  for (let i = 0; i < 60 * 10; i++) {
    w.step(DT);
    if (slept < 0 && w.stats.awake === 0) slept = w.time;
  }
  let maxDrift = 0;
  boxes.forEach((b, i) => { maxDrift = Math.max(maxDrift, Math.hypot(b.x - start[i][0], b.y - start[i][1])); });
  assert.ok(maxDrift < 0.08, `max drift ${maxDrift.toFixed(4)} m`);
  assert.ok(slept > 0 && slept < 6, `went to sleep at t=${slept}`);
});

test('sleeping island wakes when hit', () => {
  const w = new World();
  ground(w);
  const stack = [];
  for (let i = 0; i < 5; i++) stack.push(w.addBody(new Body(boxShape(1, 1), 0, 0.5 + i, { restitution: 0 })));
  for (let i = 0; i < 180; i++) w.step(DT);
  assert.ok(stack.every((b) => !b.awake), 'stack asleep');
  w.addBody(new Body(circleShape(0.3), -5, 2.5, { vx: 15, density: 10 }));
  for (let i = 0; i < 60; i++) w.step(DT);
  assert.ok(stack.some((b) => Math.abs(b.x) > 0.3), 'stack was knocked');
});

test('high-speed ball does not tunnel through ground', () => {
  const w = new World();
  ground(w, 0, 20, 0.5);
  const b = w.addBody(new Body(circleShape(0.2), 0, 3, { vy: -60, restitution: 0 }));
  for (let i = 0; i < 60; i++) w.step(DT);
  assert.ok(b.y > 0, `ball at y=${b.y}`);
});

test('rope never exceeds its maximum length', () => {
  const w = new World();
  w.allowSleep = false;
  const bob = w.addBody(new Body(circleShape(0.2), 3, 10, { density: 5 }));
  w.addJoint(new DistanceJoint(w.staticBody, bob, 0, 10, 3, 10, { mode: 'rope', length: 3 }));
  let maxLen = 0, minLen = Infinity;
  for (let i = 0; i < 300; i++) {
    w.step(DT);
    const l = Math.hypot(bob.x, bob.y - 10);
    maxLen = Math.max(maxLen, l); minLen = Math.min(minLen, l);
  }
  assert.ok(maxLen < 3.03, `max ${maxLen}`);
  // rope allows slack: give the bob an upward kick and verify length shrinks
  bob.vy = 8; bob.vx = 0;
  let shortest = Infinity;
  for (let i = 0; i < 40; i++) { w.step(DT); shortest = Math.min(shortest, Math.hypot(bob.x, bob.y - 10)); }
  assert.ok(shortest < 2.8, 'rope went slack');
});

test('revolute joint keeps anchors coincident; motor reaches target speed', () => {
  const w = new World({ gravityY: 0 });
  w.allowSleep = false;
  const wheel = w.addBody(new Body(circleShape(1), 0, 0, { density: 1 }));
  const j = w.addJoint(new RevoluteJoint(w.staticBody, wheel, 0, 0, { enableMotor: true, motorSpeed: 5, maxMotorTorque: 500 }));
  for (let i = 0; i < 120; i++) w.step(DT);
  assert.ok(Math.abs(wheel.w - 5) < 1e-3, `ω=${wheel.w}`);
  const [ax, ay, bx, by] = j.anchors();
  assert.ok(Math.hypot(ax - bx, ay - by) < 1e-3);
});

test('weld joint holds a cantilever and breaks above its limit', () => {
  const w = new World();
  w.allowSleep = false;
  const wall = w.addBody(new Body(boxShape(1, 4), 0, 2, { isStatic: true }));
  const beam = w.addBody(new Body(boxShape(3, 0.3), 2, 3, { density: 1 }));
  const weld = w.addJoint(new WeldJoint(wall, beam, 0.5, 3, { breakForce: 1e9 }));
  for (let i = 0; i < 120; i++) w.step(DT);
  assert.ok(Math.abs(beam.angle) < 0.03, `sag ${beam.angle}`);
  assert.ok(!weld.removed);
  // drop a weight on the tip, now with a fragile weld
  weld.breakForce = 30; weld.breakTorque = 30;
  w.addBody(new Body(boxShape(0.5, 0.5), 3.2, 4, { density: 40 }));
  for (let i = 0; i < 120; i++) w.step(DT);
  assert.ok(weld.removed, 'weld broke');
  assert.ok(w.events.some((e) => e.type === 'break'));
});

test('fracture conserves area, mass and momentum', () => {
  const w = new World({ gravityY: 0, random: seeded(7) });
  const b = w.addBody(new Body(boxShape(2, 1), 1, 2, { breakable: true, density: 2, vx: 3, vy: -1, w: 2 }));
  const M0 = b.mass, area0 = b.shape.area;
  const P0 = w.totalMomentum();
  const pieces = w.fracture(b, 1.2, 2.1);
  assert.ok(pieces.length >= 2);
  const area = pieces.reduce((s, p) => s + p.shape.area, 0);
  const mass = pieces.reduce((s, p) => s + p.mass, 0);
  assert.ok(rel(area, area0) < 1e-9, `area ${area} vs ${area0}`);
  assert.ok(rel(mass, M0) < 1e-9);
  w._compact();
  const P1 = w.totalMomentum();
  assert.ok(Math.abs(P1.px - P0.px) < 1e-9 && Math.abs(P1.py - P0.py) < 1e-9);
  // angular momentum: pieces spin with parent ω, their orbital terms reconstruct the parent's
  assert.ok(Math.abs(P1.L - P0.L) < 1e-9, `L ${P1.L} vs ${P0.L}`);
});

test('breakable block shatters on hard impact but survives gentle contact', () => {
  const w = new World({ random: seeded(3) });
  ground(w);
  const gentle = w.addBody(new Body(boxShape(1, 1), -3, 0.6, { breakable: true, toughness: 6 }));
  const target = w.addBody(new Body(boxShape(1, 1), 3, 0.5, { breakable: true, toughness: 6 }));
  w.addBody(new Body(circleShape(0.4), 3, 3, { density: 8, vy: -25 }));
  for (let i = 0; i < 60; i++) w.step(DT);
  assert.ok(!gentle.removed, 'gentle block intact');
  assert.ok(target.removed, 'impacted block shattered');
  assert.ok(w.bodies.filter((b) => b.kind === 'debris').length >= 2);
});

test('simulation is deterministic for identical inputs', () => {
  const run = () => {
    const w = new World({ random: seeded(42) });
    ground(w);
    const rnd = seeded(9);
    for (let i = 0; i < 80; i++) {
      const s = rnd() < 0.5 ? circleShape(0.2 + rnd() * 0.3) : regularPolygonShape(3 + ((rnd() * 5) | 0), 0.3 + rnd() * 0.2);
      w.addBody(new Body(s, (rnd() - 0.5) * 10, 1 + i * 0.4, { angle: rnd() * 6 }));
    }
    for (let i = 0; i < 300; i++) w.step(DT);
    return w.bodies.map((b) => b.x.toFixed(9) + b.y.toFixed(9)).join('|');
  };
  assert.equal(run(), run());
});

test('energy does not grow in a closed box of bouncing bodies', () => {
  const w = new World({ random: seeded(1) });
  w.allowSleep = false;
  const wall = (x, y, ww, hh) => w.addBody(new Body(boxShape(ww, hh), x, y, { isStatic: true, restitution: 0.9, friction: 0 }));
  wall(0, -0.5, 12, 1); wall(0, 10.5, 12, 1); wall(-6.5, 5, 1, 12); wall(6.5, 5, 1, 12);
  const rnd = seeded(5);
  for (let i = 0; i < 60; i++) {
    w.addBody(new Body(circleShape(0.25), (rnd() - 0.5) * 10, 1 + rnd() * 8, { restitution: 0.9, friction: 0, vx: (rnd() - 0.5) * 10, vy: (rnd() - 0.5) * 10 }));
  }
  const e0 = w.totalEnergy();
  let maxE = e0;
  for (let i = 0; i < 600; i++) { w.step(DT); maxE = Math.max(maxE, w.totalEnergy()); }
  assert.ok(maxE < e0 * 1.03, `energy rose by ${((maxE / e0 - 1) * 100).toFixed(2)}%`);
});

test("Newton's cradle: momentum passes through the row to the last ball", () => {
  const w = new World({ substeps: 8 });
  w.allowSleep = false; w.margin = 0.002; w.restitutionThreshold = 0.05;
  const r = 0.5, L = 5, top = 9, gap = 0.01, balls = [];
  for (let i = 0; i < 5; i++) {
    const x = (i - 2) * (2 * r + gap);
    let bx = x, by = top - L;
    if (i === 0) { bx = x + Math.sin(-0.9) * L; by = top - Math.cos(-0.9) * L; }
    const b = w.addBody(new Body(circleShape(r), bx, by, { restitution: 1, friction: 0, density: 7.8, angularDamping: 0 }));
    w.addJoint(new DistanceJoint(w.staticBody, b, x, top, bx, by, { mode: 'rod' }));
    balls.push(b);
  }
  const vIn = Math.sqrt(2 * 9.81 * L * (1 - Math.cos(0.9)));
  let after = null;
  for (let i = 0; i < 120 && !after; i++) { w.step(DT); if (Math.abs(balls[4].vx) > 0.5) after = balls.map((b) => b.vx); }
  assert.ok(after, 'last ball was launched');
  for (let i = 0; i < 4; i++) assert.ok(Math.abs(after[i]) < 0.05, `ball ${i} kept v=${after[i]}`);
  assert.ok(rel(after[4], vIn) < 0.03, `last ball ${after[4].toFixed(3)} want ${vIn.toFixed(3)}`);
});

test('circle-polygon contact normal and depth are correct', () => {
  const w = new World({ gravityY: 0 });
  const box = w.addBody(new Body(boxShape(2, 2), 0, 0, { isStatic: true }));
  const c = w.addBody(new Body(circleShape(0.5), 0, 1.4));
  w.step(DT);
  const arb = [...w.arbiters.values()][0];
  assert.ok(arb, 'contact exists');
  assert.ok(arb.a.shape.type !== CIRCLE);
  assert.ok(Math.abs(arb.nx) < 1e-9 && Math.abs(arb.ny - 1) < 1e-9);
  assert.ok(Math.abs(arb.c0.sep + 0.1) < 1e-6, `sep ${arb.c0.sep}`);
});
