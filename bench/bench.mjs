// Performance benchmark. Run: node bench/bench.mjs [--quick]
// Drops N mixed bodies (circles + 3–8 sided polygons) into a walled container
// and measures the per-step cost while the pile is active and fully settled.
import { World, Body, circleShape, boxShape, regularPolygonShape, DistanceJoint } from '../src/engine.js';

const quick = process.argv.includes('--quick');
const DT = 1 / 60;

function seeded(seed = 1) {
  return () => { seed = (seed * 1664525 + 1013904223) >>> 0; return seed / 4294967296; };
}

function buildPile(n, { sleep = true } = {}) {
  const w = new World({ random: seeded(11) });
  w.allowSleep = sleep;
  const width = Math.max(20, Math.sqrt(n) * 1.6);
  const wall = (x, y, ww, hh) => w.addBody(new Body(boxShape(ww, hh), x, y, { isStatic: true, friction: 0.6 }));
  wall(0, -0.5, width + 2, 1);
  wall(-width / 2 - 0.5, 40, 1, 80);
  wall(width / 2 + 0.5, 40, 1, 80);
  const rnd = seeded(3);
  const cols = Math.floor(width / 0.8);
  for (let i = 0; i < n; i++) {
    const x = (i % cols - cols / 2 + 0.5) * 0.8 + (rnd() - 0.5) * 0.1;
    const y = 1 + Math.floor(i / cols) * 0.8;
    const r = 0.22 + rnd() * 0.12;
    const s = rnd() < 0.4 ? circleShape(r) : regularPolygonShape(3 + ((rnd() * 6) | 0), r * 1.1);
    w.addBody(new Body(s, x, y, { angle: rnd() * 6, friction: 0.5, restitution: 0.1 }));
  }
  return w;
}

function measure(w, steps) {
  const acc = { total: 0, broad: 0, narrow: 0, solve: 0, integrate: 0, post: 0 };
  let worst = 0, contacts = 0, pairs = 0, awake = 0;
  for (let i = 0; i < steps; i++) {
    w.step(DT);
    const s = w.stats;
    for (const k in acc) acc[k] += s[k];
    worst = Math.max(worst, s.total);
    contacts += s.contacts; pairs += s.pairs; awake += s.awake;
  }
  for (const k in acc) acc[k] /= steps;
  return { ...acc, worst, contacts: contacts / steps, pairs: pairs / steps, awake: awake / steps };
}

const fmt = (x) => x.toFixed(2).padStart(6);

function row(label, n, r) {
  const fps = 1000 / r.total;
  console.log(
    `| ${label.padEnd(22)} | ${String(n).padStart(5)} | ${fmt(r.total)} | ${fmt(r.worst)} | ${fmt(r.broad)} | ${fmt(r.narrow)} | ${fmt(r.solve)} | ${fmt(r.integrate + r.post)} | ${String(Math.round(r.pairs)).padStart(6)} | ${String(Math.round(r.contacts)).padStart(6)} | ${String(Math.round(r.awake)).padStart(5)} | ${fps.toFixed(0).padStart(6)} |`,
  );
}

console.log(`Node ${process.version}, ${quick ? 'quick' : 'full'} run, dt=1/60, 8 velocity + 3 position iterations\n`);
console.log('All times are milliseconds per physics step (mean unless noted).\n');
console.log('| scenario               |     N |  mean  |  worst |  broad | narrow |  solve |  integ |  pairs | cntcts | awake | step/s |');
console.log('|------------------------|-------|--------|--------|--------|--------|--------|--------|--------|--------|-------|--------|');

const sizes = quick ? [500, 1000] : [500, 1000, 2000, 4000];
for (const n of sizes) {
  // warm up JIT on a small world first
  if (n === sizes[0]) measure(buildPile(200), 120);
  const w = buildPile(n, { sleep: false });
  measure(w, 60); // falling phase
  const active = measure(w, quick ? 120 : 240);
  row('pile, all awake', n, active);
  const ws = buildPile(n, { sleep: true });
  measure(ws, 60 * 15);
  row('pile, settled (sleep on)', n, measure(ws, 120));
}

// Constraint-heavy scene: chains of linked particles (ropes)
{
  const w = new World();
  w.allowSleep = false;
  w.addBody(new Body(boxShape(200, 1), 0, -0.5, { isStatic: true }));
  let links = 0;
  for (let r = 0; r < 25; r++) {
    let prev = w.staticBody, px = -24 + r * 2, py = 30;
    for (let i = 0; i < 40; i++) {
      const b = w.addBody(new Body(circleShape(0.08), px + (i + 1) * 0.25, py, { group: 1000 + r, density: 2 }));
      w.addJoint(new DistanceJoint(prev, b, prev === w.staticBody ? px : prev.x, py, b.x, b.y, { mode: 'rope' }));
      prev = b; links++;
    }
  }
  measure(w, 60);
  const r = measure(w, 180);
  row(`25 ropes (${links} joints)`, w.bodies.length, r);
}

// Raw broadphase efficiency: sweep-and-prune candidate pairs vs n(n-1)/2
{
  const w = buildPile(2000, { sleep: false });
  for (let i = 0; i < 300; i++) w.step(DT);
  const n = w.bodies.length;
  console.log(`\nBroadphase at N=${n}: ${w.stats.pairs} candidate pairs vs ${(n * (n - 1) / 2).toLocaleString()} brute-force pairs ` +
    `(${(100 * w.stats.pairs / (n * (n - 1) / 2)).toFixed(3)}%), ${w.stats.contacts} contact points.`);
}
