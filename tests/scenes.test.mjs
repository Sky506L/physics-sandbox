// Scene-level regression tests: structures, ropes and every built-in scene.
import test from 'node:test';
import assert from 'node:assert/strict';
import { World } from '../src/engine.js';
import { SCENES, ground, weldedWall, addRope, addCircle } from '../src/scenes.js';

const DT = 1 / 60;

test('welded brick tower (96 bricks, 274 welds) stands under its own weight', () => {
  const w = new World();
  w.allowSleep = false;
  const base = ground(w, 0, 100);
  const bricks = weldedWall(w, -3, 0, 6, 16, 1.0, 0.5, 'wood', 320, base);
  const n0 = w.joints.length;
  let maxF = 0;
  for (let i = 0; i < 600; i++) { w.step(DT); if (i > 30) for (const j of w.joints) maxF = Math.max(maxF, j.force); }
  assert.equal(w.joints.length, n0, 'no weld snapped');
  // physical bound: total weight ≈ 96 × 0.35 kg × g ≈ 330 N shared by 6 base welds
  assert.ok(maxF < 150, `peak weld force ${maxF.toFixed(0)} N`);
  assert.ok(Math.max(...bricks.map((b) => Math.abs(b.angle))) < 0.01, 'tower is upright');
});

test('rope holding a load 10× its own mass does not stretch (long-range tethers)', () => {
  const w = new World();
  ground(w, 0, 60);
  const ball = addCircle(w, 0, 6, 1, 'steel');
  addRope(w, 0, 14, 0, 7, w.staticBody, ball);
  let minY = Infinity, maxY = -Infinity;
  for (let i = 0; i < 300; i++) { w.step(DT); if (i > 60) { minY = Math.min(minY, ball.y); maxY = Math.max(maxY, ball.y); } }
  const hang = 14 - ball.y - 1;
  const rest = 7 * 1.04; // ropes are built with 4% slack
  assert.ok(Math.abs(hang - rest) < 0.02, `rope of ${rest.toFixed(2)} m hangs ${hang.toFixed(3)} m`);
  const ropeMass = w.bodies.filter((b) => b.kind === 'rope').reduce((m, b) => m + b.mass, 0);
  assert.ok(ball.mass > 10 * ropeMass, `load ${ball.mass.toFixed(1)} kg vs rope ${ropeMass.toFixed(1)} kg`);
  assert.ok(maxY - minY < 0.1, `no bouncing/energy gain: range ${(maxY - minY).toFixed(3)} m`);
});

for (const [name, scene] of Object.entries(SCENES)) {
  test(`scene "${scene.label}" runs 6 s stably`, () => {
    const w = new World();
    scene.setup?.(w);
    scene.build(w);
    for (let i = 0; i < 360; i++) w.step(DT);
    for (const b of w.bodies) {
      assert.ok(Number.isFinite(b.x + b.y + b.angle + b.vx + b.vy + b.w), `body ${b.id} became non-finite`);
      assert.ok(Math.hypot(b.vx, b.vy) < 60, `body ${b.id} exploded: v=${Math.hypot(b.vx, b.vy).toFixed(1)}`);
    }
  });
}
