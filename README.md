# Impulse: a 2D physics sandbox built from scratch

An interactive rigid-body sandbox running on a custom physics engine (no physics libraries,
no build step, no runtime dependencies). It has rigid bodies with friction, restitution, mass and
momentum, plus springs, ropes, rods, hinges with motors, breakable welds, Voronoi fracture,
island sleeping, live editing and real-time performance stats.

```
npm start          # http://localhost:8080 (zero-dependency static server)
npm test           # 35 physics-accuracy and regression tests (node:test)
npm run bench      # performance benchmark → markdown table
```

Requires Node ≥ 18 for the server, tests and benchmark. Any static file server also works, since the app is plain ES modules.
Scenes can be deep-linked, e.g. `http://localhost:8080/#destruction`.

## Features

| Area | What's there |
|---|---|
| Rigid bodies | Circles and convex polygons (up to 16 vertices, any hull you sketch), mass and inertia from density, static/dynamic toggle |
| Collisions | SAT with reference/incident edge clipping (two-point manifolds), closest-feature circle tests, speculative contacts, Coulomb friction, restitution |
| Joints | Springs (implicit, stiffness N/m + damping), rigid rods, ropes (particle chains + long-range tethers), hinges with motors, welds; any joint can be breakable |
| Destruction | Stone/glass bodies shatter on impact (Voronoi fracture conserving mass and momentum); welded brick structures crack apart joint by joint; explosions |
| Editing | Draw boxes/circles/polygons, link bodies, hinge/weld, erase, grab and throw, drag while paused, duplicate, full property inspector for bodies and joints |
| Simulation control | Play/pause/single step, 0.1×–4× speed, substeps, solver iterations, gravity presets, air drag, warm starting, sleeping and fracture toggles |
| Stats | FPS, physics vs render ms, per-phase breakdown (broadphase, narrowphase, solver, integrate, post), frame-time graph, live counters, in-app benchmark |
| Scenes | Playground, Pyramid (210), Avalanche (600), Stress test (1500), Demolition, Rope bridge, Newton's cradle, Machines (motor + car), Soft bodies, Dominoes |

### Controls

* **Left drag**: use the active tool. **Right/middle drag**: pan. **Wheel**: zoom at the cursor.
* `V` select/grab · `B` box · `C` circle · `P` polygon · `S` spring/rod · `O` rope · `H` hinge · `W` weld · `E` explode · `X` erase
* `Space` play/pause · `.` step · `1`–`6` speed · `R` reload scene · `F` fit view · `Del` delete · `Ctrl+D` duplicate · `Tab` panel · `?` help

## Project layout

```
index.html            app shell
src/engine.js         the physics engine (≈1.5k lines, no dependencies, runs in browser and Node)
src/render.js         Canvas2D renderer (batched by colour, interpolated, debug overlays, particles)
src/scenes.js         materials, construction helpers (ropes, welded walls, springs) and scenes
src/app.js            tools, input, inspector, panels, stats HUD, main loop
src/style.css         UI styling
tests/*.test.mjs      physics accuracy + regression tests
bench/bench.mjs       benchmark; bench/results.md holds the latest run
serve.mjs             static file server
```

## Engine design

Each step at a fixed 60 Hz, optionally divided into substeps:

1. **Broadphase**: incremental sweep-and-prune. Bodies stay sorted by AABB minimum along the axis of
   greatest spread (re-chosen every 32 steps), and insertion sort exploits frame coherence. At
   2000 bodies it tests about 0.24% of all pairs.
2. **Narrowphase**: bounding-circle early-out, then SAT on cached world-space vertices and normals,
   reference-face selection with hysteresis, and Sutherland–Hodgman clipping of the incident edge.
   Contacts carry feature IDs so accumulated impulses persist across frames.
3. **Velocity solver**: sequential impulses with warm starting. Friction is solved first, then normal
   impulses; two-point manifolds use a **2×2 block LCP solver**, which is what makes tall stacks stable.
   Joints use symmetric (alternating-direction) Gauss–Seidel sweeps.
4. **Position recovery**:
   * contacts use **split impulses**: penetration is fixed with pseudo-velocities that move bodies and are then discarded;
   * joints use **soft-step constraints** (mass-independent stiffness/damping, as in Box2D v3) followed by
     a bias-free **relax** pass, so constraint correction never turns into kinetic energy.
5. **Post-solve**: joint break checks, impact-driven fracture, and **island sleeping** (union-find over
   contacts and joints; an island sleeps once every body's fastest point has stayed under 5 cm/s for 0.5 s).

Rendering interpolates between the last two physics states, so slow motion stays smooth while the simulation keeps its fixed timestep.

## Testing physics accuracy

`npm test` runs 35 tests. Some compare against closed-form physics, the rest guard against specific failures found during development.

| Test | Checks |
|---|---|
| Mass properties | box/circle/triangle mass, centroid and inertia match the formulas exactly |
| Free fall | matches the discrete semi-implicit Euler solution to 1e-9; within the known O(dt) bound of ½gt² |
| Elastic collision | momentum conserved to 1e-9; KE within 2%; velocities match the 1-D analytic result |
| Off-centre collision | linear and angular momentum conserved exactly by the velocity solver; < 1% with position correction |
| Restitution | bounce height ≈ e² × drop height (e = 0.5, 0.8) within 8% |
| Friction | box holds on a 20° incline when μ > tanθ; slides at g(sinθ − μcosθ) within 3% |
| Pendulum | period matches 2π√(L/g)(1+θ²/16) within 1%; rod length held to 1 cm |
| Spring | equilibrium at mg/k within 1 cm; period 2π√(m/k) within 3% |
| Newton's cradle | the first four balls stop and the last leaves at the incoming speed (±3%) |
| Stacking | 120-box pyramid drifts < 8 cm and sleeps; 12-box column has max angular velocity < 0.01 rad/s |
| Energy | closed box of bouncing balls never gains > 3% energy; a confined random pile settles to KE < 1e-3 J |
| Fracture | pieces conserve area, mass, linear and angular momentum; hard impacts shatter, gentle contact doesn't |
| Joints | rope never exceeds max length but goes slack; motor reaches target speed; weld holds a cantilever and breaks over its limit |
| Structures | 96-brick welded tower stands with physically plausible weld forces; rope holding 10× its mass doesn't stretch |
| Robustness | 60 m/s ball doesn't tunnel; determinism; every built-in scene runs 6 s with no NaN or blow-up |

## Benchmark

`npm run bench` drops N mixed circles and 3–8-gons into a walled container (Node 22, one CPU core in
this environment, 8 velocity + 3 position iterations):

| scenario | N | mean ms/step | worst | broad | narrow | solve | contacts | steps/s |
|---|---|---|---|---|---|---|---|---|
| pile, all awake | 500 | **1.06** | 2.40 | 0.07 | 0.43 | 0.46 | 1126 | 946 |
| pile, settled (sleeping) | 500 | **0.03** | 0.05 | 0.01 | 0.01 | 0.00 | 0 | 35 737 |
| pile, all awake | 1000 | 3.19 | 6.22 | 0.17 | 1.01 | 1.74 | 2335 | 313 |
| pile, all awake | 2000 | 6.82 | 13.04 | 0.40 | 1.85 | 4.16 | 4627 | 147 |
| pile, all awake | 4000 | 15.26 | 23.98 | 0.94 | 4.07 | 8.97 | 9328 | 66 |
| 25 ropes, 1000 joints | 1001 | 0.61 | 2.57 | 0.05 | 0.05 | 0.35 | 143 | 1653 |

So 500 fully active bodies take about 6% of a 60 fps frame budget, and **2000 active bodies still run in real time**.
The in-app benchmark (Debug tab) gives similar numbers in Chromium (500: 0.9 ms, 2000: 5.9 ms).
Rendering 1500 bodies costs about 2 ms per frame, because bodies are batched into one path per colour.

## Optimisation log (profile-driven)

Profiled with `node --cpu-prof` on an active 2000-body pile. The baseline profile showed the solver at 38%,
`Map`-based arbiter lookup at about 20% (`_narrow` plus arbiter collection) and polygon SAT at 12%.

| # | Finding | Change |
|---|---|---|
| 1 | `Map` keyed by large non-SMI numbers hashes slowly | per-body arbiter lists with swap-remove slots: O(degree) lookup, no hashing; lookup disappeared from the profile |
| 2 | bodies and arbiters had several hidden classes (fields added after construction), so solver property access was polymorphic | every field initialised in constructors |
| 3 | many AABB-overlapping pairs are diagonal misses | bounding-circle early-out before SAT |
| 4 | repeated body property loads/stores in the hot contact kernel | load both bodies' velocities into locals once per manifold, write back once (about −12% on its own) |
| 5 | with the block solver, Box2D's iteration budget is enough | 10 → 8 velocity iterations; stacking tests still pass |
| 6 | sleeping only worked for small piles | point-speed sleep test (`\|v\| + \|ω\|·extent`): a settled 500-pile went from 1.05 to 0.03 ms/step |

Same harness, 2000 active bodies (medians of 5 runs for the final engine):

| | ms/step |
|---|---|
| baseline, 10 iterations | 8.77 |
| optimised, 10 iterations (same solver budget) | 7.41 (−16%) |
| optimised, 8 iterations (shipping default) | **6.82 (−22%)** |

These gains are understated: the final engine does *more* work per step than the baseline (split-impulse
position pass, block-solved position correction, joint relax pass), added to fix the accuracy problems below.

## Bugs found by testing (and fixed)

Building the tests and benchmarks turned up real engine problems. Each now has a regression test:

* **Piles never came to rest.** Restitution used the approach velocity measured *during* the warm-start
  pass, so resting contacts deep in a pile looked like > 1 m/s impacts and bounced forever.
  Fix: measure every contact's approach velocity first, then warm-start in a separate pass.
* **Tall stacks rocked.** One-point-at-a-time normal solving created spurious torques. Fix: 2×2 block LCP
  solver for two-point manifolds, also used in the position (split-impulse) pass.
* **Welded walls snapped under their own weight.** A redundant weld lattice built up self-balancing
  internal stress (1300 N peak in a 330 N tower). Fix: soft-step welds; peak force dropped to 67 N, close to the physical value.
* **Ropes stretched, then catapulted their load.** Baumgarte correction along a 32-link chain became real
  velocity. Fix: soft-step joints, a bias-free relax pass, and long-range tethers. A 7 m rope holding 10× its own
  mass now hangs at exactly its rest length in every solver configuration.
* **Newton's cradle acted as one block.** Simultaneous contacts share impulse. Fix (scene level): 1 cm gaps
  plus 8 substeps make the collisions sequential, and the momentum transfer becomes exact.

## Known limitations

* No continuous collision detection: very thin, very fast bodies can still tunnel. Speculative contacts
  and a per-step translation cap cover ordinary speeds; 60 m/s into a 0.5 m floor is tested.
* Convex shapes only. Concave shapes have to be built from welded convex pieces.
* Single-threaded. A worker-based simulation would free the main thread at 4000+ bodies.
