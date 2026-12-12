// ============================================================================
//  Impulse — a 2D rigid-body physics engine written from scratch.
//
//  Units: meters, kilograms, seconds, radians. +Y is up.
//
//  Pipeline per (sub)step:
//    1. Broadphase   — incremental sweep-and-prune on the axis of greatest spread
//    2. Narrowphase  — SAT + reference/incident edge clipping (polygons),
//                      closest-feature tests (circles); contact persistence via
//                      feature ids so impulses can be warm-started
//    3. Integrate velocities (gravity, forces, damping)
//    4. Sequential-impulse solver (contacts with Coulomb friction + restitution,
//       distance/spring/rope, revolute(+motor), weld and mouse joints)
//    5. Integrate positions (semi-implicit Euler)
//    6. Post-solve: joint breaking, fracture detection, island sleeping
// ============================================================================

export const CIRCLE = 0;
export const POLYGON = 1;

const MAX_POLY_VERTS = 16;

// ---------------------------------------------------------------------------
//  Shapes (immutable, shareable between bodies)
// ---------------------------------------------------------------------------

export function circleShape(radius) {
  return { type: CIRCLE, radius, area: Math.PI * radius * radius, inertia: 0 };
}

/** Andrew's monotone chain. Returns CCW hull, collinear points removed. */
export function convexHull(points) {
  const p = points.slice().sort((a, b) => a.x - b.x || a.y - b.y);
  if (p.length < 3) return p;
  const cross = (o, a, b) => (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
  const lower = [];
  for (const q of p) {
    while (lower.length >= 2 && cross(lower[lower.length - 2], lower[lower.length - 1], q) <= 1e-12) lower.pop();
    lower.push(q);
  }
  const upper = [];
  for (let i = p.length - 1; i >= 0; i--) {
    const q = p[i];
    while (upper.length >= 2 && cross(upper[upper.length - 2], upper[upper.length - 1], q) <= 1e-12) upper.pop();
    upper.push(q);
  }
  upper.pop();
  lower.pop();
  return lower.concat(upper);
}

/**
 * Builds a convex polygon from arbitrary points (hull is taken).
 * Returned vertices are relative to the centroid; `cx, cy` is the centroid in
 * the input frame so callers can place the body correctly.
 * Returns null for degenerate input.
 */
export function polygonShape(points) {
  let hull = convexHull(points);
  // weld near-duplicate vertices
  const welded = [];
  for (const q of hull) {
    if (!welded.some((w) => (w.x - q.x) ** 2 + (w.y - q.y) ** 2 < 1e-6)) welded.push(q);
  }
  hull = welded;
  // simplify very dense hulls to the vertex budget by dropping the smallest-contribution vertex
  while (hull.length > MAX_POLY_VERTS) {
    let best = 0, bestA = Infinity;
    for (let i = 0; i < hull.length; i++) {
      const a = hull[(i + hull.length - 1) % hull.length], b = hull[i], c = hull[(i + 1) % hull.length];
      const area = Math.abs((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x));
      if (area < bestA) { bestA = area; best = i; }
    }
    hull.splice(best, 1);
  }
  if (hull.length < 3) return null;

  const n = hull.length;
  const ox = hull[0].x, oy = hull[0].y;
  let area = 0, cx = 0, cy = 0;
  for (let i = 0; i < n; i++) {
    const ax = hull[i].x - ox, ay = hull[i].y - oy;
    const bx = hull[(i + 1) % n].x - ox, by = hull[(i + 1) % n].y - oy;
    const cr = ax * by - ay * bx;
    area += cr * 0.5;
    cx += (ax + bx) * cr;
    cy += (ay + by) * cr;
  }
  if (area < 1e-6) return null;
  cx = cx / (6 * area) + ox;
  cy = cy / (6 * area) + oy;

  const vx = new Float64Array(n), vy = new Float64Array(n);
  const nx = new Float64Array(n), ny = new Float64Array(n);
  let radius = 0;
  for (let i = 0; i < n; i++) {
    vx[i] = hull[i].x - cx;
    vy[i] = hull[i].y - cy;
    radius = Math.max(radius, Math.hypot(vx[i], vy[i]));
  }
  // second moment of area about centroid (unit density)
  let inertia = 0;
  for (let i = 0; i < n; i++) {
    const j = (i + 1) % n;
    const ex = vx[j] - vx[i], ey = vy[j] - vy[i];
    const len = Math.hypot(ex, ey);
    nx[i] = ey / len;
    ny[i] = -ex / len;
    const cr = vx[i] * vy[j] - vy[i] * vx[j];
    inertia += cr * (vx[i] * vx[i] + vy[i] * vy[i] + vx[i] * vx[j] + vy[i] * vy[j] + vx[j] * vx[j] + vy[j] * vy[j]) / 12;
  }
  return { type: POLYGON, count: n, vx, vy, nx, ny, area, inertia, radius, cx, cy };
}

export function boxShape(w, h) {
  return polygonShape([
    { x: -w / 2, y: -h / 2 }, { x: w / 2, y: -h / 2 },
    { x: w / 2, y: h / 2 }, { x: -w / 2, y: h / 2 },
  ]);
}

export function regularPolygonShape(sides, radius) {
  const pts = [];
  for (let i = 0; i < sides; i++) {
    const a = (i / sides) * Math.PI * 2 + Math.PI / sides;
    pts.push({ x: Math.cos(a) * radius, y: Math.sin(a) * radius });
  }
  return polygonShape(pts);
}

// ---------------------------------------------------------------------------
//  Body
// ---------------------------------------------------------------------------

let nextBodyId = 1;

export class Body {
  constructor(shape, x, y, opts = {}) {
    this.id = nextBodyId++;
    this.shape = shape;
    this.x = x; this.y = y; this.angle = opts.angle || 0;
    this.vx = opts.vx || 0; this.vy = opts.vy || 0; this.w = opts.w || 0;
    this.fx = 0; this.fy = 0; this.torque = 0;
    this.bvx = 0; this.bvy = 0; this.bw = 0; // split-impulse pseudo velocities
    this.density = opts.density ?? 1;
    this.friction = opts.friction ?? 0.5;
    this.restitution = opts.restitution ?? 0.1;
    this.linearDamping = opts.linearDamping ?? 0;
    this.angularDamping = opts.angularDamping ?? 0.02;
    this.isStatic = !!opts.isStatic;
    this.awake = !this.isStatic;
    this.sleepTime = 0;
    this.island = null;
    this.breakable = !!opts.breakable;
    this.toughness = opts.toughness ?? 7; // impact Δv (m/s) needed to shatter
    this.age = opts.age ?? 1; // seconds awake; fresh debris starts at 0 so it can't re-shatter instantly
    this.group = opts.group || 0; // bodies sharing a non-zero group never collide
    this.color = opts.color || null;
    this.kind = opts.kind || null; // free-form tag used by the UI (e.g. 'rope')
    this.joints = [];
    this.removed = false;
    this.index = 0;
    this.fracturePending = false;
    // render interpolation state
    this.px = x; this.py = y; this.pa = this.angle;
    this.cos = 1; this.sin = 0;
    this.minX = 0; this.minY = 0; this.maxX = 0; this.maxY = 0;
    // always define every field so all bodies share one hidden class (monomorphic solver access)
    this.wx = null; this.wy = null; this.wnx = null; this.wny = null;
    if (shape && shape.type === POLYGON) {
      const n = shape.count;
      this.wx = new Float64Array(n); this.wy = new Float64Array(n);
      this.wnx = new Float64Array(n); this.wny = new Float64Array(n);
    }
    this.arbs = []; // arbiters touching this body (adjacency + O(degree) pair lookup)
    this.mass = 0; this.invMass = 0; this.inertia = 0; this.invI = 0;
    this.computeMass();
    this.updateTransform();
  }

  computeMass() {
    const s = this.shape;
    if (this.isStatic || !s) {
      this.mass = 0; this.invMass = 0; this.inertia = 0; this.invI = 0;
      return;
    }
    this.mass = this.density * s.area;
    this.inertia = s.type === CIRCLE ? 0.5 * this.mass * s.radius * s.radius : this.density * s.inertia;
    this.invMass = this.mass > 0 ? 1 / this.mass : 0;
    this.invI = this.inertia > 0 ? 1 / this.inertia : 0;
  }

  setStatic(isStatic) {
    this.isStatic = isStatic;
    this.vx = this.vy = this.w = 0;
    this.awake = !isStatic;
    this.island = null;
    this.sleepTime = 0;
    this.computeMass();
  }

  setDensity(d) { this.density = d; this.computeMass(); }

  updateTransform() {
    const c = Math.cos(this.angle), s = Math.sin(this.angle);
    this.cos = c; this.sin = s;
    const sh = this.shape;
    if (!sh) return;
    if (sh.type === CIRCLE) {
      const r = sh.radius;
      this.minX = this.x - r; this.maxX = this.x + r;
      this.minY = this.y - r; this.maxY = this.y + r;
      return;
    }
    const n = sh.count, vx = sh.vx, vy = sh.vy, nx = sh.nx, ny = sh.ny;
    const wx = this.wx, wy = this.wy, wnx = this.wnx, wny = this.wny;
    let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
    const px = this.x, py = this.y;
    for (let i = 0; i < n; i++) {
      const X = px + c * vx[i] - s * vy[i];
      const Y = py + s * vx[i] + c * vy[i];
      wx[i] = X; wy[i] = Y;
      wnx[i] = c * nx[i] - s * ny[i];
      wny[i] = s * nx[i] + c * ny[i];
      if (X < x0) x0 = X; if (X > x1) x1 = X;
      if (Y < y0) y0 = Y; if (Y > y1) y1 = Y;
    }
    this.minX = x0; this.maxX = x1; this.minY = y0; this.maxY = y1;
  }

  applyImpulse(jx, jy, px, py) {
    this.vx += jx * this.invMass;
    this.vy += jy * this.invMass;
    this.w += this.invI * ((px - this.x) * jy - (py - this.y) * jx);
  }

  applyForce(fx, fy, px = this.x, py = this.y) {
    this.fx += fx; this.fy += fy;
    this.torque += (px - this.x) * fy - (py - this.y) * fx;
  }

  worldToLocal(px, py) {
    const dx = px - this.x, dy = py - this.y;
    return { x: this.cos * dx + this.sin * dy, y: -this.sin * dx + this.cos * dy };
  }

  localToWorld(lx, ly) {
    return { x: this.x + this.cos * lx - this.sin * ly, y: this.y + this.sin * lx + this.cos * ly };
  }

  containsPoint(px, py) {
    const sh = this.shape;
    if (!sh) return false;
    if (sh.type === CIRCLE) return (px - this.x) ** 2 + (py - this.y) ** 2 <= sh.radius * sh.radius;
    for (let i = 0; i < sh.count; i++) {
      if (this.wnx[i] * (px - this.wx[i]) + this.wny[i] * (py - this.wy[i]) > 0) return false;
    }
    return true;
  }

  /** World-space outline (circles approximated by a regular polygon). */
  worldPoints(circleSegments = 14) {
    const sh = this.shape;
    const out = [];
    if (sh.type === CIRCLE) {
      for (let i = 0; i < circleSegments; i++) {
        const a = this.angle + (i / circleSegments) * Math.PI * 2;
        out.push({ x: this.x + Math.cos(a) * sh.radius, y: this.y + Math.sin(a) * sh.radius });
      }
    } else {
      for (let i = 0; i < sh.count; i++) out.push({ x: this.wx[i], y: this.wy[i] });
    }
    return out;
  }

  kineticEnergy() {
    return 0.5 * this.mass * (this.vx * this.vx + this.vy * this.vy) + 0.5 * this.inertia * this.w * this.w;
  }
}

/** Create a polygon body from world-space points; body is placed at the centroid. */
export function polygonBodyFromWorld(points, opts = {}) {
  const shape = polygonShape(points);
  if (!shape) return null;
  const ox = shape.cx, oy = shape.cy;
  return new Body(shape, ox, oy, opts);
}

// ---------------------------------------------------------------------------
//  Narrowphase
// ---------------------------------------------------------------------------

// Scratch manifold (no allocation in the hot path)
const M = {
  count: 0, nx: 0, ny: 0,
  x: new Float64Array(2), y: new Float64Array(2), sep: new Float64Array(2), id: new Int32Array(2),
};

function circleCircle(a, b, margin) {
  const dx = b.x - a.x, dy = b.y - a.y;
  const rs = a.shape.radius + b.shape.radius;
  const d2 = dx * dx + dy * dy;
  if (d2 > (rs + margin) * (rs + margin)) { M.count = 0; return; }
  const d = Math.sqrt(d2);
  let nx = 0, ny = 1;
  if (d > 1e-9) { nx = dx / d; ny = dy / d; }
  const sep = d - rs;
  M.count = 1; M.nx = nx; M.ny = ny;
  const k = a.shape.radius + sep * 0.5;
  M.x[0] = a.x + nx * k; M.y[0] = a.y + ny * k; M.sep[0] = sep; M.id[0] = 0;
}

// a: polygon, b: circle. Normal points from a to b.
function polygonCircle(a, b, margin) {
  const n = a.shape.count, wx = a.wx, wy = a.wy, wnx = a.wnx, wny = a.wny;
  const cx = b.x, cy = b.y, r = b.shape.radius;
  let best = -Infinity, bi = 0;
  for (let i = 0; i < n; i++) {
    const s = wnx[i] * (cx - wx[i]) + wny[i] * (cy - wy[i]);
    if (s > r + margin) { M.count = 0; return; }
    if (s > best) { best = s; bi = i; }
  }
  const i2 = bi + 1 === n ? 0 : bi + 1;
  const v1x = wx[bi], v1y = wy[bi], v2x = wx[i2], v2y = wy[i2];
  let nx, ny, sep, id;
  if (best < 1e-9) {
    nx = wnx[bi]; ny = wny[bi]; sep = best - r; id = bi;
  } else {
    const u1 = (cx - v1x) * (v2x - v1x) + (cy - v1y) * (v2y - v1y);
    const u2 = (cx - v2x) * (v1x - v2x) + (cy - v2y) * (v1y - v2y);
    if (u1 <= 0 || u2 <= 0) {
      const vx = u1 <= 0 ? v1x : v2x, vy = u1 <= 0 ? v1y : v2y;
      const dx = cx - vx, dy = cy - vy;
      const d2 = dx * dx + dy * dy;
      if (d2 > (r + margin) * (r + margin)) { M.count = 0; return; }
      const d = Math.sqrt(d2);
      nx = dx / d; ny = dy / d; sep = d - r; id = 100 + (u1 <= 0 ? bi : i2);
    } else {
      nx = wnx[bi]; ny = wny[bi]; sep = best - r; id = bi;
    }
  }
  M.count = 1; M.nx = nx; M.ny = ny;
  const k = r + sep * 0.5;
  M.x[0] = cx - nx * k; M.y[0] = cy - ny * k; M.sep[0] = sep; M.id[0] = id;
}

let _sepEdge = 0;
function findMaxSeparation(A, B) {
  const na = A.shape.count, nb = B.shape.count;
  const ax = A.wx, ay = A.wy, anx = A.wnx, any = A.wny, bx = B.wx, by = B.wy;
  let best = -Infinity, bi = 0;
  for (let i = 0; i < na; i++) {
    const nx = anx[i], ny = any[i], vx = ax[i], vy = ay[i];
    let s = Infinity;
    for (let j = 0; j < nb; j++) {
      const d = nx * (bx[j] - vx) + ny * (by[j] - vy);
      if (d < s) s = d;
    }
    if (s > best) { best = s; bi = i; }
  }
  _sepEdge = bi;
  return best;
}

function polygonPolygon(a, b, margin, slop) {
  const sepA = findMaxSeparation(a, b);
  if (sepA > margin) { M.count = 0; return; }
  const edgeA = _sepEdge;
  const sepB = findMaxSeparation(b, a);
  if (sepB > margin) { M.count = 0; return; }
  const edgeB = _sepEdge;

  let R, I, e, flip;
  if (sepB > sepA + 0.1 * slop) { R = b; I = a; e = edgeB; flip = 1; } else { R = a; I = b; e = edgeA; flip = 0; }

  const rn = R.shape.count, inn = I.shape.count;
  const e2 = e + 1 === rn ? 0 : e + 1;
  const nx = R.wnx[e], ny = R.wny[e];
  // incident edge: most anti-parallel normal
  let ie = 0, minDot = Infinity;
  for (let i = 0; i < inn; i++) {
    const d = nx * I.wnx[i] + ny * I.wny[i];
    if (d < minDot) { minDot = d; ie = i; }
  }
  const ie2 = ie + 1 === inn ? 0 : ie + 1;
  let p1x = I.wx[ie], p1y = I.wy[ie], p2x = I.wx[ie2], p2y = I.wy[ie2];
  let id1 = 0, id2 = 1;

  const r1x = R.wx[e], r1y = R.wy[e], r2x = R.wx[e2], r2y = R.wy[e2];
  let tx = r2x - r1x, ty = r2y - r1y;
  const tl = Math.hypot(tx, ty); tx /= tl; ty /= tl;

  // clip against side plane 1: t·p >= t·r1
  const lo = tx * r1x + ty * r1y, hi = tx * r2x + ty * r2y;
  let d1 = tx * p1x + ty * p1y - lo, d2 = tx * p2x + ty * p2y - lo;
  if (d1 < 0 && d2 < 0) { M.count = 0; return; }
  if (d1 < 0) { const f = d1 / (d1 - d2); p1x += (p2x - p1x) * f; p1y += (p2y - p1y) * f; id1 = 2; }
  else if (d2 < 0) { const f = d1 / (d1 - d2); p2x = p1x + (p2x - p1x) * f; p2y = p1y + (p2y - p1y) * f; id2 = 3; }
  // side plane 2: t·p <= t·r2
  d1 = hi - (tx * p1x + ty * p1y); d2 = hi - (tx * p2x + ty * p2y);
  if (d1 < 0 && d2 < 0) { M.count = 0; return; }
  if (d1 < 0) { const f = d1 / (d1 - d2); p1x += (p2x - p1x) * f; p1y += (p2y - p1y) * f; id1 = 4; }
  else if (d2 < 0) { const f = d1 / (d1 - d2); p2x = p1x + (p2x - p1x) * f; p2y = p1y + (p2y - p1y) * f; id2 = 5; }

  const s1 = nx * (p1x - r1x) + ny * (p1y - r1y);
  const s2 = nx * (p2x - r1x) + ny * (p2y - r1y);
  let c = 0;
  const base = (flip << 20) | (e << 12) | (ie << 4);
  if (s1 <= margin) {
    M.x[c] = p1x - nx * s1 * 0.5; M.y[c] = p1y - ny * s1 * 0.5; M.sep[c] = s1; M.id[c] = base | id1; c++;
  }
  if (s2 <= margin) {
    M.x[c] = p2x - nx * s2 * 0.5; M.y[c] = p2y - ny * s2 * 0.5; M.sep[c] = s2; M.id[c] = base | id2; c++;
  }
  M.count = c;
  if (flip) { M.nx = -nx; M.ny = -ny; } else { M.nx = nx; M.ny = ny; }
}

/** Generic narrowphase. Requires a/b order: polygon before circle. Fills scratch manifold M. */
export function collide(a, b, margin = 0.02, slop = 0.005) {
  const ta = a.shape.type, tb = b.shape.type;
  if (ta === CIRCLE && tb === CIRCLE) circleCircle(a, b, margin);
  else if (ta === POLYGON && tb === CIRCLE) polygonCircle(a, b, margin);
  else polygonPolygon(a, b, margin, slop);
  return M;
}

// ---------------------------------------------------------------------------
//  Contacts
// ---------------------------------------------------------------------------

class Contact {
  constructor() {
    this.x = 0; this.y = 0; this.sep = 0; this.id = -1;
    this.Pn = 0; this.Pt = 0;
    this.rax = 0; this.ray = 0; this.rbx = 0; this.rby = 0;
    this.mn = 0; this.mt = 0; this.bias = 0; this.pbias = 0; this.Pb = 0;
  }
}

class Arbiter {
  constructor(a, b) {
    this.a = a; this.b = b;
    this.count = 0;
    this.c0 = new Contact(); this.c1 = new Contact();
    this.nx = 0; this.ny = 0;
    this.friction = Math.sqrt(a.friction * b.friction);
    this.restitution = Math.max(a.restitution, b.restitution);
    this.stamp = 0;
    this.block = false;
    this.needsBias = false;
    this.k11 = 0; this.k12 = 0; this.k22 = 0; this.i11 = 0; this.i12 = 0; this.i22 = 0;
    this.ia = -1; this.ib = -1; this.il = -1; // slots in a.arbs, b.arbs, world.arbList
  }

  update(m) {
    const c0 = this.c0, c1 = this.c1;
    const oc = this.count;
    const id0 = c0.id, id1 = c1.id, pn0 = c0.Pn, pt0 = c0.Pt, pn1 = c1.Pn, pt1 = c1.Pt;
    this.nx = m.nx; this.ny = m.ny;
    for (let k = 0; k < m.count; k++) {
      const c = k === 0 ? c0 : c1;
      const id = m.id[k];
      c.x = m.x[k]; c.y = m.y[k]; c.sep = m.sep[k]; c.id = id;
      if (oc > 0 && id === id0) { c.Pn = pn0; c.Pt = pt0; }
      else if (oc > 1 && id === id1) { c.Pn = pn1; c.Pt = pt1; }
      else { c.Pn = 0; c.Pt = 0; }
    }
    this.count = m.count;
    // keep material in sync with edits from the UI
    this.friction = Math.sqrt(this.a.friction * this.b.friction);
    this.restitution = Math.max(this.a.restitution, this.b.restitution);
  }
}

// ---------------------------------------------------------------------------
//  Joints
// ---------------------------------------------------------------------------

let nextJointId = 1;

export class Joint {
  constructor(a, b, opts = {}) {
    this.id = nextJointId++;
    this.a = a; this.b = b;
    this.breakForce = opts.breakForce ?? Infinity;
    this.collideConnected = !!opts.collideConnected;
    this.removed = false;
    this.color = opts.color || null;
    this.kind = opts.kind || null;
    this.force = 0; // last measured constraint force (N)
    this.linked = null; // joints to remove together with this one (rope tethers)
  }
  get active() { return this.a.awake || this.b.awake; }
  /** Bias-free solve run after position integration (removes correction velocity). */
  relax() {}
  localAnchor(body, wx, wy) {
    const dx = wx - body.x, dy = wy - body.y;
    return [body.cos * dx + body.sin * dy, -body.sin * dx + body.cos * dy];
  }
}

function rot(body, lx, ly) { return [body.cos * lx - body.sin * ly, body.sin * lx + body.cos * ly]; }

/**
 * Soft-step coefficients (mass independent), after Box2D v3 / Catto "Solver2D".
 * hz = 0 gives a rigid constraint with Baumgarte factor `beta`.
 *   impulse = -massScale * K⁻¹ (Cdot + biasRate·C) - impulseScale * accumulated
 */
export function softness(hz, zeta, h, beta = 0.2) {
  if (!hz) return { biasRate: beta / h, massScale: 1, impulseScale: 0 };
  const omega = 2 * Math.PI * hz;
  const a1 = 2 * zeta + h * omega, a2 = h * omega * a1, a3 = 1 / (1 + a2);
  return { biasRate: omega / a1, massScale: a2 * a3, impulseScale: a3 };
}

/**
 * Distance constraint in three flavours:
 *   'rod'    — rigid fixed length
 *   'spring' — Hookean spring (stiffness N/m, damping N·s/m) solved implicitly (soft constraint)
 *   'rope'   — inequality: length <= maxLength (slack allowed)
 */
export class DistanceJoint extends Joint {
  constructor(a, b, ax, ay, bx, by, opts = {}) {
    super(a, b, opts);
    this.type = 'distance';
    this.mode = opts.mode || 'rod';
    [this.lax, this.lay] = this.localAnchor(a, ax, ay);
    [this.lbx, this.lby] = this.localAnchor(b, bx, by);
    this.length = opts.length ?? Math.max(1e-3, Math.hypot(bx - ax, by - ay));
    this.stiffness = opts.stiffness ?? 100;
    this.damping = opts.damping ?? 1;
    this.impulse = 0;
    this.ms = 1; this.is = 0; this.gamma = 0; this.bias = 0; this.mass = 0;
  }
  anchors() {
    const [rax, ray] = rot(this.a, this.lax, this.lay);
    const [rbx, rby] = rot(this.b, this.lbx, this.lby);
    return [this.a.x + rax, this.a.y + ray, this.b.x + rbx, this.b.y + rby];
  }
  preStep(h, world) {
    const a = this.a, b = this.b;
    const rax = a.cos * this.lax - a.sin * this.lay, ray = a.sin * this.lax + a.cos * this.lay;
    const rbx = b.cos * this.lbx - b.sin * this.lby, rby = b.sin * this.lbx + b.cos * this.lby;
    this.rax = rax; this.ray = ray; this.rbx = rbx; this.rby = rby;
    const dx = b.x + rbx - a.x - rax, dy = b.y + rby - a.y - ray;
    const len = Math.hypot(dx, dy);
    let ux = 0, uy = 1;
    if (len > 1e-9) { ux = dx / len; uy = dy / len; }
    this.ux = ux; this.uy = uy; this.currentLength = len;
    const crA = rax * uy - ray * ux, crB = rbx * uy - rby * ux;
    const k = a.invMass + b.invMass + a.invI * crA * crA + b.invI * crB * crB;
    const C = len - this.length;
    const invH = 1 / h;
    if (this.mode === 'spring') {
      let gamma = h * (this.damping + h * this.stiffness);
      gamma = gamma > 0 ? 1 / gamma : 0;
      this.gamma = gamma;
      this.bias = C * h * this.stiffness * gamma;
      this.mass = k + gamma > 0 ? 1 / (k + gamma) : 0;
    } else {
      this.gamma = 0;
      this.mass = k > 0 ? 1 / k : 0;
      if (this.mode === 'rope' && C < 0) {
        // speculative: slack may close completely this step, but no further
        this.bias = C * invH; this.ms = 1; this.is = 0;
      } else {
        // damped soft-step correction: Baumgarte alone pumps energy along long chains
        const sf = softness(world.jointHertz, world.jointDamping, h, world.jointBaumgarte);
        this.bias = sf.biasRate * C; this.ms = sf.massScale; this.is = sf.impulseScale;
      }
    }
    if (!world.warmStarting) this.impulse = 0;
    const Px = this.impulse * ux, Py = this.impulse * uy;
    a.vx -= Px * a.invMass; a.vy -= Py * a.invMass; a.w -= a.invI * (rax * Py - ray * Px);
    b.vx += Px * b.invMass; b.vy += Py * b.invMass; b.w += b.invI * (rbx * Py - rby * Px);
  }
  solve() {
    const a = this.a, b = this.b;
    const rax = this.rax, ray = this.ray, rbx = this.rbx, rby = this.rby, ux = this.ux, uy = this.uy;
    const dvx = b.vx - b.w * rby - a.vx + a.w * ray;
    const dvy = b.vy + b.w * rbx - a.vy - a.w * rax;
    const Cdot = dvx * ux + dvy * uy;
    let l = this.mode === 'spring'
      ? -this.mass * (Cdot + this.bias + this.gamma * this.impulse)
      : -this.mass * this.ms * (Cdot + this.bias) - this.is * this.impulse;
    if (this.mode === 'rope') {
      const old = this.impulse;
      this.impulse = Math.min(0, old + l);
      l = this.impulse - old;
    } else {
      this.impulse += l;
    }
    const Px = l * ux, Py = l * uy;
    a.vx -= Px * a.invMass; a.vy -= Py * a.invMass; a.w -= a.invI * (rax * Py - ray * Px);
    b.vx += Px * b.invMass; b.vy += Py * b.invMass; b.w += b.invI * (rbx * Py - rby * Px);
  }
  relax() {
    if (this.mode === 'spring') return; // spring force is physical, not a correction
    const a = this.a, b = this.b;
    const rax = this.rax, ray = this.ray, rbx = this.rbx, rby = this.rby, ux = this.ux, uy = this.uy;
    const Cdot = (b.vx - b.w * rby - a.vx + a.w * ray) * ux + (b.vy + b.w * rbx - a.vy - a.w * rax) * uy;
    const slack = this.mode === 'rope' && this.ms === 1 && this.is === 0;
    let l = -this.mass * (Cdot + (slack ? this.bias : 0));
    if (this.mode === 'rope') {
      const old = this.impulse;
      this.impulse = Math.min(0, old + l);
      l = this.impulse - old;
    } else this.impulse += l;
    const Px = l * ux, Py = l * uy;
    a.vx -= Px * a.invMass; a.vy -= Py * a.invMass; a.w -= a.invI * (rax * Py - ray * Px);
    b.vx += Px * b.invMass; b.vy += Py * b.invMass; b.w += b.invI * (rbx * Py - rby * Px);
  }
  measure(invH) { this.force = Math.abs(this.impulse) * invH; return this.force; }
}

/** Pin joint: two anchor points held together; optional angular motor. */
export class RevoluteJoint extends Joint {
  constructor(a, b, x, y, opts = {}) {
    super(a, b, opts);
    this.type = 'revolute';
    [this.lax, this.lay] = this.localAnchor(a, x, y);
    [this.lbx, this.lby] = this.localAnchor(b, x, y);
    this.ix = 0; this.iy = 0;
    this.enableMotor = !!opts.enableMotor;
    this.motorSpeed = opts.motorSpeed ?? 0;
    this.maxMotorTorque = opts.maxMotorTorque ?? 1000;
    this.motorImpulse = 0;
  }
  anchors() {
    const [rax, ray] = rot(this.a, this.lax, this.lay);
    const [rbx, rby] = rot(this.b, this.lbx, this.lby);
    return [this.a.x + rax, this.a.y + ray, this.b.x + rbx, this.b.y + rby];
  }
  _prePoint(h, world) {
    const a = this.a, b = this.b;
    const rax = a.cos * this.lax - a.sin * this.lay, ray = a.sin * this.lax + a.cos * this.lay;
    const rbx = b.cos * this.lbx - b.sin * this.lby, rby = b.sin * this.lbx + b.cos * this.lby;
    this.rax = rax; this.ray = ray; this.rbx = rbx; this.rby = rby;
    const mA = a.invMass, mB = b.invMass, iA = a.invI, iB = b.invI;
    const k11 = mA + mB + iA * ray * ray + iB * rby * rby;
    const k12 = -iA * rax * ray - iB * rbx * rby;
    const k22 = mA + mB + iA * rax * rax + iB * rbx * rbx;
    let det = k11 * k22 - k12 * k12;
    det = det !== 0 ? 1 / det : 0;
    this.m11 = det * k22; this.m12 = -det * k12; this.m22 = det * k11;
    const Cx = b.x + rbx - a.x - rax, Cy = b.y + rby - a.y - ray;
    const sf = softness(world.jointHertz, world.jointDamping, h, world.jointBaumgarte);
    this.bx = -sf.biasRate * Cx; this.by = -sf.biasRate * Cy;
    this.pms = sf.massScale; this.pis = sf.impulseScale;
    if (!world.warmStarting) { this.ix = 0; this.iy = 0; this.motorImpulse = 0; if (this.angImpulse !== undefined) this.angImpulse = 0; }
  }
  _solvePoint() {
    const a = this.a, b = this.b;
    const rax = this.rax, ray = this.ray, rbx = this.rbx, rby = this.rby;
    const cdx = b.vx - b.w * rby - a.vx + a.w * ray;
    const cdy = b.vy + b.w * rbx - a.vy - a.w * rax;
    const rx = this.bx - cdx, ry = this.by - cdy, ms = this.pms, is = this.pis;
    const lx = ms * (this.m11 * rx + this.m12 * ry) - is * this.ix;
    const ly = ms * (this.m12 * rx + this.m22 * ry) - is * this.iy;
    this.ix += lx; this.iy += ly;
    a.vx -= lx * a.invMass; a.vy -= ly * a.invMass; a.w -= a.invI * (rax * ly - ray * lx);
    b.vx += lx * b.invMass; b.vy += ly * b.invMass; b.w += b.invI * (rbx * ly - rby * lx);
  }
  _relaxPoint() {
    const a = this.a, b = this.b;
    const rax = this.rax, ray = this.ray, rbx = this.rbx, rby = this.rby;
    const cdx = b.vx - b.w * rby - a.vx + a.w * ray;
    const cdy = b.vy + b.w * rbx - a.vy - a.w * rax;
    const lx = -(this.m11 * cdx + this.m12 * cdy), ly = -(this.m12 * cdx + this.m22 * cdy);
    this.ix += lx; this.iy += ly;
    a.vx -= lx * a.invMass; a.vy -= ly * a.invMass; a.w -= a.invI * (rax * ly - ray * lx);
    b.vx += lx * b.invMass; b.vy += ly * b.invMass; b.w += b.invI * (rbx * ly - rby * lx);
  }
  relax() { this._relaxPoint(); }
  preStep(h, world) {
    this._prePoint(h, world);
    const a = this.a, b = this.b;
    const kA = a.invI + b.invI;
    this.angMass = kA > 0 ? 1 / kA : 0;
    if (!this.enableMotor) this.motorImpulse = 0;
    const Px = this.ix, Py = this.iy, Mi = this.motorImpulse;
    a.vx -= Px * a.invMass; a.vy -= Py * a.invMass; a.w -= a.invI * (this.rax * Py - this.ray * Px + Mi);
    b.vx += Px * b.invMass; b.vy += Py * b.invMass; b.w += b.invI * (this.rbx * Py - this.rby * Px + Mi);
    this.h = h;
  }
  solve() {
    if (this.enableMotor) {
      const a = this.a, b = this.b;
      const Cdot = b.w - a.w - this.motorSpeed;
      let l = -this.angMass * Cdot;
      const old = this.motorImpulse, max = this.maxMotorTorque * this.h;
      this.motorImpulse = Math.max(-max, Math.min(max, old + l));
      l = this.motorImpulse - old;
      a.w -= a.invI * l; b.w += b.invI * l;
    }
    this._solvePoint();
  }
  measure(invH) { this.force = Math.hypot(this.ix, this.iy) * invH; return this.force; }
}

/**
 * Weld joint: locks relative position and angle. Used to glue destructible structures.
 * With `hz > 0` it becomes a stiff-but-soft weld: redundant weld lattices (brick walls)
 * otherwise accumulate self-equilibrated internal stress that falsely snaps joints.
 */
export class WeldJoint extends RevoluteJoint {
  constructor(a, b, x, y, opts = {}) {
    super(a, b, x, y, opts);
    this.type = 'weld';
    this.refAngle = b.angle - a.angle;
    this.angImpulse = 0;
    this.hz = opts.hz ?? null; // null → world joint softness
    this.zeta = opts.zeta ?? null;
    this.breakTorque = opts.breakTorque ?? (this.breakForce === Infinity ? Infinity : this.breakForce * 0.25);
  }
  preStep(h, world) {
    this._prePoint(h, world);
    const a = this.a, b = this.b;
    const kA = a.invI + b.invI;
    this.angMass = kA > 0 ? 1 / kA : 0;
    const sf = softness(this.hz ?? world.jointHertz, this.zeta ?? world.jointDamping, h, world.jointBaumgarte);
    this.biasRate = sf.biasRate; this.massScale = sf.massScale; this.impulseScale = sf.impulseScale;
    this.Ca = b.angle - a.angle - this.refAngle;
    this.Cx = b.x + this.rbx - a.x - this.rax;
    this.Cy = b.y + this.rby - a.y - this.ray;
    const Px = this.ix, Py = this.iy, Ai = this.angImpulse;
    a.vx -= Px * a.invMass; a.vy -= Py * a.invMass; a.w -= a.invI * (this.rax * Py - this.ray * Px + Ai);
    b.vx += Px * b.invMass; b.vy += Py * b.invMass; b.w += b.invI * (this.rbx * Py - this.rby * Px + Ai);
  }
  solve() {
    const a = this.a, b = this.b, ms = this.massScale, is = this.impulseScale, br = this.biasRate;
    // angular
    const la = -this.angMass * ms * (b.w - a.w + br * this.Ca) - is * this.angImpulse;
    this.angImpulse += la;
    a.w -= a.invI * la; b.w += b.invI * la;
    // point
    const rax = this.rax, ray = this.ray, rbx = this.rbx, rby = this.rby;
    const cdx = b.vx - b.w * rby - a.vx + a.w * ray + br * this.Cx;
    const cdy = b.vy + b.w * rbx - a.vy - a.w * rax + br * this.Cy;
    const lx = -ms * (this.m11 * cdx + this.m12 * cdy) - is * this.ix;
    const ly = -ms * (this.m12 * cdx + this.m22 * cdy) - is * this.iy;
    this.ix += lx; this.iy += ly;
    a.vx -= lx * a.invMass; a.vy -= ly * a.invMass; a.w -= a.invI * (rax * ly - ray * lx);
    b.vx += lx * b.invMass; b.vy += ly * b.invMass; b.w += b.invI * (rbx * ly - rby * lx);
  }
  relax() {
    const a = this.a, b = this.b;
    const la = -this.angMass * (b.w - a.w);
    this.angImpulse += la;
    a.w -= a.invI * la; b.w += b.invI * la;
    this._relaxPoint();
  }
  measure(invH) {
    const f = Math.hypot(this.ix, this.iy) * invH;
    const t = Math.abs(this.angImpulse) * invH;
    this.force = f;
    this.torqueMeasured = t;
    return t > this.breakTorque ? Infinity : f;
  }
}

/** Soft spring dragging a body point toward a target (used for mouse interaction). */
export class MouseJoint extends Joint {
  constructor(body, x, y, opts = {}) {
    super(body, null, opts);
    this.type = 'mouse';
    [this.lx, this.ly] = this.localAnchor(body, x, y);
    this.tx = x; this.ty = y;
    this.hz = opts.hz ?? 5;
    this.zeta = opts.zeta ?? 0.7;
    this.maxForce = opts.maxForce ?? 1000 * Math.max(body.mass, 0.1);
    this.ix = 0; this.iy = 0;
  }
  get active() { return true; }
  anchors() { const [rx, ry] = rot(this.a, this.lx, this.ly); return [this.a.x + rx, this.a.y + ry, this.tx, this.ty]; }
  preStep(h) {
    const b = this.a;
    b.sleepTime = 0;
    const m = Math.max(b.mass, 1e-3);
    const omega = 2 * Math.PI * this.hz;
    const d = 2 * m * this.zeta * omega, k = m * omega * omega;
    let gamma = h * (d + h * k); gamma = gamma > 0 ? 1 / gamma : 0;
    this.gamma = gamma;
    const beta = h * k * gamma;
    const rx = b.cos * this.lx - b.sin * this.ly, ry = b.sin * this.lx + b.cos * this.ly;
    this.rx = rx; this.ry = ry;
    const k11 = b.invMass + b.invI * ry * ry + gamma;
    const k12 = -b.invI * rx * ry;
    const k22 = b.invMass + b.invI * rx * rx + gamma;
    let det = k11 * k22 - k12 * k12; det = det !== 0 ? 1 / det : 0;
    this.m11 = det * k22; this.m12 = -det * k12; this.m22 = det * k11;
    this.cx = (b.x + rx - this.tx) * beta; this.cy = (b.y + ry - this.ty) * beta;
    this.maxImpulse = this.maxForce * h;
    b.w *= 0.98;
    b.vx += this.ix * b.invMass; b.vy += this.iy * b.invMass; b.w += b.invI * (rx * this.iy - ry * this.ix);
  }
  solve() {
    const b = this.a, rx = this.rx, ry = this.ry;
    const cdx = b.vx - b.w * ry, cdy = b.vy + b.w * rx;
    const qx = -(cdx + this.cx + this.gamma * this.ix), qy = -(cdy + this.cy + this.gamma * this.iy);
    let lx = this.m11 * qx + this.m12 * qy, ly = this.m12 * qx + this.m22 * qy;
    const ox = this.ix, oy = this.iy;
    this.ix += lx; this.iy += ly;
    const mag = Math.hypot(this.ix, this.iy);
    if (mag > this.maxImpulse) { this.ix *= this.maxImpulse / mag; this.iy *= this.maxImpulse / mag; }
    lx = this.ix - ox; ly = this.iy - oy;
    b.vx += lx * b.invMass; b.vy += ly * b.invMass; b.w += b.invI * (rx * ly - ry * lx);
  }
  measure() { return 0; }
}

// ---------------------------------------------------------------------------
//  World
// ---------------------------------------------------------------------------

function now() { return performance.now(); }

export class World {
  constructor(opts = {}) {
    this.gravityX = opts.gravityX ?? 0;
    this.gravityY = opts.gravityY ?? -9.81;
    this.bodies = [];
    this.joints = [];
    this.arbList = [];
    this.solveList = [];
    this.velocityIterations = opts.velocityIterations ?? 8;
    this.positionIterations = opts.positionIterations ?? 3;
    this.relaxIterations = opts.relaxIterations ?? 3;
    this.substeps = opts.substeps ?? 1;
    this.warmStarting = opts.warmStarting ?? true;
    this.allowSleep = opts.allowSleep ?? true;
    this.timeToSleep = 0.5;
    this.linearSleepTolerance = 0.05;
    this.angularSleepTolerance = 0.25; // rad/s hard cap; the main test is point speed
    this.baumgarte = 0.2;
    this.jointBaumgarte = 0.2; // used when jointHertz = 0 (plain Baumgarte)
    this.jointHertz = 60; // soft-step joint stiffness (Box2D v3 defaults)
    this.jointDamping = 2;
    this.slop = 0.005;
    this.margin = 0.02; // speculative contact distance
    this.restitutionThreshold = 1.0;
    this.maxTranslation = 4; // per step, prevents numerical explosions
    this.enableFracture = true;
    this.airDrag = 0; // global linear damping (1/s)
    this.maxBodies = 6000;
    this.staticBody = new Body(null, 0, 0, { isStatic: true });
    this.sap = [];
    this._pairs = [];
    this._pairCount = 0;
    this.sapAxis = 0;
    this.stamp = 0;
    this.time = 0;
    this.stepCount = 0;
    this.events = []; // {type:'fracture'|'break', x, y} consumed by the UI
    this._dirty = false;
    this._wakeQueue = [];
    this._fractureQueue = [];
    this._uf = new Int32Array(1024);
    this._ufMin = new Float64Array(1024);
    this.random = opts.random || Math.random;
    this.stats = {
      broad: 0, narrow: 0, solve: 0, integrate: 0, post: 0, total: 0,
      pairs: 0, contacts: 0, arbiters: 0, awake: 0, bodies: 0, joints: 0, steps: 0,
    };
  }

  // ---- membership ---------------------------------------------------------

  addBody(b) {
    b.removed = false;
    this.bodies.push(b);
    if (b.shape) this.sap.push(b);
    return b;
  }

  removeBody(b) {
    if (b.removed) return;
    b.removed = true;
    this._dirty = true;
    for (const j of b.joints.slice()) this.removeJoint(j);
    while (b.arbs.length) {
      const arb = b.arbs[b.arbs.length - 1];
      this.wakeBody(arb.a === b ? arb.b : arb.a);
      this._removeArbiter(arb);
    }
  }

  addJoint(j) {
    j.removed = false;
    this.joints.push(j);
    j.a.joints.push(j);
    if (j.b) j.b.joints.push(j);
    this.wakeBody(j.a);
    if (j.b) this.wakeBody(j.b);
    return j;
  }

  removeJoint(j) {
    if (j.removed) return;
    j.removed = true;
    // cutting a rope link releases the rope's long-range tethers
    if (j.linked) { const l = j.linked; j.linked = null; for (const t of l) this.removeJoint(t); }
    const i = this.joints.indexOf(j);
    if (i >= 0) this.joints.splice(i, 1);
    for (const body of [j.a, j.b]) {
      if (!body) continue;
      const k = body.joints.indexOf(j);
      if (k >= 0) body.joints.splice(k, 1);
      this.wakeBody(body);
    }
  }

  clear() {
    for (const b of this.bodies) b.arbs.length = 0;
    this.bodies = []; this.joints = []; this.arbList = []; this.sap = [];
    this.solveList = []; this._fractureQueue = []; this._wakeQueue = []; this.events = [];
    this.staticBody.joints = [];
    this.time = 0; this.stepCount = 0;
  }

  wakeBody(b) {
    if (!b || b.isStatic || b.removed) return;
    if (b.island) {
      const isl = b.island;
      for (let i = 0; i < isl.length; i++) {
        const m = isl[i];
        m.island = null; m.awake = !m.isStatic && !m.removed; m.sleepTime = 0;
      }
    }
    b.awake = true; b.sleepTime = 0; b.island = null;
  }

  wakeAll() { for (const b of this.bodies) this.wakeBody(b); }

  _compact() {
    if (!this._dirty) return;
    this.bodies = this.bodies.filter((b) => !b.removed);
    this.sap = this.sap.filter((b) => !b.removed);
    this._dirty = false;
  }

  // ---- queries ------------------------------------------------------------

  queryPoint(x, y) {
    for (let i = this.bodies.length - 1; i >= 0; i--) {
      const b = this.bodies[i];
      if (!b.removed && b.shape && x >= b.minX && x <= b.maxX && y >= b.minY && y <= b.maxY && b.containsPoint(x, y)) return b;
    }
    return null;
  }

  queryPointAll(x, y) {
    const out = [];
    for (let i = this.bodies.length - 1; i >= 0; i--) {
      const b = this.bodies[i];
      if (!b.removed && b.shape && b.containsPoint(x, y)) out.push(b);
    }
    return out;
  }

  queryAABB(x0, y0, x1, y1) {
    return this.bodies.filter((b) => !b.removed && b.shape && b.maxX >= x0 && b.minX <= x1 && b.maxY >= y0 && b.minY <= y1);
  }

  /** Radial blast: velocity change falls off linearly; shatters breakables in the inner core. */
  explode(x, y, radius, strength) {
    for (const b of this.bodies.slice()) {
      if (b.isStatic || b.removed || !b.shape) continue;
      const dx = b.x - x, dy = b.y - y;
      const d = Math.hypot(dx, dy);
      if (d > radius + b.shape.radius) continue;
      this.wakeBody(b);
      const f = Math.max(0, 1 - d / (radius + b.shape.radius));
      const nx = d > 1e-6 ? dx / d : 0, ny = d > 1e-6 ? dy / d : 1;
      const dv = strength * f;
      b.vx += nx * dv; b.vy += ny * dv;
      b.w += (this.random() - 0.5) * dv * 0.5;
      if (this.enableFracture && b.breakable && d < radius * 0.6) this._queueFracture(b, x, y);
    }
    this._processFractures(Infinity);
  }

  // ---- arbiter bookkeeping (swap-remove slots, no hashing) -----------------

  get arbiters() { return this.arbList; }

  _findArbiter(a, b) {
    // scan the shorter adjacency list (static ground can touch thousands of bodies)
    if (a.arbs.length <= b.arbs.length) {
      const l = a.arbs;
      for (let i = 0; i < l.length; i++) { const r = l[i]; if (r.b === b || r.a === b) return r; }
    } else {
      const l = b.arbs;
      for (let i = 0; i < l.length; i++) { const r = l[i]; if (r.a === a || r.b === a) return r; }
    }
    return null;
  }

  _addArbiter(a, b) {
    const arb = new Arbiter(a, b);
    arb.ia = a.arbs.length; a.arbs.push(arb);
    arb.ib = b.arbs.length; b.arbs.push(arb);
    arb.il = this.arbList.length; this.arbList.push(arb);
    return arb;
  }

  _removeArbiter(arb) {
    const unslot = (list, i, owner) => {
      const last = list.pop();
      if (i < list.length) {
        list[i] = last;
        if (owner === undefined) last.il = i;
        else if (last.a === owner) last.ia = i; else last.ib = i;
      }
    };
    unslot(arb.a.arbs, arb.ia, arb.a);
    unslot(arb.b.arbs, arb.ib, arb.b);
    unslot(this.arbList, arb.il, undefined);
    arb.il = -1;
  }

  // ---- broadphase ---------------------------------------------------------

  _broadphase() {
    const list = this.sap;
    const n = list.length;
    // choose sweep axis by spread every 30 steps
    if ((this.stepCount & 31) === 0 && n > 1) {
      let sx = 0, sy = 0, sxx = 0, syy = 0, c = 0;
      for (let i = 0; i < n; i++) {
        const b = list[i];
        if (b.isStatic) continue;
        sx += b.x; sy += b.y; sxx += b.x * b.x; syy += b.y * b.y; c++;
      }
      if (c > 1) {
        const vx = sxx / c - (sx / c) ** 2, vy = syy / c - (sy / c) ** 2;
        const axis = vy > vx * 1.5 ? 1 : vx > vy * 1.5 ? 0 : this.sapAxis;
        if (axis !== this.sapAxis) {
          this.sapAxis = axis;
          list.sort(axis === 0 ? (a, b) => a.minX - b.minX : (a, b) => a.minY - b.minY);
        }
      }
    }
    const axis = this.sapAxis;
    // insertion sort: near O(n) thanks to temporal coherence
    if (axis === 0) {
      for (let i = 1; i < n; i++) {
        const b = list[i], key = b.minX;
        let j = i - 1;
        while (j >= 0 && list[j].minX > key) { list[j + 1] = list[j]; j--; }
        list[j + 1] = b;
      }
    } else {
      for (let i = 1; i < n; i++) {
        const b = list[i], key = b.minY;
        let j = i - 1;
        while (j >= 0 && list[j].minY > key) { list[j + 1] = list[j]; j--; }
        list[j + 1] = b;
      }
    }

    const margin = this.margin;
    const pb = this._pairs;
    let pairs = 0;
    for (let i = 0; i < n; i++) {
      const a = list[i];
      const aAwake = a.awake;
      let lim, o0, o1;
      if (axis === 0) { lim = a.maxX + margin; o0 = a.minY - margin; o1 = a.maxY + margin; }
      else { lim = a.maxY + margin; o0 = a.minX - margin; o1 = a.maxX + margin; }
      for (let j = i + 1; j < n; j++) {
        const b = list[j];
        if (axis === 0) {
          if (b.minX > lim) break;
          if (b.minY > o1 || b.maxY < o0) continue;
        } else {
          if (b.minY > lim) break;
          if (b.minX > o1 || b.maxX < o0) continue;
        }
        if (!aAwake && !b.awake) continue;
        if (a.isStatic && b.isStatic) continue;
        if (a.group !== 0 && a.group === b.group) continue;
        if ((a.joints.length && b.joints.length) && this._jointBlocks(a, b)) continue;
        pb[pairs++] = a; pb[pairs++] = b;
      }
    }
    this._pairCount = pairs;
    this.stats.pairs = pairs >> 1;
  }

  _jointBlocks(a, b) {
    const js = a.joints.length < b.joints.length ? a.joints : b.joints;
    for (let i = 0; i < js.length; i++) {
      const j = js[i];
      if (!j.collideConnected && ((j.a === a && j.b === b) || (j.a === b && j.b === a))) return true;
    }
    return false;
  }

  _narrow(a, b) {
    // canonical order: polygon before circle, then by id
    if (a.shape.type !== b.shape.type) {
      if (a.shape.type === CIRCLE) { const t = a; a = b; b = t; }
    } else if (a.id > b.id) { const t = a; a = b; b = t; }
    // bounding-circle early out (cheaper than SAT for diagonal AABB overlaps)
    const dx = b.x - a.x, dy = b.y - a.y, rs = a.shape.radius + b.shape.radius + this.margin;
    let arb = this._findArbiter(a, b);
    let m = null;
    if (dx * dx + dy * dy <= rs * rs) m = collide(a, b, this.margin, this.slop);
    if (m === null || m.count === 0) {
      if (arb) this._removeArbiter(arb);
      return;
    }
    if (!arb) arb = this._addArbiter(a, b);
    arb.update(m);
    arb.stamp = this.stamp;
    // touching a sleeping island wakes it (deferred until arbiter collection)
    if (a.awake !== b.awake) {
      const sleeper = a.awake ? b : a;
      if (!sleeper.isStatic) this._wakeQueue.push(sleeper);
    }
  }

  // ---- step ---------------------------------------------------------------

  step(dt) {
    const t0 = now();
    const s = this.stats;
    s.broad = s.narrow = s.solve = s.integrate = s.post = 0;
    this._compact();
    for (const b of this.bodies) { b.px = b.x; b.py = b.y; b.pa = b.angle; }
    const n = Math.max(1, this.substeps | 0);
    const h = dt / n;
    for (let i = 0; i < n; i++) this._substep(h);
    s.total = now() - t0;
    s.bodies = this.bodies.length;
    s.joints = this.joints.length;
    s.steps++;
  }

  _substep(h) {
    const invH = 1 / h;
    const st = this.stats;
    this.stamp++;
    this.stepCount++;
    this.time += h;

    // ---- collision detection
    let t = now();
    this._broadphase();
    const tb = now();
    st.broad += tb - t;
    const pb = this._pairs;
    for (let i = 0, n = this._pairCount; i < n; i += 2) this._narrow(pb[i], pb[i + 1]);

    // ---- collect arbiters, drop stale ones (keep sleeping contacts for warm start)
    const solve = this.solveList;
    solve.length = 0;
    const dormant = [];
    const stamp = this.stamp;
    const al = this.arbList;
    for (let i = al.length - 1; i >= 0; i--) {
      const arb = al[i];
      if (arb.stamp === stamp) { solve.push(arb); continue; }
      if (!arb.a.awake && !arb.b.awake) dormant.push(arb);
      else this._removeArbiter(arb); // swaps in an already-visited element: safe when iterating backwards
    }
    // wake requests from contacts and joints
    for (const j of this.joints) {
      if (j.b && j.a.awake !== j.b.awake) this._wakeQueue.push(j.a.awake ? j.b : j.a);
    }
    if (this._wakeQueue.length) {
      for (const b of this._wakeQueue) this.wakeBody(b);
      this._wakeQueue.length = 0;
      for (const arb of dormant) if (arb.a.awake || arb.b.awake) { arb.stamp = stamp; solve.push(arb); }
    }
    let contacts = 0;
    for (let i = 0; i < solve.length; i++) contacts += solve[i].count;
    st.contacts = contacts;
    st.arbiters = this.arbList.length;
    const tn = now();
    st.narrow += tn - tb;

    // ---- integrate velocities
    const gx = this.gravityX, gy = this.gravityY;
    const bodies = this.bodies;
    let awake = 0;
    for (let i = 0; i < bodies.length; i++) {
      const b = bodies[i];
      b.index = i;
      if (!b.awake) continue;
      awake++;
      b.vx += h * (gx + b.fx * b.invMass);
      b.vy += h * (gy + b.fy * b.invMass);
      b.w += h * b.torque * b.invI;
      const ld = b.linearDamping + this.airDrag;
      if (ld) { const d = 1 / (1 + h * ld); b.vx *= d; b.vy *= d; }
      if (b.angularDamping) b.w *= 1 / (1 + h * b.angularDamping);
    }
    st.awake = awake;
    const ti = now();
    st.integrate += ti - tn;

    // ---- prestep
    for (let i = 0; i < solve.length; i++) this._preStep(solve[i], invH);
    const joints = this.joints;
    const activeJoints = [];
    for (let i = 0; i < joints.length; i++) {
      const j = joints[i];
      if (j.active) { j.preStep(h, this); activeJoints.push(j); }
    }
    if (this.warmStarting) for (let i = 0; i < solve.length; i++) this._warmStart(solve[i]);

    // ---- iterate
    const iters = this.velocityIterations;
    const nj = activeJoints.length;
    for (let it = 0; it < iters; it++) {
      // symmetric Gauss-Seidel over joints: alternating sweep direction carries load
      // along chains (ropes, bridges) end-to-end every iteration instead of one link per iteration
      if (it & 1) for (let i = nj - 1; i >= 0; i--) activeJoints[i].solve();
      else for (let i = 0; i < nj; i++) activeJoints[i].solve();
      for (let i = 0; i < solve.length; i++) this._solveContact(solve[i]);
    }
    for (let it = 0; it < this.positionIterations; it++) {
      for (let i = 0; i < solve.length; i++) this._solveContactBias(solve[i]);
    }
    const ts = now();
    st.solve += ts - ti;

    // ---- integrate positions
    const maxT = this.maxTranslation;
    for (let i = 0; i < bodies.length; i++) {
      const b = bodies[i];
      if (!b.awake) continue;
      const d2 = (b.vx * b.vx + b.vy * b.vy) * h * h;
      if (d2 > maxT * maxT) {
        const s = maxT / Math.sqrt(d2);
        b.vx *= s; b.vy *= s;
      }
      b.x += (b.vx + b.bvx) * h; b.y += (b.vy + b.bvy) * h; b.angle += (b.w + b.bw) * h;
      b.bvx = b.bvy = b.bw = 0;
      b.age += h;
      b.updateTransform();
      b.fx = b.fy = b.torque = 0;
    }
    // relax: bias-free joint iterations so correction velocity doesn't persist as kinetic energy
    if (nj) {
      for (let it = 0; it < this.relaxIterations; it++) {
        if (it & 1) for (let i = nj - 1; i >= 0; i--) activeJoints[i].relax();
        else for (let i = 0; i < nj; i++) activeJoints[i].relax();
      }
    }
    const tp = now();
    st.integrate += tp - ts;

    // ---- post-solve: breaking joints, fracture, sleep
    for (let i = activeJoints.length - 1; i >= 0; i--) {
      const j = activeJoints[i];
      if (j.measure(invH) > j.breakForce) {
        const [ax, ay] = j.anchors();
        this.events.push({ type: 'break', x: ax, y: ay });
        this.removeJoint(j);
      }
    }
    if (this.enableFracture) {
      for (let i = 0; i < solve.length; i++) {
        const arb = solve[i];
        const a = arb.a, b = arb.b;
        if (!a.breakable && !b.breakable) continue;
        let J = arb.c0.Pn; if (arb.count > 1) J += arb.c1.Pn;
        for (let k = 0; k < 2; k++) {
          const body = k === 0 ? a : b;
          if (!body.breakable || body.fracturePending || body.age < 0.1) continue;
          const m = body.isStatic ? body.density * body.shape.area : body.mass;
          // impulse expressed as velocity change; compare with toughness (m/s)
          if (J / m > body.toughness) this._queueFracture(body, arb.c0.x, arb.c0.y);
        }
      }
      this._processFractures(24);
    }
    if (this.allowSleep) this._updateSleep(h);
    st.post += now() - tp;
  }

  _preStep(arb, invH) {
    const a = arb.a, b = arb.b;
    const nx = arb.nx, ny = arb.ny, tx = ny, ty = -nx;
    const mA = a.invMass, mB = b.invMass, iA = a.invI, iB = b.invI;
    const beta = this.baumgarte * invH, slop = this.slop;
    const warm = this.warmStarting;
    let needsBias = false;
    for (let k = 0; k < arb.count; k++) {
      const c = k === 0 ? arb.c0 : arb.c1;
      const rax = c.x - a.x, ray = c.y - a.y, rbx = c.x - b.x, rby = c.y - b.y;
      c.rax = rax; c.ray = ray; c.rbx = rbx; c.rby = rby;
      const rnA = rax * ny - ray * nx, rnB = rbx * ny - rby * nx;
      const kn = mA + mB + iA * rnA * rnA + iB * rnB * rnB;
      c.mn = kn > 0 ? 1 / kn : 0;
      const rtA = rax * ty - ray * tx, rtB = rbx * ty - rby * tx;
      const kt = mA + mB + iA * rtA * rtA + iB * rtB * rtB;
      c.mt = kt > 0 ? 1 / kt : 0;
      // relative normal velocity for restitution
      const dvx = b.vx - b.w * rby - a.vx + a.w * ray;
      const dvy = b.vy + b.w * rbx - a.vy - a.w * rax;
      const vn = dvx * nx + dvy * ny;
      const sep = c.sep;
      // velocity target: speculative approach allowance (sep > 0) or restitution
      let bias = sep > 0 ? -sep * invH : 0;
      if (vn < -this.restitutionThreshold && arb.restitution > 0) {
        bias = Math.max(bias, -arb.restitution * vn);
      }
      c.bias = bias;
      // penetration recovery goes through pseudo velocities (split impulse): no energy gain
      c.pbias = sep < -slop ? beta * (-sep - slop) : 0;
      c.Pb = 0;
      if (c.pbias > 0) needsBias = true;
      if (!warm) { c.Pn = 0; c.Pt = 0; }
    }
    arb.needsBias = needsBias;
    arb.block = false;
    if (arb.count === 2) {
      const c1 = arb.c0, c2 = arb.c1;
      const rn1A = c1.rax * ny - c1.ray * nx, rn1B = c1.rbx * ny - c1.rby * nx;
      const rn2A = c2.rax * ny - c2.ray * nx, rn2B = c2.rbx * ny - c2.rby * nx;
      const k11 = mA + mB + iA * rn1A * rn1A + iB * rn1B * rn1B;
      const k22 = mA + mB + iA * rn2A * rn2A + iB * rn2B * rn2B;
      const k12 = mA + mB + iA * rn1A * rn2A + iB * rn1B * rn2B;
      const det = k11 * k22 - k12 * k12;
      // only when the system is well conditioned (points not nearly coincident)
      if (k11 * k11 < 1000 * det) {
        arb.block = true;
        arb.k11 = k11; arb.k12 = k12; arb.k22 = k22;
        const id = 1 / det;
        arb.i11 = k22 * id; arb.i12 = -k12 * id; arb.i22 = k11 * id;
      }
    }
  }

  /** Must run after every arbiter's preStep so restitution sees pre-warm-start velocities. */
  _warmStart(arb) {
    const a = arb.a, b = arb.b;
    const nx = arb.nx, ny = arb.ny, tx = ny, ty = -nx;
    const mA = a.invMass, mB = b.invMass, iA = a.invI, iB = b.invI;
    for (let k = 0; k < arb.count; k++) {
      const c = k === 0 ? arb.c0 : arb.c1;
      const Px = c.Pn * nx + c.Pt * tx, Py = c.Pn * ny + c.Pt * ty;
      a.vx -= Px * mA; a.vy -= Py * mA; a.w -= iA * (c.rax * Py - c.ray * Px);
      b.vx += Px * mB; b.vy += Py * mB; b.w += iB * (c.rbx * Py - c.rby * Px);
    }
  }

  _solveContact(arb) {
    const a = arb.a, b = arb.b;
    const nx = arb.nx, ny = arb.ny, tx = ny, ty = -nx;
    const mA = a.invMass, mB = b.invMass, iA = a.invI, iB = b.invI;
    const mu = arb.friction;
    // body state in registers; written back once
    let vax = a.vx, vay = a.vy, wa = a.w, vbx = b.vx, vby = b.vy, wb = b.w;
    const c1 = arb.c0;
    const r1ax = c1.rax, r1ay = c1.ray, r1bx = c1.rbx, r1by = c1.rby;

    if (arb.count === 1) {
      // friction
      let dvx = vbx - wb * r1by - vax + wa * r1ay;
      let dvy = vby + wb * r1bx - vay - wa * r1ax;
      let max = mu * c1.Pn, P0 = c1.Pt, P = P0 - c1.mt * (dvx * tx + dvy * ty);
      P = P > max ? max : P < -max ? -max : P;
      c1.Pt = P;
      let d = P - P0, Px = d * tx, Py = d * ty;
      vax -= Px * mA; vay -= Py * mA; wa -= iA * (r1ax * Py - r1ay * Px);
      vbx += Px * mB; vby += Py * mB; wb += iB * (r1bx * Py - r1by * Px);
      // normal
      dvx = vbx - wb * r1by - vax + wa * r1ay;
      dvy = vby + wb * r1bx - vay - wa * r1ax;
      P0 = c1.Pn; P = P0 + c1.mn * (c1.bias - (dvx * nx + dvy * ny));
      if (P < 0) P = 0;
      c1.Pn = P;
      d = P - P0; Px = d * nx; Py = d * ny;
      vax -= Px * mA; vay -= Py * mA; wa -= iA * (r1ax * Py - r1ay * Px);
      vbx += Px * mB; vby += Py * mB; wb += iB * (r1bx * Py - r1by * Px);
      a.vx = vax; a.vy = vay; a.w = wa; b.vx = vbx; b.vy = vby; b.w = wb;
      return;
    }

    const c2 = arb.c1;
    const r2ax = c2.rax, r2ay = c2.ray, r2bx = c2.rbx, r2by = c2.rby;
    // --- friction for both points (non-penetration last: it matters more)
    {
      let dvx = vbx - wb * r1by - vax + wa * r1ay;
      let dvy = vby + wb * r1bx - vay - wa * r1ax;
      let max = mu * c1.Pn, P0 = c1.Pt, P = P0 - c1.mt * (dvx * tx + dvy * ty);
      P = P > max ? max : P < -max ? -max : P;
      c1.Pt = P;
      let d = P - P0, Px = d * tx, Py = d * ty;
      vax -= Px * mA; vay -= Py * mA; wa -= iA * (r1ax * Py - r1ay * Px);
      vbx += Px * mB; vby += Py * mB; wb += iB * (r1bx * Py - r1by * Px);
      dvx = vbx - wb * r2by - vax + wa * r2ay;
      dvy = vby + wb * r2bx - vay - wa * r2ax;
      max = mu * c2.Pn; P0 = c2.Pt; P = P0 - c2.mt * (dvx * tx + dvy * ty);
      P = P > max ? max : P < -max ? -max : P;
      c2.Pt = P;
      d = P - P0; Px = d * tx; Py = d * ty;
      vax -= Px * mA; vay -= Py * mA; wa -= iA * (r2ax * Py - r2ay * Px);
      vbx += Px * mB; vby += Py * mB; wb += iB * (r2bx * Py - r2by * Px);
    }
    if (!arb.block) {
      let dvx = vbx - wb * r1by - vax + wa * r1ay;
      let dvy = vby + wb * r1bx - vay - wa * r1ax;
      let P0 = c1.Pn, P = P0 + c1.mn * (c1.bias - (dvx * nx + dvy * ny));
      if (P < 0) P = 0;
      c1.Pn = P;
      let d = P - P0, Px = d * nx, Py = d * ny;
      vax -= Px * mA; vay -= Py * mA; wa -= iA * (r1ax * Py - r1ay * Px);
      vbx += Px * mB; vby += Py * mB; wb += iB * (r1bx * Py - r1by * Px);
      dvx = vbx - wb * r2by - vax + wa * r2ay;
      dvy = vby + wb * r2bx - vay - wa * r2ax;
      P0 = c2.Pn; P = P0 + c2.mn * (c2.bias - (dvx * nx + dvy * ny));
      if (P < 0) P = 0;
      c2.Pn = P;
      d = P - P0; Px = d * nx; Py = d * ny;
      vax -= Px * mA; vay -= Py * mA; wa -= iA * (r2ax * Py - r2ay * Px);
      vbx += Px * mB; vby += Py * mB; wb += iB * (r2bx * Py - r2by * Px);
      a.vx = vax; a.vy = vay; a.w = wa; b.vx = vbx; b.vy = vby; b.w = wb;
      return;
    }
    // --- Block solver: both normal constraints simultaneously as a 2D LCP
    //     vn = K x + b',  x >= 0, vn >= 0, x·vn = 0  (enumerate the 4 cases)
    const ax1 = c1.Pn, ax2 = c2.Pn;
    const vn1 = (vbx - wb * r1by - vax + wa * r1ay) * nx + (vby + wb * r1bx - vay - wa * r1ax) * ny;
    const vn2 = (vbx - wb * r2by - vax + wa * r2ay) * nx + (vby + wb * r2bx - vay - wa * r2ax) * ny;
    const k11 = arb.k11, k12 = arb.k12, k22 = arb.k22;
    const b1 = vn1 - c1.bias - (k11 * ax1 + k12 * ax2);
    const b2 = vn2 - c2.bias - (k12 * ax1 + k22 * ax2);
    let x1 = -(arb.i11 * b1 + arb.i12 * b2);
    let x2 = -(arb.i12 * b1 + arb.i22 * b2);
    if (!(x1 >= 0 && x2 >= 0)) {
      x1 = -c1.mn * b1; x2 = 0; // only point 1 active
      if (!(x1 >= 0 && k12 * x1 + b2 >= 0)) {
        x1 = 0; x2 = -c2.mn * b2; // only point 2 active
        if (!(x2 >= 0 && k12 * x2 + b1 >= 0)) {
          x1 = 0; x2 = 0; // both separating
          if (!(b1 >= 0 && b2 >= 0)) { a.vx = vax; a.vy = vay; a.w = wa; b.vx = vbx; b.vy = vby; b.w = wb; return; }
        }
      }
    }
    const d1 = x1 - ax1, d2 = x2 - ax2;
    c1.Pn = x1; c2.Pn = x2;
    const P1x = d1 * nx, P1y = d1 * ny, P2x = d2 * nx, P2y = d2 * ny;
    vax -= (P1x + P2x) * mA; vay -= (P1y + P2y) * mA;
    wa -= iA * (r1ax * P1y - r1ay * P1x + r2ax * P2y - r2ay * P2x);
    vbx += (P1x + P2x) * mB; vby += (P1y + P2y) * mB;
    wb += iB * (r1bx * P1y - r1by * P1x + r2bx * P2y - r2by * P2x);
    a.vx = vax; a.vy = vay; a.w = wa; b.vx = vbx; b.vy = vby; b.w = wb;
  }

  /** Position-error correction on pseudo velocities (discarded after the step). */
  _solveContactBias(arb) {
    if (!arb.needsBias) return;
    const a = arb.a, b = arb.b;
    const nx = arb.nx, ny = arb.ny;
    const mA = a.invMass, mB = b.invMass, iA = a.invI, iB = b.invI;
    let vax = a.bvx, vay = a.bvy, wa = a.bw, vbx = b.bvx, vby = b.bvy, wb = b.bw;
    if (arb.block) {
      // same 2x2 LCP as the velocity block solver: symmetric correction, no spurious spin
      const c1 = arb.c0, c2 = arb.c1;
      const ax1 = c1.Pb, ax2 = c2.Pb;
      const vn1 = (vbx - wb * c1.rby - vax + wa * c1.ray) * nx + (vby + wb * c1.rbx - vay - wa * c1.rax) * ny;
      const vn2 = (vbx - wb * c2.rby - vax + wa * c2.ray) * nx + (vby + wb * c2.rbx - vay - wa * c2.rax) * ny;
      const k11 = arb.k11, k12 = arb.k12, k22 = arb.k22;
      const b1 = vn1 - c1.pbias - (k11 * ax1 + k12 * ax2);
      const b2 = vn2 - c2.pbias - (k12 * ax1 + k22 * ax2);
      let x1 = -(arb.i11 * b1 + arb.i12 * b2), x2 = -(arb.i12 * b1 + arb.i22 * b2);
      if (!(x1 >= 0 && x2 >= 0)) {
        x1 = -c1.mn * b1; x2 = 0;
        if (!(x1 >= 0 && k12 * x1 + b2 >= 0)) {
          x1 = 0; x2 = -c2.mn * b2;
          if (!(x2 >= 0 && k12 * x2 + b1 >= 0)) { x1 = 0; x2 = 0; if (!(b1 >= 0 && b2 >= 0)) return; }
        }
      }
      const d1 = x1 - ax1, d2 = x2 - ax2;
      c1.Pb = x1; c2.Pb = x2;
      const P1x = d1 * nx, P1y = d1 * ny, P2x = d2 * nx, P2y = d2 * ny;
      a.bvx = vax - (P1x + P2x) * mA; a.bvy = vay - (P1y + P2y) * mA;
      a.bw = wa - iA * (c1.rax * P1y - c1.ray * P1x + c2.rax * P2y - c2.ray * P2x);
      b.bvx = vbx + (P1x + P2x) * mB; b.bvy = vby + (P1y + P2y) * mB;
      b.bw = wb + iB * (c1.rbx * P1y - c1.rby * P1x + c2.rbx * P2y - c2.rby * P2x);
      return;
    }
    for (let k = 0; k < arb.count; k++) {
      const c = k === 0 ? arb.c0 : arb.c1;
      const rax = c.rax, ray = c.ray, rbx = c.rbx, rby = c.rby;
      const vn = (vbx - wb * rby - vax + wa * ray) * nx + (vby + wb * rbx - vay - wa * rax) * ny;
      const P0 = c.Pb;
      let P = P0 + c.mn * (c.pbias - vn);
      if (P < 0) P = 0;
      c.Pb = P;
      const d = P - P0, Px = d * nx, Py = d * ny;
      vax -= Px * mA; vay -= Py * mA; wa -= iA * (rax * Py - ray * Px);
      vbx += Px * mB; vby += Py * mB; wb += iB * (rbx * Py - rby * Px);
    }
    a.bvx = vax; a.bvy = vay; a.bw = wa; b.bvx = vbx; b.bvy = vby; b.bw = wb;
  }

  // ---- sleeping (island based) -------------------------------------------

  _updateSleep(h) {
    const bodies = this.bodies, n = bodies.length;
    if (this._uf.length < n) { this._uf = new Int32Array(n * 2); this._ufMin = new Float64Array(n * 2); }
    const uf = this._uf, mn = this._ufMin;
    // a body is "still" when the fastest point on it moves slower than the tolerance:
    // |v| + |ω|·extent  (angular term scaled by size, so big slow-rocking bodies don't sleep
    // while tiny pebbles with numerical spin can)
    const lt = this.linearSleepTolerance, at = this.angularSleepTolerance;
    for (let i = 0; i < n; i++) {
      const b = bodies[i];
      uf[i] = i;
      if (!b.awake) continue;
      const ext = b.shape ? b.shape.radius : 0;
      const w = b.w < 0 ? -b.w : b.w;
      const v = Math.sqrt(b.vx * b.vx + b.vy * b.vy) + w * ext;
      if (v > lt || w > at) b.sleepTime = 0;
      else b.sleepTime += h;
    }
    const find = (i) => { while (uf[i] !== i) { uf[i] = uf[uf[i]]; i = uf[i]; } return i; };
    const union = (i, j) => { i = find(i); j = find(j); if (i !== j) uf[i] = j; };
    const solve = this.solveList;
    for (let i = 0; i < solve.length; i++) {
      const arb = solve[i];
      if (arb.a.awake && arb.b.awake) union(arb.a.index, arb.b.index);
    }
    for (const j of this.joints) {
      if (j.b && j.a.awake && j.b.awake) union(j.a.index, j.b.index);
      if (j.type === 'mouse') j.a.sleepTime = 0;
    }
    for (let i = 0; i < n; i++) mn[i] = Infinity;
    for (let i = 0; i < n; i++) {
      const b = bodies[i];
      if (!b.awake) continue;
      const r = find(i);
      if (b.sleepTime < mn[r]) mn[r] = b.sleepTime;
    }
    let islands = null;
    for (let i = 0; i < n; i++) {
      const b = bodies[i];
      if (!b.awake) continue;
      const r = find(i);
      if (mn[r] < this.timeToSleep) continue;
      islands ??= new Map();
      let isl = islands.get(r);
      if (!isl) { isl = []; islands.set(r, isl); }
      isl.push(b);
    }
    if (islands) {
      for (const isl of islands.values()) {
        for (const b of isl) {
          b.awake = false; b.island = isl;
          b.vx = b.vy = b.w = 0;
          b.px = b.x; b.py = b.y; b.pa = b.angle;
        }
      }
    }
  }

  // ---- fracture -----------------------------------------------------------

  _queueFracture(body, x, y) {
    if (body.fracturePending || body.removed) return;
    body.fracturePending = true;
    this._fractureQueue.push({ body, x, y });
  }

  _processFractures(limit) {
    const q = this._fractureQueue;
    let done = 0;
    while (q.length && done < limit) {
      const { body, x, y } = q.shift();
      body.fracturePending = false;
      if (body.removed) continue;
      if (this.bodies.length >= this.maxBodies) { body.breakable = false; continue; }
      this.fracture(body, x, y);
      done++;
    }
    for (const f of q) f.body.fracturePending = false;
    q.length = 0;
  }

  /**
   * Voronoi fracture: seeds are scattered around the impact point inside the
   * body, each cell is the body clipped by the bisector half-planes. Cells are
   * convex, tile the original exactly, and conserve mass and momentum.
   */
  fracture(body, ix, iy, pieces) {
    const pts = body.worldPoints(12);
    const area = body.shape.area;
    const n = pieces ?? Math.max(2, Math.min(7, Math.round(2 + area * 6)));
    const rnd = this.random;
    // clamp impact point into the body
    let cx = 0, cy = 0;
    for (const p of pts) { cx += p.x; cy += p.y; }
    cx /= pts.length; cy /= pts.length;
    let px = ix, py = iy;
    for (let t = 0; t < 8 && !body.containsPoint(px, py); t++) { px = (px + cx) / 2; py = (py + cy) / 2; }
    if (!body.containsPoint(px, py)) { px = cx; py = cy; }
    const scale = Math.sqrt(area) * 0.6;
    const seeds = [];
    let guard = 0;
    while (seeds.length < n && guard++ < 200) {
      const r = scale * Math.sqrt(rnd()), a = rnd() * Math.PI * 2;
      const sx = px + Math.cos(a) * r, sy = py + Math.sin(a) * r;
      if (body.containsPoint(sx, sy)) seeds.push({ x: sx, y: sy });
    }
    if (seeds.length < 2) return [];
    const created = [];
    for (let i = 0; i < seeds.length; i++) {
      let poly = pts;
      for (let j = 0; j < seeds.length && poly.length >= 3; j++) {
        if (i === j) continue;
        const mx = (seeds[i].x + seeds[j].x) / 2, my = (seeds[i].y + seeds[j].y) / 2;
        const dx = seeds[j].x - seeds[i].x, dy = seeds[j].y - seeds[i].y;
        poly = clipPolygon(poly, dx, dy, dx * mx + dy * my);
      }
      if (poly.length < 3) continue;
      const shape = polygonShape(poly);
      if (!shape || shape.area < 1e-4) continue;
      const pb = new Body(shape, shape.cx, shape.cy, {
        density: body.density, friction: body.friction, restitution: body.restitution,
        isStatic: false, color: body.color, group: body.group, kind: 'debris',
        breakable: body.breakable && shape.area > 0.06, toughness: body.toughness * 1.25,
        linearDamping: body.linearDamping, angularDamping: body.angularDamping,
      });
      // rigid velocity field of the parent
      const rx = pb.x - body.x, ry = pb.y - body.y;
      pb.vx = body.vx - body.w * ry; pb.vy = body.vy + body.w * rx; pb.w = body.w;
      pb.px = pb.x; pb.py = pb.y; pb.pa = pb.angle;
      pb.age = 0;
      created.push(pb);
    }
    if (created.length < 2) return [];
    this.removeBody(body);
    for (const pb of created) this.addBody(pb);
    this.events.push({ type: 'fracture', x: px, y: py, color: body.color, n: created.length });
    return created;
  }

  // ---- diagnostics --------------------------------------------------------

  totalMomentum() {
    let px = 0, py = 0, L = 0;
    for (const b of this.bodies) {
      if (b.isStatic) continue;
      px += b.mass * b.vx; py += b.mass * b.vy;
      L += b.inertia * b.w + b.mass * (b.x * b.vy - b.y * b.vx);
    }
    return { px, py, L };
  }

  totalEnergy() {
    let e = 0;
    for (const b of this.bodies) if (!b.isStatic) e += b.kineticEnergy() - b.mass * (this.gravityX * b.x + this.gravityY * b.y);
    return e;
  }
}

/** Keep the part of a convex polygon where n·p <= d. */
export function clipPolygon(poly, nx, ny, d) {
  const out = [];
  const n = poly.length;
  for (let i = 0; i < n; i++) {
    const p = poly[i], q = poly[(i + 1) % n];
    const dp = nx * p.x + ny * p.y - d, dq = nx * q.x + ny * q.y - d;
    if (dp <= 0) out.push(p);
    if ((dp < 0 && dq > 0) || (dp > 0 && dq < 0)) {
      const t = dp / (dp - dq);
      out.push({ x: p.x + (q.x - p.x) * t, y: p.y + (q.y - p.y) * t });
    }
  }
  return out;
}
