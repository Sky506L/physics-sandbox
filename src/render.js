// Canvas2D renderer. Draws directly in world space via the canvas transform and
// batches all bodies of one colour into a single path to minimise state changes.
import { CIRCLE } from './engine.js';

export class Camera {
  constructor() { this.x = 0; this.y = 6; this.zoom = 30; this.offX = 0; }
  // offX shifts the optical centre so the world is centred in the area not covered by panels
  toWorld(sx, sy, w, h) { return { x: (sx - w / 2 - this.offX) / this.zoom + this.x, y: -(sy - h / 2) / this.zoom + this.y }; }
  toScreen(x, y, w, h) { return { x: (x - this.x) * this.zoom + w / 2 + this.offX, y: -(y - this.y) * this.zoom + h / 2 }; }
}

function shade(hex, f) {
  if (!hex || hex[0] !== '#') return 'rgba(0,0,0,0.4)';
  const n = parseInt(hex.slice(1), 16);
  const r = Math.round(((n >> 16) & 255) * f), g = Math.round(((n >> 8) & 255) * f), b = Math.round((n & 255) * f);
  return `rgb(${Math.min(255, r)},${Math.min(255, g)},${Math.min(255, b)})`;
}

export class Renderer {
  constructor(canvas) {
    this.canvas = canvas;
    this.ctx = canvas.getContext('2d', { alpha: false });
    this.cam = new Camera();
    this.dpr = 1;
    this.w = 0; this.h = 0;
    this.particles = [];
    this.opts = { grid: true, contacts: false, aabbs: false, velocities: false, sleep: true, joints: true, com: false };
    this._buckets = new Map();
    this._shadeCache = new Map();
  }

  resize() {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const w = this.canvas.clientWidth, h = this.canvas.clientHeight;
    if (w !== this.w || h !== this.h || dpr !== this.dpr) {
      this.w = w; this.h = h; this.dpr = dpr;
      this.canvas.width = Math.round(w * dpr);
      this.canvas.height = Math.round(h * dpr);
    }
  }

  stroke(hex) {
    let s = this._shadeCache.get(hex);
    if (!s) { s = shade(hex, 0.62); this._shadeCache.set(hex, s); }
    return s;
  }

  spawnBurst(x, y, color, n = 14, speed = 4) {
    for (let i = 0; i < n && this.particles.length < 600; i++) {
      const a = Math.random() * Math.PI * 2, v = speed * (0.3 + Math.random());
      this.particles.push({ x, y, vx: Math.cos(a) * v, vy: Math.sin(a) * v + 1.5, life: 0.5 + Math.random() * 0.6, t: 0, color: color || '#cbd5e1', s: 0.03 + Math.random() * 0.06 });
    }
  }

  spawnRing(x, y, r) { this.particles.push({ ring: true, x, y, r, t: 0, life: 0.35 }); }

  _worldTransform() {
    const { ctx, cam, dpr, w, h } = this;
    const z = cam.zoom * dpr;
    ctx.setTransform(z, 0, 0, -z, (w / 2 + cam.offX - cam.x * cam.zoom) * dpr, (h / 2 + cam.y * cam.zoom) * dpr);
  }

  drawGrid() {
    const { ctx, cam, w, h } = this;
    const z = cam.zoom;
    const x0 = cam.x - (w / 2 + cam.offX) / z, x1 = cam.x + (w / 2 - cam.offX) / z, y0 = cam.y - h / 2 / z, y1 = cam.y + h / 2 / z;
    let step = 1;
    while (step * z < 18) step *= 5;
    const lw = 1 / z;
    ctx.lineWidth = lw;
    for (const [s, col] of [[step, 'rgba(148,163,184,0.06)'], [step * 5, 'rgba(148,163,184,0.11)']]) {
      ctx.beginPath();
      for (let x = Math.floor(x0 / s) * s; x <= x1; x += s) { ctx.moveTo(x, y0); ctx.lineTo(x, y1); }
      for (let y = Math.floor(y0 / s) * s; y <= y1; y += s) { ctx.moveTo(x0, y); ctx.lineTo(x1, y); }
      ctx.strokeStyle = col;
      ctx.stroke();
    }
    // axes
    ctx.beginPath(); ctx.moveTo(x0, 0); ctx.lineTo(x1, 0); ctx.moveTo(0, y0); ctx.lineTo(0, y1);
    ctx.strokeStyle = 'rgba(148,163,184,0.16)'; ctx.stroke();
  }

  /** Appends a body's outline to the current path using interpolated pose. */
  _pathBody(b, alpha) {
    const ctx = this.ctx;
    let x = b.x, y = b.y, a = b.angle;
    if (alpha < 1 && b.awake) {
      x = b.px + (b.x - b.px) * alpha; y = b.py + (b.y - b.py) * alpha; a = b.pa + (b.angle - b.pa) * alpha;
    }
    const sh = b.shape;
    if (sh.type === CIRCLE) {
      ctx.moveTo(x + sh.radius, y);
      ctx.arc(x, y, sh.radius, 0, Math.PI * 2);
      return;
    }
    const c = Math.cos(a), s = Math.sin(a), vx = sh.vx, vy = sh.vy;
    ctx.moveTo(x + c * vx[0] - s * vy[0], y + s * vx[0] + c * vy[0]);
    for (let i = 1; i < sh.count; i++) ctx.lineTo(x + c * vx[i] - s * vy[i], y + s * vx[i] + c * vy[i]);
    ctx.closePath();
  }

  _pose(b, alpha) {
    if (alpha < 1 && b.awake) return [b.px + (b.x - b.px) * alpha, b.py + (b.y - b.py) * alpha, b.pa + (b.angle - b.pa) * alpha];
    return [b.x, b.y, b.angle];
  }

  render(world, alpha, ui) {
    this.resize();
    const { ctx, cam } = this;
    const z = cam.zoom;
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    // background
    const g = ctx.createLinearGradient(0, 0, 0, this.canvas.height);
    g.addColorStop(0, '#0e1320'); g.addColorStop(1, '#0a0d16');
    ctx.fillStyle = g;
    ctx.fillRect(0, 0, this.canvas.width, this.canvas.height);
    this._worldTransform();
    if (this.opts.grid) this.drawGrid();

    // cull & bucket
    const vx0 = cam.x - (this.w / 2 + cam.offX) / z - 1, vx1 = cam.x + (this.w / 2 - cam.offX) / z + 1;
    const vy0 = cam.y - this.h / 2 / z - 1, vy1 = cam.y + this.h / 2 / z + 1;
    const buckets = this._buckets;
    for (const arr of buckets.values()) arr.length = 0;
    const sleepers = [];
    const ropes = [];
    let drawn = 0;
    for (const b of world.bodies) {
      if (!b.shape || b.maxX < vx0 || b.minX > vx1 || b.maxY < vy0 || b.minY > vy1) continue;
      if (b.kind === 'rope') { ropes.push(b); continue; }
      const col = b.color || '#94a3b8';
      let arr = buckets.get(col);
      if (!arr) { arr = []; buckets.set(col, arr); }
      arr.push(b);
      if (!b.awake && !b.isStatic) sleepers.push(b);
      drawn++;
    }
    this.drawn = drawn;

    // rope chains under bodies
    if (this.opts.joints) this._drawRopes(world, alpha);

    // fills + outlines
    ctx.lineJoin = 'round';
    ctx.lineWidth = 1.4 / z;
    for (const [col, arr] of buckets) {
      if (!arr.length) continue;
      ctx.beginPath();
      for (let i = 0; i < arr.length; i++) this._pathBody(arr[i], alpha);
      ctx.fillStyle = col;
      ctx.fill();
      ctx.strokeStyle = this.stroke(col);
      ctx.stroke();
    }
    // breakable bodies get a subtle crack hint; circles a radius line to show spin
    ctx.beginPath();
    for (const arr of buckets.values()) {
      for (const b of arr) {
        const [x, y, a] = this._pose(b, alpha);
        if (b.shape.type === CIRCLE) {
          const r = b.shape.radius;
          ctx.moveTo(x, y); ctx.lineTo(x + Math.cos(a) * r, y + Math.sin(a) * r);
        } else if (b.breakable && b.shape.radius > 0.25) {
          const r = b.shape.radius * 0.45, c = Math.cos(a), s = Math.sin(a);
          ctx.moveTo(x - c * r * 0.7, y - s * r * 0.7);
          ctx.lineTo(x + (-s) * r * 0.25, y + c * r * 0.25);
          ctx.lineTo(x + c * r * 0.6 + s * r * 0.2, y + s * r * 0.6 - c * r * 0.2);
        }
      }
    }
    ctx.strokeStyle = 'rgba(10,14,24,0.45)';
    ctx.lineWidth = 1.2 / z;
    ctx.stroke();

    if (this.opts.sleep && sleepers.length) {
      ctx.beginPath();
      for (const b of sleepers) this._pathBody(b, 1);
      ctx.fillStyle = 'rgba(12,16,28,0.38)';
      ctx.fill();
    }

    if (this.opts.joints) this._drawJoints(world, alpha, ui);
    if (this.opts.aabbs) this._drawAABBs(world);
    if (this.opts.contacts) this._drawContacts(world);
    if (this.opts.velocities) this._drawVelocities(world, alpha);
    if (this.opts.com) this._drawCOM(world, alpha);

    // hover / selection highlight
    if (ui.hover && !ui.hover.removed && ui.hover !== ui.selected) this._highlight(ui.hover, alpha, 'rgba(124,156,255,0.55)', 2);
    if (ui.selected && ui.selected.shape && !ui.selected.removed) this._highlight(ui.selected, alpha, '#8ea9ff', 3);
    if (ui.selectedJoint && !ui.selectedJoint.removed) this._highlightJoint(ui.selectedJoint);

    this._drawParticles(ui.dt || 1 / 60);
    if (ui.drawOverlay) ui.drawOverlay(ctx, z);
  }

  _highlight(b, alpha, color, px) {
    const ctx = this.ctx;
    ctx.beginPath();
    this._pathBody(b, alpha);
    ctx.lineWidth = px / this.cam.zoom;
    ctx.strokeStyle = color;
    ctx.shadowColor = color; ctx.shadowBlur = 12 * this.dpr;
    ctx.stroke();
    ctx.shadowBlur = 0;
  }

  _highlightJoint(j) {
    const ctx = this.ctx, z = this.cam.zoom;
    const [ax, ay, bx, by] = j.anchors();
    ctx.beginPath();
    ctx.moveTo(ax, ay); ctx.lineTo(bx, by);
    ctx.arc(ax, ay, 6 / z, 0, Math.PI * 2);
    ctx.moveTo(bx + 6 / z, by); ctx.arc(bx, by, 6 / z, 0, Math.PI * 2);
    ctx.strokeStyle = '#8ea9ff'; ctx.lineWidth = 3 / z;
    ctx.stroke();
  }

  _drawRopes(world, alpha) {
    const ctx = this.ctx, z = this.cam.zoom;
    const byColor = new Map();
    for (const j of world.joints) {
      if (j.kind !== 'rope') continue;
      const col = j.color || '#d6b38a';
      let arr = byColor.get(col);
      if (!arr) { arr = []; byColor.set(col, arr); }
      arr.push(j);
    }
    ctx.lineCap = 'round';
    for (const [col, arr] of byColor) {
      ctx.beginPath();
      let w = 0.14;
      for (const j of arr) {
        const pa = this._anchorPos(j.a, j.lax, j.lay, alpha), pb = this._anchorPos(j.b, j.lbx, j.lby, alpha);
        ctx.moveTo(pa[0], pa[1]); ctx.lineTo(pb[0], pb[1]);
        const r = (j.a.kind === 'rope' ? j.a : j.b).shape?.radius;
        if (r) w = r * 2;
      }
      ctx.lineWidth = Math.max(w, 2 / z);
      ctx.strokeStyle = this.stroke(col);
      ctx.stroke();
      ctx.lineWidth = Math.max(w * 0.55, 1 / z);
      ctx.strokeStyle = col;
      ctx.stroke();
    }
    ctx.lineCap = 'butt';
  }

  _anchorPos(b, lx, ly, alpha) {
    const [x, y, a] = this._pose(b, alpha);
    const c = Math.cos(a), s = Math.sin(a);
    return [x + c * lx - s * ly, y + s * lx + c * ly];
  }

  _drawJoints(world, alpha) {
    const ctx = this.ctx, z = this.cam.zoom;
    const rods = [], springs = [], pins = [], welds = [], mice = [];
    for (const j of world.joints) {
      if (j.kind === 'rope' || j.kind === 'tether') continue;
      if (j.type === 'distance') (j.mode === 'spring' ? springs : rods).push(j);
      else if (j.type === 'weld') welds.push(j);
      else if (j.type === 'revolute') pins.push(j);
      else if (j.type === 'mouse') mice.push(j);
    }
    // rods / slack ropes
    if (rods.length) {
      ctx.beginPath();
      for (const j of rods) {
        const a = this._anchorPos(j.a, j.lax, j.lay, alpha), b = this._anchorPos(j.b, j.lbx, j.lby, alpha);
        ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]);
      }
      ctx.lineWidth = 2.2 / z; ctx.strokeStyle = 'rgba(203,213,225,0.75)'; ctx.stroke();
      ctx.beginPath();
      for (const j of rods) {
        const a = this._anchorPos(j.a, j.lax, j.lay, alpha);
        ctx.moveTo(a[0] + 3 / z, a[1]); ctx.arc(a[0], a[1], 3 / z, 0, Math.PI * 2);
      }
      ctx.fillStyle = '#e2e8f0'; ctx.fill();
    }
    // springs: zig-zag coloured by strain
    for (const j of springs) {
      const a = this._anchorPos(j.a, j.lax, j.lay, alpha), b = this._anchorPos(j.b, j.lbx, j.lby, alpha);
      const dx = b[0] - a[0], dy = b[1] - a[1], len = Math.hypot(dx, dy) || 1e-6;
      const ux = dx / len, uy = dy / len, nx = -uy, ny = ux;
      const coils = Math.max(4, Math.min(16, Math.round(j.length * 4)));
      const amp = Math.min(0.22, 0.08 + j.length * 0.03) * Math.max(0.35, Math.min(1.4, j.length / len));
      const strain = (len - j.length) / Math.max(j.length, 0.1);
      const hue = strain > 0 ? Math.max(0, 45 - strain * 120) : Math.min(200, 45 - strain * 400);
      ctx.beginPath();
      ctx.moveTo(a[0], a[1]);
      const lead = Math.min(0.15, len * 0.15);
      ctx.lineTo(a[0] + ux * lead, a[1] + uy * lead);
      for (let i = 0; i < coils; i++) {
        const t = lead + (len - 2 * lead) * ((i + 0.5) / coils);
        const sgn = i % 2 ? -1 : 1;
        ctx.lineTo(a[0] + ux * t + nx * amp * sgn, a[1] + uy * t + ny * amp * sgn);
      }
      ctx.lineTo(b[0] - ux * lead, b[1] - uy * lead);
      ctx.lineTo(b[0], b[1]);
      ctx.lineWidth = 2 / z;
      ctx.strokeStyle = `hsl(${hue},90%,62%)`;
      ctx.stroke();
    }
    // pins
    if (pins.length) {
      ctx.beginPath();
      for (const j of pins) {
        const a = this._anchorPos(j.b, j.lbx, j.lby, alpha);
        ctx.moveTo(a[0] + 5 / z, a[1]); ctx.arc(a[0], a[1], 5 / z, 0, Math.PI * 2);
      }
      ctx.fillStyle = '#0f172a'; ctx.fill();
      ctx.lineWidth = 2 / z; ctx.strokeStyle = '#facc15'; ctx.stroke();
      for (const j of pins) {
        if (!j.enableMotor) continue;
        const a = this._anchorPos(j.b, j.lbx, j.lby, alpha);
        const [, , ang] = this._pose(j.b, alpha);
        ctx.beginPath();
        ctx.arc(a[0], a[1], 9 / z, ang, ang + 4.2, j.motorSpeed < 0);
        ctx.strokeStyle = 'rgba(250,204,21,0.7)'; ctx.stroke();
      }
    }
    // welds: small rivets
    if (welds.length && z > 14) {
      ctx.beginPath();
      const r = 2.2 / z;
      for (const j of welds) {
        const a = this._anchorPos(j.b, j.lbx, j.lby, alpha);
        ctx.rect(a[0] - r, a[1] - r, 2 * r, 2 * r);
      }
      ctx.fillStyle = 'rgba(226,232,240,0.55)'; ctx.fill();
    }
    // mouse
    for (const j of mice) {
      const [ax, ay, bx, by] = j.anchors();
      ctx.beginPath(); ctx.setLineDash([6 / z, 4 / z]);
      ctx.moveTo(ax, ay); ctx.lineTo(bx, by);
      ctx.strokeStyle = 'rgba(142,169,255,0.9)'; ctx.lineWidth = 1.6 / z; ctx.stroke();
      ctx.setLineDash([]);
      ctx.beginPath(); ctx.arc(bx, by, 4 / z, 0, Math.PI * 2); ctx.fillStyle = '#8ea9ff'; ctx.fill();
    }
  }

  _drawAABBs(world) {
    const ctx = this.ctx;
    ctx.beginPath();
    for (const b of world.bodies) if (b.shape) ctx.rect(b.minX, b.minY, b.maxX - b.minX, b.maxY - b.minY);
    ctx.lineWidth = 1 / this.cam.zoom; ctx.strokeStyle = 'rgba(52,211,153,0.45)'; ctx.stroke();
  }

  _drawContacts(world) {
    const ctx = this.ctx, z = this.cam.zoom;
    ctx.beginPath();
    const r = 2.5 / z;
    const nl = [];
    for (const arb of world.arbList) {
      for (let k = 0; k < arb.count; k++) {
        const c = k ? arb.c1 : arb.c0;
        ctx.rect(c.x - r, c.y - r, 2 * r, 2 * r);
        nl.push(c.x, c.y, arb.nx, arb.ny, c.Pn);
      }
    }
    ctx.fillStyle = '#f43f5e'; ctx.fill();
    ctx.beginPath();
    for (let i = 0; i < nl.length; i += 5) {
      const L = Math.min(0.6, 0.12 + nl[i + 4] * 0.5);
      ctx.moveTo(nl[i], nl[i + 1]); ctx.lineTo(nl[i] + nl[i + 2] * L, nl[i + 1] + nl[i + 3] * L);
    }
    ctx.lineWidth = 1.2 / z; ctx.strokeStyle = 'rgba(251,113,133,0.8)'; ctx.stroke();
  }

  _drawVelocities(world, alpha) {
    const ctx = this.ctx;
    ctx.beginPath();
    for (const b of world.bodies) {
      if (!b.awake || !b.shape) continue;
      const [x, y] = this._pose(b, alpha);
      ctx.moveTo(x, y); ctx.lineTo(x + b.vx * 0.1, y + b.vy * 0.1);
    }
    ctx.lineWidth = 1.5 / this.cam.zoom; ctx.strokeStyle = 'rgba(56,189,248,0.85)'; ctx.stroke();
  }

  _drawCOM(world, alpha) {
    const ctx = this.ctx, r = 3 / this.cam.zoom;
    ctx.beginPath();
    for (const b of world.bodies) {
      if (!b.shape || b.isStatic) continue;
      const [x, y] = this._pose(b, alpha);
      ctx.moveTo(x - r, y); ctx.lineTo(x + r, y); ctx.moveTo(x, y - r); ctx.lineTo(x, y + r);
    }
    ctx.lineWidth = 1.2 / this.cam.zoom; ctx.strokeStyle = '#fde047'; ctx.stroke();
  }

  _drawParticles(dt) {
    const ctx = this.ctx, z = this.cam.zoom;
    const ps = this.particles;
    let w = 0;
    for (let i = 0; i < ps.length; i++) {
      const p = ps[i];
      p.t += dt;
      if (p.t >= p.life) continue;
      ps[w++] = p;
      const f = 1 - p.t / p.life;
      if (p.ring) {
        ctx.beginPath();
        ctx.arc(p.x, p.y, p.r * (0.3 + 0.9 * (1 - f)), 0, Math.PI * 2);
        ctx.lineWidth = 4 * f / z;
        ctx.strokeStyle = `rgba(253,186,116,${0.8 * f})`;
        ctx.stroke();
        continue;
      }
      p.vy -= 9.81 * dt; p.x += p.vx * dt; p.y += p.vy * dt;
      ctx.globalAlpha = f;
      ctx.fillStyle = p.color;
      ctx.fillRect(p.x - p.s, p.y - p.s, p.s * 2, p.s * 2);
    }
    ps.length = w;
    ctx.globalAlpha = 1;
  }
}
