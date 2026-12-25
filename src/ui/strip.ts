import type { Frame } from "../core/flight.ts";
import { massProps, VEHICLE } from "../core/vehicle.ts";
import { DEG, norm, qConj, qLog, qMul, qRot, sub, tiltOf, type Vec3 } from "../core/math.ts";

const C = { paper: "#e9ede4", grid: "#bccfc0", gridSoft: "#d3ddd2", ink: "#1d2a33", soft: "#52626a", blue: "#1f5fa8", red: "#c4392b", band: "rgba(31,95,168,.16)" };

type Get = (f: Frame) => number | null;
interface Series { get: Get; color: string; width?: number; dots?: boolean; dash?: boolean }
interface Channel {
  title: string;
  unit: string;
  digits: number;
  series: Series[];
  /** symmetric band about zero */
  band?: (f: Frame) => number;
  /** always include these values */
  include?: number[];
  symmetric?: boolean;
  /** the number shown at the top right; defaults to the first series */
  value?: Get;
}
export interface Tab { name: string; key: { label: string; color: string; kind: "line" | "dot" | "band" }[]; channels: Channel[] }

const speedDown: Get = (f) => -f.vel[2];
const attErr = (f: Frame): number => norm(qLog(qMul(qConj(f.eQ), f.q))) / DEG;
/** the GPS antenna rides well above the centre of mass; take that out to compare like with like */
const antenna = (f: Frame, i: number) => qRot(f.eQ, [0, 0, VEHICLE.gpsStation - massProps(f.prop).cg])[i];
const surf = (f: Frame) => f.deck.pos[2];

export const TABS: Tab[] = [
  {
    name: "True and estimated",
    key: [{ label: "True", color: C.ink, kind: "line" }, { label: "Kalman filter", color: C.blue, kind: "line" }, { label: "Raw sensor", color: C.red, kind: "dot" }],
    channels: [
      { title: "Height", unit: "m", digits: 0, series: [{ get: (f) => f.gps && f.gps[2] - surf(f) - antenna(f, 2), color: C.red, dots: true }, { get: (f) => f.pos[2] - surf(f), color: C.ink, width: 3 }, { get: (f) => f.ePos[2] - surf(f), color: C.blue, width: 1.4 }], value: (f) => f.alt },
      { title: "Falling at", unit: "m/s", digits: 1, series: [{ get: speedDown, color: C.ink, width: 3 }, { get: (f) => -f.eVel[2], color: C.blue, width: 1.4 }] },
      { title: "East of target", unit: "m", digits: 1, series: [{ get: (f) => f.gps && f.gps[0] - f.deck.pos[0] - antenna(f, 0), color: C.red, dots: true }, { get: (f) => f.pos[0] - f.deck.pos[0], color: C.ink, width: 3 }, { get: (f) => f.ePos[0] - f.deck.pos[0], color: C.blue, width: 1.4 }] },
      { title: "North of target", unit: "m", digits: 1, series: [{ get: (f) => f.gps && f.gps[1] - f.deck.pos[1] - antenna(f, 1), color: C.red, dots: true }, { get: (f) => f.pos[1] - f.deck.pos[1], color: C.ink, width: 3 }, { get: (f) => f.ePos[1] - f.deck.pos[1], color: C.blue, width: 1.4 }] },
      { title: "Lean from vertical", unit: "°", digits: 1, series: [{ get: (f) => tiltOf(f.q) / DEG, color: C.ink, width: 3 }, { get: (f) => tiltOf(f.eQ) / DEG, color: C.blue, width: 1.4 }], include: [0] },
    ],
  },
  {
    name: "Estimation error",
    key: [{ label: "Filter minus true", color: C.blue, kind: "line" }, { label: "What the filter expects, 3σ", color: C.band, kind: "band" }],
    channels: [
      { title: "East", unit: "m", digits: 2, symmetric: true, band: (f) => 3 * f.sPos[0], series: [{ get: (f) => f.ePos[0] - f.pos[0], color: C.blue }] },
      { title: "North", unit: "m", digits: 2, symmetric: true, band: (f) => 3 * f.sPos[1], series: [{ get: (f) => f.ePos[1] - f.pos[1], color: C.blue }] },
      { title: "Height", unit: "m", digits: 2, symmetric: true, band: (f) => 3 * f.sPos[2], series: [{ get: (f) => f.ePos[2] - f.pos[2], color: C.blue }] },
      { title: "Falling speed", unit: "m/s", digits: 3, symmetric: true, band: (f) => 3 * f.sVel[2], series: [{ get: (f) => f.eVel[2] - f.vel[2], color: C.blue }] },
      { title: "Attitude", unit: "°", digits: 3, include: [0], band: (f) => (3 * Math.hypot(...(f.sAtt as Vec3))) / DEG, series: [{ get: attErr, color: C.blue }] },
    ],
  },
  {
    name: "Engines and steering",
    key: [{ label: "Centre engine, or the total", color: C.ink, kind: "line" }, { label: "Outer pair, or second axis", color: C.blue, kind: "line" }],
    channels: [
      { title: "Throttle", unit: "%", digits: 0, include: [0, 100], series: [{ get: (f) => 100 * Math.max(f.level[1], f.level[2]), color: C.blue, width: 2 }, { get: (f) => 100 * f.level[0], color: C.ink, width: 2 }], value: (f) => 100 * Math.max(...f.level) },
      { title: "Gimbal", unit: "°", digits: 1, include: [-7, 7], series: [{ get: (f) => f.gimbal[f.level[0] > 0.03 ? 0 : 1][1] / DEG, color: C.blue }, { get: (f) => f.gimbal[f.level[0] > 0.03 ? 0 : 1][0] / DEG, color: C.ink }] },
      { title: "Grid fins", unit: "°", digits: 1, include: [-10, 10], series: [{ get: (f) => f.fins[1] / DEG, color: C.blue }, { get: (f) => f.fins[0] / DEG, color: C.ink }] },
      { title: "Air pressure on the base", unit: "kPa", digits: 1, include: [0], series: [{ get: (f) => f.qbar / 1000, color: C.ink, width: 2 }] },
      { title: "Felt acceleration", unit: "g", digits: 1, include: [0], series: [{ get: (f) => f.gload, color: C.ink, width: 2 }] },
    ],
  },
];

const nice = (span: number): number => {
  const p = 10 ** Math.floor(Math.log10(span));
  const k = span / p;
  return p * (k < 1.5 ? 0.5 : k < 3.5 ? 1 : k < 7 ? 2 : 5);
};
const fmt = (x: number, step: number): string => {
  const d = Math.max(0, -Math.floor(Math.log10(step) + 1e-9));
  return x.toLocaleString("en-US", { minimumFractionDigits: d, maximumFractionDigits: d });
};

/** Five pens over moving paper. Every chart shares one time axis and one cursor. */
export class Strip {
  tab = 0;
  window: number | null = 30;
  private root: HTMLElement;
  private cells: { el: HTMLElement; canvas: HTMLCanvasElement; val: HTMLElement; title: HTMLElement; lo: number; hi: number }[] = [];
  private hover: number | null = null;
  constructor(root: HTMLElement) {
    this.root = root;
    for (let i = 0; i < 5; i++) {
      const el = document.createElement("div");
      el.className = "chart";
      el.innerHTML = "<header><span></span><b></b></header><canvas></canvas>";
      root.append(el);
      const canvas = el.querySelector("canvas")!;
      this.cells.push({ el, canvas, val: el.querySelector("b")!, title: el.querySelector("span")!, lo: NaN, hi: NaN });
      canvas.addEventListener("pointermove", (e) => { this.hover = e.offsetX / canvas.clientWidth; });
      canvas.addEventListener("pointerleave", () => { this.hover = null; });
    }
  }
  setTab(i: number) { this.tab = i; for (const c of this.cells) c.lo = NaN; }

  draw(frames: readonly Frame[], now: number, end: number) {
    if (!this.root.clientWidth || frames.length < 2) return;
    const t1 = this.window === null ? Math.max(end, 10) : now;
    const t0 = this.window === null ? 0 : now - this.window;
    let a = lower(frames, t0) - 1, b = lower(frames, Math.min(now, t1));
    a = Math.max(0, a);
    b = Math.min(frames.length - 1, b);
    const stride = Math.max(1, Math.floor((b - a) / 420));
    const cursorT = this.hover === null ? now : Math.min(now, t0 + this.hover * (t1 - t0));
    const at = frames[Math.min(frames.length - 1, lower(frames, cursorT))];
    TABS[this.tab].channels.forEach((ch, i) => this.drawOne(this.cells[i], ch, frames, a, b, stride, t0, t1, at, this.hover === null ? null : cursorT));
  }

  private drawOne(cell: (typeof this.cells)[number], ch: Channel, fr: readonly Frame[], a: number, b: number, stride: number, t0: number, t1: number, at: Frame, cursor: number | null) {
    const { canvas } = cell;
    const dpr = Math.min(window.devicePixelRatio, 2);
    const W = canvas.clientWidth, H = canvas.clientHeight;
    if (canvas.width !== Math.round(W * dpr) || canvas.height !== Math.round(H * dpr)) { canvas.width = Math.round(W * dpr); canvas.height = Math.round(H * dpr); }
    const g = canvas.getContext("2d")!;
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    if (cell.title.textContent !== ch.title) cell.title.textContent = ch.title;
    let val = (ch.value ?? ch.series[ch.series.length - 1].get)(at) ?? 0;
    if (Math.abs(val) < 0.5 * 10 ** -ch.digits) val = 0; // no "-0"
    cell.val.textContent = `${val.toLocaleString("en-US", { minimumFractionDigits: ch.digits, maximumFractionDigits: ch.digits })} ${ch.unit}`;

    let lo = Infinity, hi = -Infinity;
    const grow = (x: number) => { if (x < lo) lo = x; if (x > hi) hi = x; };
    for (const x of ch.include ?? []) grow(x);
    for (let i = a; i <= b; i += stride) {
      for (const s of ch.series) { if (s.dots) continue; const x = s.get(fr[i]); if (x !== null) grow(x); }
      if (ch.band) { const s = ch.band(fr[i]); grow(s); if (ch.symmetric) grow(-s); }
    }
    if (ch.symmetric) { const m = Math.max(-lo, hi); lo = -m; hi = m; }
    const pad = Math.max((hi - lo) * 0.08, 1e-3);
    lo -= pad; hi += pad;
    // Ease the scale so the paper doesn't jump
    if (Number.isNaN(cell.lo)) { cell.lo = lo; cell.hi = hi; }
    const k = 0.18;
    cell.lo = lo < cell.lo ? lo : cell.lo + k * (lo - cell.lo);
    cell.hi = hi > cell.hi ? hi : cell.hi + k * (hi - cell.hi);
    lo = cell.lo; hi = cell.hi;

    const bottom = 15, top = 3;
    const X = (t: number) => ((t - t0) / (t1 - t0)) * W;
    const Y = (v: number) => top + (1 - (v - lo) / (hi - lo)) * (H - bottom - top);
    g.fillStyle = C.paper;
    g.fillRect(0, 0, W, H);

    // Paper grid moves with time
    const ts = t1 - t0 > 60 ? 20 : t1 - t0 > 20 ? 5 : 2;
    g.lineWidth = 1;
    g.font = "10px B612, sans-serif";
    g.textBaseline = "alphabetic";
    for (let t = Math.ceil(t0 / ts) * ts; t <= t1; t += ts) {
      if (t < 0) continue;
      const x = Math.round(X(t)) + 0.5;
      const major = Math.round(t / ts) % 2 === 0;
      g.strokeStyle = major ? C.grid : C.gridSoft;
      g.beginPath(); g.moveTo(x, top); g.lineTo(x, H - bottom); g.stroke();
      if (major && x > 12 && x < W - 14) { g.fillStyle = C.soft; g.textAlign = "center"; g.fillText(`${t}s`, x, H - 3); }
    }
    const ys = nice(hi - lo);
    for (let v = Math.ceil(lo / ys) * ys; v <= hi; v += ys) {
      const y = Math.round(Y(v)) + 0.5;
      g.strokeStyle = Math.abs(v) < ys * 1e-6 ? C.soft : C.gridSoft;
      g.beginPath(); g.moveTo(0, y); g.lineTo(W, y); g.stroke();
    }

    if (ch.band) {
      g.fillStyle = C.band;
      g.beginPath();
      for (let i = a; i <= b; i += stride) g.lineTo(X(fr[i].t), Y(ch.band(fr[i])));
      for (let i = b; i >= a; i -= stride) g.lineTo(X(fr[i].t), Y(ch.symmetric ? -ch.band(fr[i]) : 0));
      g.fill();
    }
    g.save();
    g.beginPath(); g.rect(0, 0, W, H - bottom); g.clip();
    for (const s of ch.series) {
      if (s.dots) {
        g.fillStyle = s.color;
        let last: unknown = null;
        for (let i = a; i <= b; i++) {
          const f = fr[i];
          if (f.gps === last || !f.gps) continue;
          last = f.gps;
          const y = s.get(f);
          if (y === null) continue;
          g.beginPath(); g.arc(X(f.t), Y(y), 1.7, 0, 7); g.fill();
        }
        continue;
      }
      g.strokeStyle = s.color;
      g.lineWidth = s.width ?? 1.8;
      g.lineJoin = "round";
      g.beginPath();
      let pen = false;
      for (let i = a; ; i = Math.min(b, i + stride)) {
        const y = s.get(fr[i]);
        if (y === null) pen = false;
        else if (pen) g.lineTo(X(fr[i].t), Y(y));
        else { g.moveTo(X(fr[i].t), Y(y)); pen = true; }
        if (i === b) break;
      }
      g.stroke();
    }
    g.restore();
    // Scale labels sit on small paper patches so pens can run under them
    g.textAlign = "left";
    for (let v = Math.ceil(lo / ys) * ys; v <= hi; v += ys) {
      const y = Y(v);
      if (y < 10 || y > H - bottom - 4) continue;
      const label = fmt(Math.abs(v) < ys * 1e-6 ? 0 : v, ys);
      g.fillStyle = "rgba(233,237,228,.82)";
      g.fillRect(0, y - 6, g.measureText(label).width + 3, 11);
      g.fillStyle = C.soft;
      g.fillText(label, 1, y + 3.5);
    }
    if (cursor !== null) {
      g.strokeStyle = C.ink; g.lineWidth = 1;
      const x = Math.round(X(cursor)) + 0.5;
      g.beginPath(); g.moveTo(x, top); g.lineTo(x, H - bottom); g.stroke();
    }
  }
}

/** First index whose time is at or after t. */
export const lower = (fr: readonly Frame[], t: number): number => {
  let a = 0, b = fr.length;
  while (a < b) { const m = (a + b) >> 1; if (fr[m].t < t) a = m + 1; else b = m; }
  return a;
};
export const posError = (f: Frame): number => norm(sub(f.ePos, f.pos));
