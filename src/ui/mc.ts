import { DEFAULT_MC, summarize, wilson, type McConfig, type McRow } from "../core/montecarlo.ts";
import type { FailureKind } from "../core/flight.ts";

const C = { paper: "#e9ede4", deep: "#dbe2d6", grid: "#bccfc0", ink: "#1d2a33", soft: "#52626a", blue: "#1f5fa8", red: "#c4392b" };

export interface McFile { config: McConfig; seeds: [number, number]; generated: string; rows: McRow[] }
export interface McEntry { file: string; label: string; site: "pad" | "ship"; failure: FailureKind | null; alt: number | null; n: number; landed: number }

const canvas2d = (c: HTMLCanvasElement) => {
  const d = Math.min(devicePixelRatio, 2);
  const W = c.clientWidth, H = c.clientHeight;
  c.width = Math.round(W * d); c.height = Math.round(H * d);
  const g = c.getContext("2d")!;
  g.setTransform(d, 0, 0, d, 0, 0);
  g.fillStyle = C.paper; g.fillRect(0, 0, W, H);
  g.font = "11px B612, sans-serif";
  return { g, W, H };
};
const pct = (x: number, d = 1) => `${(100 * x).toFixed(d)}%`;
export const rateText = (k: number, n: number): string => { const [a, b] = wilson(k, n); return `${pct(k / n)} (95% range ${pct(a, 0)} to ${pct(b, 0)})`; };

/** Hundreds of random flights: where they came down, how hard, and what went wrong. */
export class MonteCarlo {
  rows: McRow[] = [];
  cfg: McConfig = { ...DEFAULT_MC };
  source = "";
  running = false;
  onReplay: (cfg: McConfig, seed: number) => void = () => {};
  onChange: () => void = () => {};
  private root: HTMLElement;
  private workers: Worker[] = [];
  private next = 1;
  private stopAt = 0;
  private job = 0;
  private hits: { x: number; y: number; row: McRow }[] = [];
  private picked: McRow | null = null;
  private catalogue: McEntry[] = [];

  constructor(root: HTMLElement) {
    this.root = root;
    root.innerHTML = `<div id="mcplan"><canvas role="img" aria-label="Landing footprint"></canvas><div id="mctip" hidden></div></div>
      <div id="mcside"><h1></h1><p></p><div id="mcbody"></div></div>`;
    const c = root.querySelector<HTMLCanvasElement>("#mcplan canvas")!;
    const tip = root.querySelector<HTMLElement>("#mctip")!;
    c.addEventListener("pointermove", (e) => {
      const r = this.nearest(e.offsetX, e.offsetY);
      this.picked = r;
      tip.hidden = !r;
      if (r) {
        tip.textContent = `Flight ${r.seed}. ${r.text}. Surface wind ${r.wind.toFixed(0)} m/s. Click to watch it.`;
        tip.style.left = `${Math.min(e.offsetX + 14, c.clientWidth - 260)}px`;
        tip.style.top = `${e.offsetY + 14}px`;
      }
      c.style.cursor = r ? "pointer" : "crosshair";
    });
    c.addEventListener("pointerleave", () => { tip.hidden = true; });
    c.addEventListener("click", () => { if (this.picked) this.onReplay(this.cfg, this.picked.seed); });
  }
  private nearest(x: number, y: number): McRow | null {
    let best: McRow | null = null, d = 12;
    for (const h of this.hits) { const k = Math.hypot(h.x - x, h.y - y); if (k < d) { d = k; best = h.row; } }
    return best;
  }

  async load(entry?: McEntry) {
    try {
      if (!this.catalogue.length) this.catalogue = await (await fetch("mc/index.json")).json();
      const e = entry ?? this.catalogue[0];
      if (!e) return;
      const f: McFile = await (await fetch(`mc/${e.file}`)).json();
      this.stop();
      this.rows = f.rows; this.cfg = f.config;
      this.source = `Flown ahead of time on ${f.generated}, flights ${f.seeds[0]} to ${f.seeds[1]}`;
      this.next = f.seeds[1] + 1;
    } catch { this.source = ""; }
    this.draw();
    this.onChange();
  }

  start(cfg: McConfig, n: number, workers: number) {
    this.stop();
    this.cfg = cfg; this.rows = []; this.next = 1; this.stopAt = n; this.running = true;
    this.source = "Flying now in this browser";
    const id = ++this.job;
    const t0 = performance.now();
    for (let i = 0; i < workers; i++) {
      const w = new Worker(new URL("../mc.worker.ts", import.meta.url), { type: "module" });
      this.workers.push(w);
      const feed = () => { if (this.next <= this.stopAt) w.postMessage({ cfg, seed: this.next++, id }); };
      w.onmessage = (e: MessageEvent<{ id: number; row: McRow }>) => {
        if (e.data.id !== this.job) return;
        this.rows.push(e.data.row);
        if (this.rows.length >= this.stopAt) { this.stop(); this.source = `Flown in this browser in ${((performance.now() - t0) / 1000).toFixed(0)} s`; }
        else feed();
        this.draw(); this.onChange();
      };
      feed();
    }
    this.draw(); this.onChange();
  }
  stop() {
    this.workers.forEach((w) => w.terminate());
    this.workers = [];
    if (this.running) this.source = `Stopped after ${this.rows.length} flights`;
    this.running = false;
    this.job++;
  }

  draw() {
    if (this.root.hidden) return;
    const s = summarize(this.rows);
    const q = (k: string) => this.root.querySelector<HTMLElement>(k)!;
    const place = this.cfg.site === "ship" ? "drone ship" : "pad";
    q("#mcside h1").textContent = s.n ? `${s.landed} of ${s.n} landed` : "No flights yet";
    q("#mcside > p").textContent = s.n
      ? `${rateText(s.landed, s.n)} on the ${place}, with surface wind up to ${this.cfg.maxSurfaceWind} m/s${this.cfg.failure ? ` and ${FAIL[this.cfg.failure.kind]} at ${this.cfg.failure.alt.toLocaleString("en-US")} m` : ""}. ${this.source}.`
      : "Each flight draws its own weather, vehicle, sensor errors and starting point.";
    this.drawPlan(q("#mcplan canvas") as HTMLCanvasElement, s);
    const body = q("#mcbody");
    if (!body.firstChild) body.innerHTML = `<h2>Touchdown speed, m/s</h2><canvas id="h1"></canvas><h2>Distance from centre, m</h2><canvas id="h2"></canvas><h2>How flights ended</h2><table id="ends"></table><div id="cases"></div>`;
    const ok = this.rows.filter((r) => r.success);
    hist(q("#h1") as HTMLCanvasElement, ok.map((r) => -r.vz), 0, 8, 32, 7, "legs give way about here");
    hist(q("#h2") as HTMLCanvasElement, ok.map((r) => Math.hypot(r.x, r.y)), 0, 30, 30, s.r95, "95% inside");
    q("#ends").innerHTML = Object.entries(s.causes).sort((a, b) => b[1] - a[1])
      .map(([k, n]) => `<tr><td>${ENDS[k] ?? k}</td><td>${n}</td><td>${pct(n / s.n)}</td></tr>`).join("");
    const cases = q("#cases");
    if (this.catalogue.length > 1 && !cases.firstChild) {
      cases.innerHTML = `<h2>With something broken</h2><table><thead><tr><th>Case</th><th>Flights</th><th>Landed</th><th></th></tr></thead><tbody>${this.catalogue.map((e, i) => {
        const [a, b] = wilson(e.landed, e.n);
        return `<tr><td><button class="link" data-i="${i}">${e.label}</button></td><td>${e.n}</td><td>${pct(e.landed / e.n, 0)}</td><td class="meter"><div class="bar"><b style="width:${pct(e.landed / e.n)}"></b><i style="left:${pct(a)};width:${pct(b - a)}"></i></div></td></tr>`;
      }).join("")}</tbody></table><p>The thin line on each bar is the 95% range.</p>`;
      cases.querySelectorAll<HTMLButtonElement>("button").forEach((b) => { b.onclick = () => void this.load(this.catalogue[+b.dataset.i!]); });
    }
  }

  private drawPlan(c: HTMLCanvasElement, s: ReturnType<typeof summarize>) {
    const { g, W, H } = canvas2d(c);
    if (!W) return;
    const ship = this.cfg.site === "ship";
    // Show the whole pad; flights beyond the frame are marked on its edge
    const R = ship ? 54 : 52;
    const k = Math.min(W / 2, H / 2) / R - 0.2;
    const X = (x: number) => W / 2 + x * k, Y = (y: number) => H / 2 - y * k;
    g.strokeStyle = C.grid; g.lineWidth = 1; g.fillStyle = C.soft; g.textAlign = "center";
    for (let m = -200; m <= 200; m += 10) {
      g.globalAlpha = m % 50 ? 0.45 : 1;
      g.beginPath(); g.moveTo(X(m), 0); g.lineTo(X(m), H); g.moveTo(0, Y(m)); g.lineTo(W, Y(m)); g.stroke();
    }
    g.globalAlpha = 1;
    g.strokeStyle = C.ink; g.lineWidth = 1.5; g.fillStyle = "rgba(29,42,51,.05)";
    g.beginPath();
    if (ship) g.rect(X(-45), Y(26), 90 * k, 52 * k); else g.arc(X(0), Y(0), 43 * k, 0, 7);
    g.fill(); g.stroke();
    g.lineWidth = 1;
    for (const r of ship ? [9, 22] : [14, 36]) { g.globalAlpha = 0.45; g.beginPath(); g.arc(X(0), Y(0), r * k, 0, 7); g.stroke(); }
    g.globalAlpha = 1;
    if (s.ellipse) {
      const e = s.ellipse;
      g.save(); g.translate(X(e.cx), Y(e.cy)); g.rotate(-e.angle);
      g.fillStyle = "rgba(31,95,168,.13)"; g.strokeStyle = C.blue; g.lineWidth = 1.5;
      g.beginPath(); g.ellipse(0, 0, Math.max(3 * e.a * k, 1), Math.max(3 * e.b * k, 1), 0, 0, 7); g.fill(); g.stroke();
      g.restore();
    }
    this.hits = [];
    const m = 12;
    for (const r of [...this.rows].sort((a, b) => +b.success - +a.success)) { // losses on top
      const rx = X(r.x), ry = Y(r.y);
      const x = Math.min(W - m, Math.max(m, rx)), y = Math.min(H - m, Math.max(m, ry));
      this.hits.push({ x, y, row: r });
      if (r.success) {
        g.fillStyle = C.blue; g.strokeStyle = C.paper; g.lineWidth = 1;
        g.beginPath(); g.arc(x, y, 3.6, 0, 7); g.fill(); g.stroke();
      } else {
        g.strokeStyle = C.red; g.lineWidth = 2.2;
        g.beginPath(); g.moveTo(x - 4, y - 4); g.lineTo(x + 4, y + 4); g.moveTo(x + 4, y - 4); g.lineTo(x - 4, y + 4); g.stroke();
      }
    }
    // Scale bar, key and north
    g.fillStyle = C.paper; g.fillRect(10, H - 62, 232, 52);
    g.fillStyle = C.ink; g.textAlign = "left"; g.textBaseline = "middle";
    g.fillRect(18, H - 24, 20 * k, 2); g.fillText("20 m", 24 + 20 * k, H - 23);
    g.fillStyle = C.blue; g.beginPath(); g.arc(23, H - 46, 4, 0, 7); g.fill();
    g.fillStyle = C.ink; g.fillText("Landed", 33, H - 45);
    g.strokeStyle = C.red; g.lineWidth = 2.2; g.beginPath(); g.moveTo(91, H - 50); g.lineTo(99, H - 42); g.moveTo(99, H - 50); g.lineTo(91, H - 42); g.stroke();
    g.fillText("Lost", 106, H - 45);
    g.strokeStyle = C.blue; g.lineWidth = 1.5; g.beginPath(); g.ellipse(151, H - 46, 9, 5, 0, 0, 7); g.stroke(); g.fillText("3σ of landings", 165, H - 45);
    g.textBaseline = "alphabetic";
  }
}

export const FAIL: Record<FailureKind, string> = {
  engineOut: "an engine out", thrustLoss: "thrust down to 75%", gimbalStuck: "a stuck gimbal", finsStuck: "frozen grid fins",
  gpsLoss: "GPS lost", radarLoss: "the radar altimeter lost", imuFault: "an IMU fault", windShear: "wind shear",
};
const ENDS: Record<string, string> = {
  landed: "Landed", "tipped over": "Touched down, then tipped over", "leg collapse": "Came down too hard for the legs", "missed the deck": "Missed the pad or deck",
  impact: "Hit the surface", "broke up": "Broke up in the air", timeout: "Never came down in time",
};

const hist = (c: HTMLCanvasElement, xs: number[], lo: number, hi: number, bins: number, mark: number, label: string) => {
  const { g, W, H } = canvas2d(c);
  if (!W) return;
  const n = new Array<number>(bins).fill(0);
  let over = 0;
  for (const x of xs) { const b = Math.floor(((x - lo) / (hi - lo)) * bins); if (b >= bins) over++; else n[Math.max(0, b)]++; }
  const max = Math.max(...n, 1), base = H - 18, top = 16;
  const X = (v: number) => ((v - lo) / (hi - lo)) * (W - 8) + 4;
  g.fillStyle = C.blue;
  n.forEach((k, i) => {
    if (!k) return;
    const x = X(lo + (i / bins) * (hi - lo)) + 1, w = (W - 8) / bins - 2, h = Math.max(2, (k / max) * (base - top));
    g.beginPath(); g.roundRect(x, base - h, w, h, [Math.min(3, w / 2), Math.min(3, w / 2), 0, 0]); g.fill();
  });
  g.strokeStyle = C.soft; g.lineWidth = 1; g.beginPath(); g.moveTo(0, base + 0.5); g.lineTo(W, base + 0.5); g.stroke();
  g.fillStyle = C.soft; g.textAlign = "center";
  const st = hi <= 8 ? 1 : 5;
  for (let v = lo; v <= hi; v += st) g.fillText(String(v), Math.min(W - 8, Math.max(6, X(v))), H - 4);
  if (Number.isFinite(mark) && mark < hi) {
    g.strokeStyle = C.ink; g.setLineDash([3, 3]); g.beginPath(); g.moveTo(X(mark), 4); g.lineTo(X(mark), base); g.stroke(); g.setLineDash([]);
    g.fillStyle = C.ink; const right = X(mark) > W * 0.6; g.textAlign = right ? "right" : "left"; g.fillText(label, X(mark) + (right ? -5 : 5), 12);
  }
  if (over) { g.textAlign = "right"; g.fillStyle = C.ink; g.fillText(`${over} beyond`, W - 4, 28); }
};
