import { Flight, type FailureKind, type Outcome, type Scenario } from "./flight.ts";
import type { SiteKind, WindConfig } from "./environment.ts";
import { Rng } from "./rng.ts";

export interface McConfig {
  site: SiteKind;
  seaState: number;
  dispersion: number;
  /** strongest surface wind drawn, m/s; each flight draws uniformly up to it */
  maxSurfaceWind: number;
  maxJet: number;
  turbulence: number;
  failure?: { kind: FailureKind; alt: number } | null;
}
export const DEFAULT_MC: McConfig = { site: "pad", seaState: 1, dispersion: 1, maxSurfaceWind: 12, maxJet: 45, turbulence: 1, failure: null };

export interface McRow {
  seed: number;
  success: boolean;
  cause: Outcome["cause"];
  text: string;
  x: number;
  y: number;
  vz: number;
  vh: number;
  tilt: number;
  prop: number;
  t: number;
  /** strongest dynamic pressure, Pa, and felt acceleration, g */
  qbar: number;
  g: number;
  wind: number;
  /** navigation error at the end, m, and filter consistency */
  nav: number;
  rejected: number;
}

/** The exact scenario a Monte Carlo seed flies, so any point on the footprint can be replayed. */
export const mcScenario = (cfg: McConfig, seed: number): Scenario => {
  const r = new Rng(seed, 9);
  const wind: WindConfig = {
    surfaceSpeed: r.range(0, cfg.maxSurfaceWind), heading: r.range(0, 2 * Math.PI),
    jetSpeed: r.range(0, cfg.maxJet), jetHeading: r.gauss(0.6), turbulence: cfg.turbulence,
  };
  return {
    seed, site: cfg.site, seaState: cfg.seaState, dispersion: cfg.dispersion, wind,
    failuresAt: cfg.failure ? [cfg.failure] : [],
  };
};

export const mcRun = (cfg: McConfig, seed: number): McRow => {
  const sc = mcScenario(cfg, seed);
  const f = new Flight(sc);
  f.record = false;
  const o = f.run();
  const e = f.navError();
  return {
    seed, success: o.success, cause: o.cause, text: o.text, x: o.offset[0], y: o.offset[1], vz: o.vz, vh: o.vh, tilt: o.tilt,
    prop: o.propLeft, t: o.t, qbar: f.peak.qbar, g: f.peak.gload, wind: sc.wind.surfaceSpeed,
    nav: Math.hypot(e[0], e[1], e[2]), rejected: f.guidance.planFailures,
  };
};

/** Wilson score interval for a success probability. Honest near 0 and 1, where the textbook ± fails. */
export const wilson = (k: number, n: number, z = 1.96): [number, number] => {
  if (!n) return [0, 1];
  const p = k / n, d = 1 + (z * z) / n;
  const c = p + (z * z) / (2 * n), h = z * Math.sqrt((p * (1 - p)) / n + (z * z) / (4 * n * n));
  return [Math.max(0, (c - h) / d), Math.min(1, (c + h) / d)];
};

export interface McSummary {
  n: number;
  landed: number;
  rate: number;
  ci: [number, number];
  causes: Record<string, number>;
  /** of flights that landed */
  cep: number;
  r95: number;
  meanVz: number;
  worstVz: number;
  /** 1-sigma ellipse of landing points: centre, semi-axes, rotation */
  ellipse: { cx: number; cy: number; a: number; b: number; angle: number } | null;
}

export const summarize = (rows: readonly McRow[]): McSummary => {
  const ok = rows.filter((r) => r.success);
  const causes: Record<string, number> = {};
  for (const r of rows) causes[r.cause] = (causes[r.cause] ?? 0) + 1;
  const d = ok.map((r) => Math.hypot(r.x, r.y)).sort((a, b) => a - b);
  const q = (p: number) => (d.length ? d[Math.min(d.length - 1, Math.floor(p * d.length))] : NaN);
  let ellipse: McSummary["ellipse"] = null;
  if (ok.length > 5) {
    const n = ok.length;
    const cx = ok.reduce((a, r) => a + r.x, 0) / n, cy = ok.reduce((a, r) => a + r.y, 0) / n;
    let sxx = 0, syy = 0, sxy = 0;
    for (const r of ok) { sxx += (r.x - cx) ** 2; syy += (r.y - cy) ** 2; sxy += (r.x - cx) * (r.y - cy); }
    sxx /= n - 1; syy /= n - 1; sxy /= n - 1;
    const m = (sxx + syy) / 2, s = Math.hypot((sxx - syy) / 2, sxy);
    ellipse = { cx, cy, a: Math.sqrt(m + s), b: Math.sqrt(Math.max(m - s, 0)), angle: 0.5 * Math.atan2(2 * sxy, sxx - syy) };
  }
  return {
    n: rows.length, landed: ok.length, rate: rows.length ? ok.length / rows.length : 0, ci: wilson(ok.length, rows.length), causes,
    cep: q(0.5), r95: q(0.95),
    meanVz: ok.length ? ok.reduce((a, r) => a - r.vz, 0) / ok.length : NaN,
    worstVz: ok.reduce((a, r) => Math.max(a, -r.vz), 0), ellipse,
  };
};
