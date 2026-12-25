import { add, clamp, interp, norm, scale, type Vec3 } from "./math.ts";
import { Rng } from "./rng.ts";

export const G0 = 9.80665;
export const R_EARTH = 6_371_000;
export const OMEGA_EARTH = 7.2921159e-5;
export const P_SL = 101_325;

/* ---------- gravity and rotation ---------- */

/** Spherical-Earth gravity in the tangent frame, so it tilts toward Earth's centre far from the pad. */
export const gravity = (p: Vec3): Vec3 => {
  const rx = p[0], ry = p[1], rz = p[2] + R_EARTH;
  const r2 = rx * rx + ry * ry + rz * rz;
  const k = (-G0 * R_EARTH * R_EARTH) / (r2 * Math.sqrt(r2));
  return [rx * k, ry * k, rz * k];
};
/** Height above the sphere, which is what the air cares about. */
export const altitudeOf = (p: Vec3): number => {
  // Written to keep precision near the ground: sqrt(x²+y²+(z+R)²) - R
  const s = p[0] * p[0] + p[1] * p[1] + p[2] * p[2] + 2 * R_EARTH * p[2];
  return s / (Math.sqrt(s + R_EARTH * R_EARTH) + R_EARTH);
};
/** Earth rotation vector in east-north-up at the given latitude. */
export const earthRate = (latitude: number): Vec3 => [0, OMEGA_EARTH * Math.cos(latitude), OMEGA_EARTH * Math.sin(latitude)];

/* ---------- U.S. Standard Atmosphere 1976 ---------- */

const R_AIR = 287.05287;
const GAMMA = 1.4;
// Base geopotential altitude (m), temperature (K), lapse rate (K/m)
const LAYERS: readonly [number, number, number][] = [
  [0, 288.15, -0.0065],
  [11_000, 216.65, 0],
  [20_000, 216.65, 0.001],
  [32_000, 228.65, 0.0028],
  [47_000, 270.65, 0],
  [51_000, 270.65, -0.0028],
  [71_000, 214.65, -0.002],
];
const BASE_P: number[] = [P_SL];
const layerPressure = (i: number, h: number): number => {
  const [hb, tb, l] = LAYERS[i];
  if (l === 0) return BASE_P[i] * Math.exp((-G0 * (h - hb)) / (R_AIR * tb));
  return BASE_P[i] * Math.pow(tb / (tb + l * (h - hb)), G0 / (R_AIR * l));
};
for (let i = 1; i < LAYERS.length; i++) BASE_P.push(layerPressure(i - 1, LAYERS[i][0]));

export interface Air {
  rho: number;
  p: number;
  T: number;
  /** speed of sound */
  a: number;
}

export const standardAtmosphere = (geometricAltitude: number): Air => {
  const z = Math.max(geometricAltitude, -500);
  const h = (6_356_766 * z) / (6_356_766 + z);
  let i = LAYERS.length - 1;
  while (i > 0 && h < LAYERS[i][0]) i--;
  const T = Math.max(LAYERS[i][1] + LAYERS[i][2] * (h - LAYERS[i][0]), 150);
  const p = layerPressure(i, Math.min(h, 100_000));
  return { rho: p / (R_AIR * T), p, T, a: Math.sqrt(GAMMA * R_AIR * T) };
};

/* ---------- wind ---------- */

export interface WindConfig {
  /** mean wind 10 m above the surface, m/s */
  surfaceSpeed: number;
  /** direction the surface wind blows toward, radians from east */
  heading: number;
  /** jet-stream core speed near 11 km, m/s */
  jetSpeed: number;
  jetHeading: number;
  /** multiplies turbulence intensity; 1 is the light-to-moderate MIL-F-8785C level */
  turbulence: number;
}

/** Steady wind: 1/7 power law near the surface, blending into a jet-stream bump. Horizontal only. */
export const meanWind = (c: WindConfig, alt: number): Vec3 => {
  const h = Math.max(alt, 1);
  const low = c.surfaceSpeed * Math.min(Math.pow(h / 10, 1 / 7), 2.7);
  const jet = c.jetSpeed * interp([0, 2000, 6000, 11_000, 15_000, 22_000, 45_000, 80_000], [0, 0.08, 0.45, 1, 0.7, 0.22, 0.4, 0.5], h);
  const fade = clamp(1 - (h - 1500) / 6000, 0, 1);
  return [
    low * fade * Math.cos(c.heading) + jet * Math.cos(c.jetHeading),
    low * fade * Math.sin(c.heading) + jet * Math.sin(c.jetHeading),
    0,
  ];
};

/**
 * Dryden-type turbulence: first-order Gauss-Markov gusts whose length scale and intensity follow
 * MIL-F-8785C's low-altitude and medium-altitude forms. All three axes use the longitudinal
 * (first-order) spectrum, which keeps the right variance and correlation length.
 */
export class Turbulence {
  private state: Vec3 = [0, 0, 0];
  private rng: Rng;
  private cfg: WindConfig;
  constructor(cfg: WindConfig, rng: Rng) {
    this.cfg = cfg;
    this.rng = rng;
  }

  static intensity(cfg: WindConfig, alt: number): { sigma: Vec3; length: Vec3 } {
    const hft = clamp(alt * 3.28084, 10, 1e6);
    const w20 = Math.max(cfg.surfaceSpeed, 1);
    let sw: number, su: number, lu: number, lw: number;
    if (hft < 1000) {
      const k = 0.177 + 0.000823 * hft;
      sw = 0.1 * w20;
      su = sw / Math.pow(k, 0.4);
      lw = hft / 3.28084;
      lu = hft / Math.pow(k, 1.2) / 3.28084;
    } else {
      sw = su = 0.1 * w20 * interp([300, 2000, 9000, 12_000, 20_000, 40_000], [1, 1.2, 1, 1.2, 0.4, 0.1], alt);
      lu = lw = 533;
    }
    const t = cfg.turbulence;
    return { sigma: [su * t, su * t, sw * t], length: [Math.max(lu, 20), Math.max(lu, 20), Math.max(lw, 10)] };
  }

  step(dt: number, airspeed: number, alt: number): Vec3 {
    const { sigma, length } = Turbulence.intensity(this.cfg, alt);
    const v = Math.max(airspeed, 8);
    for (let i = 0; i < 3; i++) {
      const phi = Math.exp((-v * dt) / length[i]);
      this.state[i] = phi * this.state[i] + sigma[i] * Math.sqrt(1 - phi * phi) * this.rng.gauss();
    }
    return [...this.state];
  }
}

/** A discrete "1 minus cosine" gust or a sheared layer, triggered by the viewer. */
export interface Gust {
  t0: number;
  /** seconds to build, and to die away; hold stays at the peak */
  rise: number;
  hold: number;
  vector: Vec3;
}
export const gustAt = (g: Gust, t: number): Vec3 => {
  const s = t - g.t0;
  if (s <= 0) return [0, 0, 0];
  const ramp = (x: number) => 0.5 * (1 - Math.cos(Math.PI * clamp(x, 0, 1)));
  const k = s < g.rise + g.hold ? ramp(s / g.rise) : 1 - ramp((s - g.rise - g.hold) / g.rise);
  return scale(g.vector, k);
};
export const gustsAt = (gs: readonly Gust[], t: number): Vec3 => gs.reduce<Vec3>((a, g) => add(a, gustAt(g, t)), [0, 0, 0]);
export const speedOf = norm;

/* ---------- landing surfaces ---------- */

export type SiteKind = "pad" | "ship";

export interface DeckState {
  /** centre of the deck surface */
  pos: Vec3;
  vel: Vec3;
  /** small roll about x, pitch about y, radians */
  roll: number;
  pitch: number;
  rollRate: number;
  pitchRate: number;
}

interface Wave { amp: number; w: number; phase: number }

/**
 * The place to land. A pad sits still. A drone ship heaves, rolls, pitches and drifts as a sum of
 * sinusoids drawn once per flight, with periods typical of a barge in open water.
 */
export class LandingSite {
  readonly kind: SiteKind;
  /** half-size of the usable surface along x and y, metres */
  readonly half: [number, number];
  /** deck surface height above the sea, or 0 on land */
  readonly freeboard: number;
  private waves: { x: Wave[]; y: Wave[]; z: Wave[]; roll: Wave[]; pitch: Wave[] };

  constructor(kind: SiteKind, seaState: number, rng: Rng) {
    this.kind = kind;
    this.half = kind === "ship" ? [45, 26] : [43, 43];
    this.freeboard = kind === "ship" ? 4.5 : 0;
    const s = kind === "ship" ? seaState : 0;
    const mk = (rms: number, periods: number[]): Wave[] =>
      periods.map((T) => ({
        amp: s * rms * Math.SQRT2 * Math.sqrt(1 / periods.length) * Math.exp(rng.gauss(0.2)),
        w: (2 * Math.PI) / (T * rng.range(0.9, 1.1)),
        phase: rng.range(0, 2 * Math.PI),
      }));
    this.waves = {
      x: mk(0.8, [55, 90]),
      y: mk(0.8, [48, 80]),
      z: mk(0.55, [7.5, 9.5, 12]),
      roll: mk(0.012, [8, 11]),
      pitch: mk(0.008, [7, 10]),
    };
  }

  at(t: number): DeckState {
    const pos = (ws: Wave[]) => ws.reduce((a, w) => a + w.amp * Math.sin(w.w * t + w.phase), 0);
    const vel = (ws: Wave[]) => ws.reduce((a, w) => a + w.amp * w.w * Math.cos(w.w * t + w.phase), 0);
    const w = this.waves;
    return {
      pos: [pos(w.x), pos(w.y), pos(w.z)],
      vel: [vel(w.x), vel(w.y), vel(w.z)],
      roll: pos(w.roll),
      pitch: pos(w.pitch),
      rollRate: vel(w.roll),
      pitchRate: vel(w.pitch),
    };
  }

  /** Surface height, its velocity, and whether (x, y) is on the deck. Off the ship it's open water. */
  surface(d: DeckState, x: number, y: number): { z: number; vel: Vec3; onDeck: boolean } {
    const dx = x - d.pos[0], dy = y - d.pos[1];
    const onDeck = Math.abs(dx) <= this.half[0] && Math.abs(dy) <= this.half[1];
    if (this.kind === "pad") return { z: 0, vel: [0, 0, 0], onDeck };
    if (!onDeck) return { z: -this.freeboard, vel: [0, 0, 0], onDeck };
    return {
      z: d.pos[2] + d.roll * dy - d.pitch * dx,
      vel: [d.vel[0], d.vel[1], d.vel[2] + d.rollRate * dy - d.pitchRate * dx],
      onDeck,
    };
  }
}
