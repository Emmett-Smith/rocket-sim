import { test } from "node:test";
import assert from "node:assert/strict";
import { altitudeOf, G0, gravity, LandingSite, meanWind, R_EARTH, standardAtmosphere, Turbulence } from "../src/core/environment.ts";
import { Rng } from "../src/core/rng.ts";
import { near, relNear } from "./helpers.ts";

test("standard atmosphere matches the published 1976 table", () => {
  // geometric altitude (m), temperature (K), pressure (Pa), density (kg/m³)
  const table: [number, number, number, number][] = [
    [0, 288.15, 101325, 1.225],
    [1000, 281.651, 89876, 1.1117],
    [5000, 255.676, 54048, 0.73643],
    [10_000, 223.252, 26500, 0.41351],
    [20_000, 216.65, 5529.3, 0.08891],
    [30_000, 226.509, 1197.0, 0.01841],
    [50_000, 270.65, 79.779, 1.0269e-3],
    [70_000, 219.585, 5.2209, 8.2829e-5],
  ];
  for (const [h, T, p, rho] of table) {
    const a = standardAtmosphere(h);
    near(a.T, T, 0.1, `T at ${h}`);
    relNear(a.p, p, 0.003, `p at ${h}`);
    relNear(a.rho, rho, 0.003, `rho at ${h}`);
  }
});

test("gravity points at Earth's centre and falls off as 1/r²", () => {
  near(gravity([0, 0, 0])[2], -G0, 1e-12);
  relNear(-gravity([0, 0, R_EARTH])[2], G0 / 4, 1e-9);
  const g = gravity([50_000, 0, 0]);
  relNear(-g[0] / -g[2], -(-50_000 / R_EARTH), 1e-9);
});

test("altitude accounts for curvature", () => {
  relNear(altitudeOf([50_000, 0, 0]), 50_000 ** 2 / (2 * R_EARTH), 1e-3);
  near(altitudeOf([0, 0, 12.5]), 12.5, 1e-9);
});

test("random numbers are reproducible, uniform and normal", () => {
  const a = new Rng(5), b = new Rng(5), c = new Rng(6);
  assert.equal(a.uniform(), b.uniform());
  assert.notEqual(a.uniform(), c.uniform());
  const r = new Rng(1);
  const n = 40_000;
  let m = 0, v = 0, k = 0;
  for (let i = 0; i < n; i++) { const g = r.gauss(); m += g; v += g * g; k += g ** 4; }
  near(m / n, 0, 0.02);
  near(v / n, 1, 0.03);
  near(k / n, 3, 0.15, "kurtosis");
});

test("turbulence has the intensity and correlation length it claims", () => {
  const cfg = { surfaceSpeed: 8, heading: 0, jetSpeed: 0, jetHeading: 0, turbulence: 1 };
  const t = new Turbulence(cfg, new Rng(3));
  const { sigma, length } = Turbulence.intensity(cfg, 1000);
  const V = 100, dt = 0.05, n = 60_000;
  const lag = Math.round(length[0] / V / dt); // one length scale: correlation should be 1/e
  const xs: number[] = [];
  for (let i = 0; i < n; i++) xs.push(t.step(dt, V, 1000)[0]);
  let v = 0, c = 0;
  for (let i = 0; i < n; i++) { v += xs[i] ** 2; if (i >= lag) c += xs[i] * xs[i - lag]; }
  relNear(Math.sqrt(v / n), sigma[0], 0.12, "sigma");
  near(c / v, Math.exp(-1), 0.12, "correlation");
});

test("wind is continuous with height", () => {
  const cfg = { surfaceSpeed: 10, heading: 1, jetSpeed: 40, jetHeading: 0.3, turbulence: 1 };
  for (let h = 5; h < 60_000; h += 50) {
    const a = meanWind(cfg, h), b = meanWind(cfg, h + 1);
    assert.ok(Math.hypot(a[0] - b[0], a[1] - b[1]) < 0.3, `jump at ${h} m`);
  }
});

test("ship deck velocity is the derivative of its position", () => {
  const s = new LandingSite("ship", 1, new Rng(8));
  for (const t of [0, 3.3, 41]) {
    const e = 1e-4;
    const a = s.at(t - e), b = s.at(t + e), c = s.at(t);
    for (let i = 0; i < 3; i++) near((b.pos[i] - a.pos[i]) / (2 * e), c.vel[i], 1e-6);
    near((b.roll - a.roll) / (2 * e), c.rollRate, 1e-6);
  }
  assert.equal(new LandingSite("pad", 1, new Rng(8)).at(12).pos[2], 0);
});
