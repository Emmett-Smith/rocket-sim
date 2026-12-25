import { test } from "node:test";
import assert from "node:assert/strict";
import { DEG, norm, sub, type Vec3 } from "../src/core/math.ts";
import { Ekf, NX, type NavState } from "../src/core/ekf.ts";
import { SENSOR } from "../src/core/sensors.ts";
import { Flight, defaultScenario } from "../src/core/flight.ts";
import { near } from "./helpers.ts";

/** eᵀ P⁻¹ e by Gaussian elimination on the leading n×n block. */
const nees = (P: Float64Array, e: number[]): number => {
  const n = e.length;
  const A = e.map((v, i) => [...Array.from({ length: n }, (_, j) => P[i * NX + j]), v]);
  for (let i = 0; i < n; i++) {
    let p = i;
    for (let r = i + 1; r < n; r++) if (Math.abs(A[r][i]) > Math.abs(A[p][i])) p = r;
    [A[i], A[p]] = [A[p], A[i]];
    for (let r = i + 1; r < n; r++) { const f = A[r][i] / A[i][i]; for (let c = i; c <= n; c++) A[r][c] -= f * A[i][c]; }
  }
  const x = new Array<number>(n).fill(0);
  for (let i = n - 1; i >= 0; i--) { let s = A[i][n]; for (let c = i + 1; c < n; c++) s -= A[i][c] * x[c]; x[i] = s / A[i][i]; }
  return x.reduce((a, v, i) => a + v * e[i], 0);
};

test("filter is consistent: its error matches the covariance it claims", () => {
  // Fly the entry and glide many times. For a consistent filter the normalised error squared
  // averages the number of states (9) and the normalised innovation squared averages 6.
  const seeds = 12;
  let sum = 0, count = 0, nis = 0, nn = 0, outside = 0, checks = 0;
  for (let seed = 1; seed <= seeds; seed++) {
    const f = new Flight(defaultScenario("pad", 100 + seed));
    f.record = false;
    let next = 10;
    while (f.t < 70 && !f.outcome) {
      f.step();
      if (f.t >= next) {
        next += 10;
        const e = f.navError();
        sum += nees(f.ekf.P, e);
        count++;
        nis += f.ekf.gpsInfo.nis;
        nn++;
        for (let i = 0; i < 9; i++) { checks++; if (Math.abs(e[i]) > 3 * f.ekf.sigma(i)) outside++; }
      }
    }
  }
  const mean = sum / count;
  assert.ok(mean > 6 && mean < 13, `mean NEES ${mean.toFixed(1)}, ideal 9`);
  assert.ok(nis / nn > 4 && nis / nn < 8, `mean NIS ${(nis / nn).toFixed(1)}, ideal 6`);
  assert.ok(outside / checks < 0.03, `${outside}/${checks} errors beyond 3 sigma`);
});

test("covariance stays symmetric and positive", () => {
  const f = new Flight(defaultScenario("ship", 4));
  f.record = false;
  while (f.t < 60) f.step();
  const P = f.ekf.P;
  for (let i = 0; i < NX; i++) {
    assert.ok(P[i * NX + i] > 0);
    for (let j = 0; j < i; j++) {
      near(P[i * NX + j], P[j * NX + i], 1e-9 * Math.sqrt(P[i * NX + i] * P[j * NX + j]));
      assert.ok(P[i * NX + j] ** 2 <= P[i * NX + i] * P[j * NX + j] * 1.0001);
    }
  }
});

test("losing GPS lets uncertainty grow, and getting it back shrinks it", () => {
  const f = new Flight(defaultScenario("pad", 9));
  f.record = false;
  while (f.t < 20) f.step();
  const before = f.ekf.sigma(0);
  f.fail("gpsLoss");
  while (f.t < 50) f.step();
  const lost = f.ekf.sigma(0);
  f.repair("gpsLoss");
  while (f.t < 60) f.step();
  assert.ok(lost > 1.5 * before, `${before} to ${lost}`);
  assert.ok(f.ekf.sigma(0) < 0.8 * lost);
});

test("static filter averages down GPS noise and rejects a wild fix", () => {
  const x: NavState = { pos: [5, -4, 6], vel: [0, 0, 0], q: [1, 0, 0, 0], bg: [0, 0, 0], ba: [0, 0, 0], gpsBias: [0, 0, 0], surfaceErr: 0, omega: [0, 0, 0], acc: [0, 0, 0] };
  const k = new Ekf(x, 0, 0.1);
  const lever = 2; // antenna 2 m above the IMU
  const ok = k.updateGps({ pos: [0, 0, lever], vel: [0, 0, 0] });
  assert.ok(ok.accepted);
  assert.ok(norm(k.x.pos) < 1.5, `pulled to the fix: ${k.x.pos}`);
  const p = [...k.x.pos] as Vec3;
  const bad = k.updateGps({ pos: [300, 0, lever], vel: [0, 0, 0] });
  assert.ok(!bad.accepted);
  near(norm(sub(k.x.pos, p)), 0, 1e-12);
});

test("radar corrects height through the tilt of the beam", () => {
  const a = 10 * DEG;
  const x: NavState = { pos: [0, 0, 500], vel: [0, 0, 0], q: [Math.cos(a / 2), Math.sin(a / 2), 0, 0], bg: [0, 0, 0], ba: [0, 0, 0], gpsBias: [0, 0, 0], surfaceErr: 0, omega: [0, 0, 0], acc: [0, 0, 0] };
  const k = new Ekf(x, 0, 0.05);
  const base = 503 - 40.5 * Math.cos(a); // the IMU is really at 503 m
  const range = base / Math.cos(a);
  k.updateRadar(range, 0);
  near(k.x.pos[2], 503, 1);
  assert.ok(k.sigma(2) < SENSOR.init.pos / 2);
});
