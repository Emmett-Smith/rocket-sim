import { test } from "node:test";
import assert from "node:assert/strict";
import { Flight, defaultScenario } from "../src/core/flight.ts";
import { mcScenario, DEFAULT_MC, summarize, wilson, type McRow } from "../src/core/montecarlo.ts";
import { near } from "./helpers.ts";

const fly = (site: "pad" | "ship", seed: number, set: (f: Flight) => void = () => {}) => {
  const f = new Flight(defaultScenario(site, seed));
  set(f);
  f.run();
  return f;
};

test("nominal booster lands softly in the middle of the pad", () => {
  const sc = { ...defaultScenario("pad", 1), dispersion: 0 };
  const f = new Flight(sc);
  const o = f.run();
  assert.ok(o.success, o.text);
  assert.ok(o.miss < 8 && -o.vz < 5, o.text);
  assert.ok(o.propLeft > 1000);
});

test("same seed, same flight, to the last bit", () => {
  const a = fly("pad", 3, (f) => { f.record = false; }), b = fly("pad", 3);
  assert.deepEqual(a.s, b.s);
  assert.equal(a.outcome!.text, b.outcome!.text);
});

test("lands on a moving ship", () => {
  const o = fly("ship", 2).outcome!;
  assert.ok(o.success, o.text);
});

test("the flight computer never reads the truth: a broken filter breaks the landing", () => {
  const f = new Flight(defaultScenario("pad", 3));
  while (!f.outcome) {
    f.step();
    // Hide a 150 m eastward error from it. If guidance peeked at the truth this wouldn't matter.
    if (Math.abs(f.t - 60) < 0.005) { f.ekf.x.pos[0] += 150; f.sensors.health.gps = false; }
  }
  near(f.outcome!.offset[0], -150, 40);
});

test("no engines, no landing", () => {
  const f = new Flight(defaultScenario("pad", 3));
  while (f.t < 60) f.step();
  f.fail("engineOut"); f.fail("engineOut"); f.fail("engineOut");
  const o = f.run();
  assert.equal(o.success, false);
  assert.ok(-o.vz > 100, o.text);
});

test("losing the centre engine early hands the landing to the outer pair", () => {
  const f = new Flight({ ...defaultScenario("pad", 5), failuresAt: [{ kind: "engineOut", alt: 5000 }] });
  f.run();
  assert.ok(f.events.some((e) => /outer pair|two engines/.test(e.text)), f.events.map((e) => e.text).join("; "));
});

test("Wilson interval behaves at the edges", () => {
  const [lo, hi] = wilson(50, 50);
  assert.ok(lo > 0.92 && lo < 0.94 && hi === 1);
  const [a, b] = wilson(50, 100);
  near((a + b) / 2, 0.5, 1e-9);
  near(b - a, 0.192, 0.003);
});

test("summary counts crashes as crashes", () => {
  const row = (success: boolean, x: number): McRow => ({ seed: 1, success, cause: success ? "landed" : "impact", text: "", x, y: 0, vz: -2, vh: 0, tilt: 0, prop: 0, t: 0, qbar: 0, g: 0, wind: 0, nav: 0, rejected: 0 });
  const s = summarize([row(true, 1), row(true, 3), row(false, 900)]);
  assert.equal(s.landed, 2);
  near(s.rate, 2 / 3, 1e-12);
  assert.ok(s.r95 <= 3, "misses are over landed flights only");
  assert.equal(mcScenario(DEFAULT_MC, 7).seed, 7);
});
