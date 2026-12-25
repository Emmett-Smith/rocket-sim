import { test } from "node:test";
import assert from "node:assert/strict";
import { add, addScaled, norm, sub, type Vec3 } from "../src/core/math.ts";
import { G0, gravity } from "../src/core/environment.ts";
import { planDescent, planForTime, samplePlan, type DescentRequest } from "../src/core/descent.ts";
import { engineThrust, VEHICLE } from "../src/core/vehicle.ts";
import { near } from "./helpers.ts";

const ask = (o: Partial<DescentRequest> = {}): DescentRequest => ({
  pos: [120, -70, 2600], vel: [-6, 5, -230], mass: 29_000, cg: 14, target: [0, 0, 18], targetVel: [0, 0, -1.5],
  engines: 1, throttle: [0.43, 0.9], thrustScale: 1, lateReserve: 0.05, smoothing: 0, maxTilt: 0.28, glideslope: 1.2, wind: () => [0, 0, 0], ...o,
});

test("plan meets its end conditions and keeps thrust in the engine's band", () => {
  const q = ask();
  const p = planDescent(q, 20)!;
  assert.ok(p, "found a plan");
  near(norm(sub(p.pos[p.n], q.target)), 0, 0.1, "arrives at the target");
  near(norm(sub(p.vel[p.n], q.targetVel)), 0, 0.05, "at the wanted speed");
  p.u.forEach((u, k) => {
    const T = norm(u) * p.mass[k];
    assert.ok(T > engineThrust(0.43, 101_325) * 0.97 && T < engineThrust(0.9, 60_000) * 1.02, `interval ${k}: ${(T / 1000).toFixed(0)} kN`);
  });
});

test("the convex relaxation is lossless", () => {
  const p = planDescent(ask(), 20)!;
  assert.ok(p.slack < 1e-3, `largest σ - ‖u‖ is ${p.slack}`);
});

test("plan dynamics agree with an independent integration", () => {
  const p = planForTime(ask(), 21, 3)!;
  let r: Vec3 = [...p.pos[0]], v: Vec3 = [...p.vel[0]];
  const h = 0.002;
  for (let t = 0; t < p.tf - h / 2; t += h) {
    const s = samplePlan(p, t + h / 2);
    const a = add(add(s.u, s.aero), gravity(r));
    r = addScaled(addScaled(r, v, h), a, h * h / 2);
    v = addScaled(v, a, h);
  }
  near(norm(sub(r, p.pos[p.n])), 0, 1.5, "position");
  near(norm(sub(v, p.vel[p.n])), 0, 0.2, "velocity");
});

test("fuel use matches the rocket equation along the plan", () => {
  const p = planForTime(ask(), 21, 3)!;
  const dv = p.u.reduce((a, u) => a + norm(u) * p.dt, 0);
  near(p.mass[p.n], 29_000 * Math.exp(-dv / (VEHICLE.ispSl * G0)), 5);
});

test("without smoothing the optimum is floor-then-full, as the maximum principle says", () => {
  const p = planDescent(ask({ pos: [0, 0, 3000], vel: [0, 0, -200], lateReserve: 0 }), 24)!;
  const lvl = p.u.map((u, k) => (norm(u) * p.mass[k]) / VEHICLE.thrustSl);
  const mid = lvl.filter((l) => l > 0.52 && l < 0.8).length;
  assert.ok(mid <= 3, `mostly at a limit: ${lvl.map((l) => l.toFixed(2)).join(" ")}`);
});

test("no plan beats its neighbours in flight time by much", () => {
  const q = ask();
  const p = planDescent(q, 20)!;
  for (const k of [0.97, 1.05, 1.15]) {
    const o = planForTime(q, p.tf * k, 3);
    if (o && o.slack < 0.03) assert.ok(o.fuel > p.fuel - 25, `tf×${k} saves ${(p.fuel - o.fuel).toFixed(0)} kg`);
  }
});

test("a hopeless request returns nothing or a slow-down it can't meet", () => {
  const p = planDescent(ask({ pos: [0, 0, 150], vel: [0, 0, -240] }), 2);
  assert.equal(p, null);
});
