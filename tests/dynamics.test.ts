import { test } from "node:test";
import assert from "node:assert/strict";
import { add, cross, norm, qRot, sub, type Quat, type Vec3 } from "../src/core/math.ts";
import { altitudeOf, G0, LandingSite, R_EARTH, standardAtmosphere } from "../src/core/environment.ts";
import { aero, footBody, NOMINAL_TRUTH, rk4, type Actuation, type BodyState } from "../src/core/dynamics.ts";
import { engineThrust, massProps, MDOT_FULL, VEHICLE } from "../src/core/vehicle.ts";
import { Rng } from "../src/core/rng.ts";
import { near, relNear } from "./helpers.ts";

const site = new LandingSite("pad", 0, new Rng(1));
const deck = site.at(0);
const off = (): Actuation => ({ level: [0, 0, 0], gimbal: [[0, 0], [0, 0], [0, 0]], fins: [0, 0, 0, 0], rcs: [0, 0, 0], legs: 0 });
const still = { ...NOMINAL_TRUTH, latitude: Math.PI / 2, rhoScale: 0 };
const run = (s: BodyState, act: Actuation, T: number, h: number, tp = still) => {
  for (let i = 0, n = Math.round(T / h); i < n; i++) s = rk4(s, act, [0, 0, 0], tp, site, deck, h);
  return s;
};
const base = (o: Partial<BodyState> = {}): BodyState => ({ pos: [0, 0, 20_000], vel: [0, 0, 0], q: [1, 0, 0, 0] as Quat, omega: [0, 0, 0], prop: 10_000, ...o });

test("drag-free fall conserves energy", () => {
  // Coriolis does no work, so it may stay on
  const s0 = base({ pos: [3000, 0, 60_000], vel: [300, -40, -500] });
  const E = (s: BodyState) => 0.5 * norm(s.vel) ** 2 - (G0 * R_EARTH ** 2) / Math.hypot(s.pos[0], s.pos[1], s.pos[2] + R_EARTH);
  const s1 = run(s0, off(), 60, 0.01);
  near(E(s1) - E(s0), 0, 0.05, "J/kg");
});

test("torque-free tumbling conserves angular momentum and energy", () => {
  const s0 = base({ omega: [0.4, -0.2, 0.9] });
  const mp = massProps(s0.prop);
  const H = (s: BodyState) => qRot(s.q, [mp.it * s.omega[0], mp.it * s.omega[1], mp.ia * s.omega[2]]);
  const K = (s: BodyState) => mp.it * (s.omega[0] ** 2 + s.omega[1] ** 2) + mp.ia * s.omega[2] ** 2;
  // Earth's rotation would turn the frame under the momentum vector, so compare over a short spell
  const s1 = run(s0, off(), 5, 0.005);
  relNear(K(s1), K(s0), 1e-8);
  assert.ok(norm(sub(H(s1), H(s0))) / norm(H(s0)) < 6e-4);
});

test("symmetric body precesses at the textbook rate", () => {
  const s0 = base({ omega: [0.1, 0, 1] });
  const mp = massProps(s0.prop);
  const rate = ((mp.ia - mp.it) / mp.it) * 1; // body-frame rotation rate of the transverse component
  const s1 = run(s0, off(), 2, 0.005);
  near(Math.atan2(s1.omega[1], s1.omega[0]), rate * 2, 1e-4);
});

test("integrator converges at fourth order", () => {
  // Speeds chosen to stay between kinks in the Mach tables, where the order can show
  const act = off();
  act.level = [1, 0, 0];
  act.gimbal[0] = [0.03, -0.02];
  const tp = { ...NOMINAL_TRUTH };
  const s0 = base({ pos: [0, 0, 9000], vel: [15, 10, -205], omega: [0.05, 0.02, 0.1] });
  const ref = run(s0, act, 0.8, 0.0025, tp);
  const err = (h: number) => norm(sub(run(s0, act, 0.8, h, tp).pos, ref.pos));
  const order = Math.log2(err(0.2) / err(0.1));
  assert.ok(order > 3.5 && order < 5, `order ${order}`);
});

test("burn follows the rocket equation", () => {
  const act = off();
  act.level = [1, 1, 1];
  const s0 = base({ pos: [0, 0, 400_000], prop: 20_000 }); // no back-pressure to speak of
  const T = 12;
  const s1 = run(s0, act, T, 0.01);
  const m0 = massProps(20_000).mass, m1 = massProps(s1.prop).mass;
  relNear(20_000 - s1.prop, 3 * MDOT_FULL * T, 1e-9);
  const g = (G0 * R_EARTH ** 2) / (R_EARTH + 400_000) ** 2;
  relNear(s1.vel[2] + g * T, VEHICLE.ispVac * G0 * Math.log(m0 / m1), 2e-3);
});

test("engine thrust matches published sea-level and vacuum figures", () => {
  relNear(engineThrust(1, 101_325), 845_000, 1e-9);
  relNear(engineThrust(1, 0) / MDOT_FULL / G0, 311, 1e-9);
});

test("mass properties: cg and inertia match a brute-force sum", () => {
  const prop = 18_000, V = VEHICLE;
  const lox = (prop * V.mixture) / (1 + V.mixture), fuel = prop - lox;
  const parts: [number, number, number][] = [[lox, V.loxTankBase, lox / V.rhoLox / V.tankArea], [fuel, V.fuelTankBase, fuel / V.rhoFuel / V.tankArea]];
  let M = V.dryMass, S = V.dryMass * V.dryCg;
  const slices: [number, number][] = [];
  for (const [m, z0, h] of parts) for (let i = 0; i < 400; i++) { const z = z0 + (h * (i + 0.5)) / 400; slices.push([m / 400, z]); M += m / 400; S += (m / 400) * z; }
  const cg = S / M;
  let I = V.dryInertiaLat + V.dryMass * (V.dryCg - cg) ** 2;
  for (const [m, z] of slices) I += m * ((z - cg) ** 2 + V.tankArea / Math.PI / 4);
  const mp = massProps(prop);
  near(mp.cg, cg, 1e-3);
  relNear(mp.it, I, 1e-4);
});

test("tail-first flight is statically stable and drags against the wind", () => {
  const air = standardAtmosphere(5000);
  const cg = massProps(8000).cg;
  const lean = 0.05;
  // Nose toward +x while falling: airflow comes up the body and slightly from... +x in body axes
  const v: Vec3 = [250 * Math.sin(lean), 0, -250 * Math.cos(lean)];
  const r = aero(v, [0, 0, 0], air, cg, [0, 0, 0, 0], 0, 0, 1, 1);
  assert.ok(r.force[2] > 0, "axial force opposes the fall");
  assert.ok(r.force[0] < 0, "side force opposes the sideways motion");
  // The moment must turn the tail back into the airflow: about y, positive turns z toward x.
  // Airspeed has a +x part, so the tail (-z) should swing toward +x, which is a negative turn.
  assert.ok(r.moment[1] < 0, `restoring moment, got ${r.moment[1]}`);
});

test("grid fins make the torque the allocator expects", () => {
  const air = standardAtmosphere(3000);
  const cg = 14;
  const d = 0.1;
  const f = (fins: number[]) => aero([0, 0, -200], [0, 0, 0], air, cg, fins, 0, 0, 1, 1);
  assert.ok(Math.abs(f([d, d, d, d]).moment[2]) > 1e4, "all together: roll");
  near(f([d, d, d, d]).moment[0], 0, 1);
  assert.ok(Math.abs(f([d, d, -d, -d]).moment[0]) + Math.abs(f([d, d, -d, -d]).moment[1]) > 1e5, "opposed: pitch and yaw");
});

test("terminal velocity balances weight and drag", () => {
  const tp = { ...NOMINAL_TRUTH };
  let s = base({ pos: [0, 0, 7000], vel: [0, 0, -260], prop: 4000 });
  while (altitudeOf(s.pos) > 800) s = rk4(s, off(), [0, 0, 0], tp, site, deck, 0.02);
  assert.ok(-s.vel[2] > 160 && -s.vel[2] < 270, `about 200 m/s, got ${-s.vel[2]}`);
});

test("legs hold the booster at rest and spread its weight", () => {
  const act = off();
  act.legs = 1;
  const mp = massProps(3000);
  const pen = (mp.mass * G0) / 4 / VEHICLE.legStiffness;
  let s = base({ pos: [0, 0, mp.cg - VEHICLE.footStation + 0.3], vel: [0, 0, -1.5], prop: 3000 });
  for (let i = 0; i < 4000; i++) s = rk4(s, act, [0, 0, 0], NOMINAL_TRUTH, site, deck, 0.002);
  near(s.pos[2], mp.cg - VEHICLE.footStation - pen, 2e-3);
  assert.ok(norm(s.vel) < 2e-3 && norm(s.omega) < 2e-3, `${s.vel} ${s.omega}`);
});

test("too much lean on the ground tips it over; a little rocks back", () => {
  const act = off();
  act.legs = 1;
  const mp = massProps(3000);
  const drop = (deg: number) => {
    const a = (deg * Math.PI) / 180;
    const q: Quat = [Math.cos(a / 2), 0, Math.sin(a / 2), 0];
    const low = Math.min(...[0, 1, 2, 3].map((i) => qRot(q, sub(footBody(i), [0, 0, mp.cg]))[2]));
    let s = base({ pos: [0, 0, -low], q, prop: 3000 });
    for (let i = 0; i < 3500; i++) s = rk4(s, act, [0, 0, 0], NOMINAL_TRUTH, site, deck, 0.002);
    return Math.acos(qRot(s.q, [0, 0, 1])[2]) * (180 / Math.PI);
  };
  // Tipping point: cg over a foot. atan(9 / (cg + 4.2))
  const edge = (Math.atan(VEHICLE.footRadius / (mp.cg - VEHICLE.footStation)) * 180) / Math.PI;
  assert.ok(drop(edge * 0.6) < 5);
  assert.ok(drop(edge * 1.3) > 45);
});

test("cross and rotation conventions agree", () => {
  const q: Quat = [Math.SQRT1_2, 0, 0, Math.SQRT1_2]; // +90° about z
  const v = qRot(q, [1, 0, 0]);
  near(v[1], 1, 1e-12);
  assert.deepEqual(add(cross([1, 0, 0], [0, 1, 0]), [0, 0, 0]), [0, 0, 1]);
});
