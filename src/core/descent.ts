import { add, addScaled, clamp, cross, norm, scale, sub, unit, attitudeFor, qRot, qRotInv, type Vec3 } from "./math.ts";
import { altitudeOf, G0, gravity, standardAtmosphere } from "./environment.ts";
import { aero } from "./dynamics.ts";
import { solveSocp, type Cone, type Socp } from "./socp.ts";
import { engineThrust, VEHICLE } from "./vehicle.ts";

/**
 * Fuel-optimal powered descent by lossless convexification (Açıkmeşe & Ploen 2007; Blackmore,
 * Açıkmeşe & Scharf 2010). The thrust floor makes the raw problem non-convex; relaxing ‖u‖ = σ to
 * ‖u‖ ≤ σ and working with log-mass makes it a second-order cone program whose optimum still
 * satisfies the original constraints.
 *
 * Aerodynamic force isn't in the original formulation. Here it enters as a known acceleration
 * along the previous solution and is refreshed by re-solving (successive convexification).
 */
export interface DescentRequest {
  pos: Vec3;
  vel: Vec3;
  mass: number;
  target: Vec3;
  targetVel: Vec3;
  /** engines burning, and the throttle band the plan may use (inside the real band, to keep margin) */
  engines: number;
  throttle: [number, number];
  /** thrust actually delivered per unit commanded, as the flight computer estimates it */
  thrustScale: number;
  /** current thrust acceleration, to keep the first command close to what the vehicle is doing */
  u0?: Vec3;
  /** throttle held back over the last third of the burn */
  lateReserve: number;
  maxTilt: number; // rad
  glideslope: number; // rad above horizontal
  wind: (alt: number) => Vec3;
}

export interface Plan {
  t0: number;
  tf: number;
  dt: number;
  n: number;
  pos: Vec3[]; // n+1 nodes
  vel: Vec3[];
  /** thrust acceleration commanded over each interval */
  u: Vec3[];
  /** predicted aerodynamic acceleration over each interval */
  aero: Vec3[];
  mass: number[];
  missDistance: number;
  fuel: number;
  iterations: number;
  gap: number;
  /** largest relative gap between σ and ‖u‖: zero when the relaxation is lossless */
  slack: number;
}

const LU = 100;
const TU = Math.sqrt(LU / G0);
const VU = LU / TU;

export const NODES = 24;

/** Aerodynamic acceleration the flight computer expects, using nominal coefficients. */
export const expectedAero = (pos: Vec3, vel: Vec3, axis: Vec3, thrust: number, mass: number, wind: Vec3, legs = 0): Vec3 => {
  const q = attitudeFor(axis);
  const air = standardAtmosphere(altitudeOf(pos));
  const r = aero(qRotInv(q, sub(vel, wind)), [0, 0, 0], air, 15, [0, 0, 0, 0], legs, thrust, 1, 1);
  return scale(qRot(q, r.force), 1 / mass);
};

/**
 * The same force split for the planner: what the air does with the booster pointed straight into
 * it, plus the sideways push per radian of lean. That push opposes the lean, and at high dynamic
 * pressure it beats the sideways part of the thrust, so steering reverses sign.
 */
const aeroSplit = (alt: number, vel: Vec3, thrust: number, mass: number, wind: Vec3): { base: Vec3; slope: number; into: Vec3; qbar: number } => {
  const rel = sub(vel, wind);
  const speed = norm(rel);
  const air = standardAtmosphere(alt);
  const into = unit(scale(rel, -1));
  const probe = 0.07;
  const f0 = aero([0, 0, -speed], [0, 0, 0], air, 15, [0, 0, 0, 0], 0, thrust, 1, 1).force;
  const f1 = aero([-speed * Math.sin(probe), 0, -speed * Math.cos(probe)], [0, 0, 0], air, 15, [0, 0, 0, 0], 0, thrust, 1, 1).force;
  // Work across the airflow, so the extra drag of leaning isn't counted as lift
  const lift = f1[0] * Math.cos(probe) - f1[2] * Math.sin(probe);
  return { base: scale(into, f0[2] / mass), slope: lift / probe / mass, into, qbar: 0.5 * air.rho * speed * speed };
};

interface Reference { pos: Vec3[]; vel: Vec3[]; u: Vec3[]; mass: number[] }

const straightReference = (q: DescentRequest, tf: number, n: number): Reference => {
  const ref: Reference = { pos: [], vel: [], u: [], mass: [] };
  // Cubic between the end conditions, a fair first guess at the shape of a landing burn.
  const { pos: p0, vel: v0, target: p1, targetVel: v1 } = q;
  for (let k = 0; k <= n; k++) {
    const s = k / n;
    const h00 = 2 * s ** 3 - 3 * s ** 2 + 1, h10 = s ** 3 - 2 * s ** 2 + s, h01 = -2 * s ** 3 + 3 * s ** 2, h11 = s ** 3 - s ** 2;
    const d00 = 6 * s * s - 6 * s, d10 = 3 * s * s - 4 * s + 1, d11 = 3 * s * s - 2 * s;
    ref.pos.push([0, 1, 2].map((i) => h00 * p0[i] + h10 * tf * v0[i] + h01 * p1[i] + h11 * tf * v1[i]) as Vec3);
    ref.vel.push([0, 1, 2].map((i) => (d00 / tf) * p0[i] + d10 * v0[i] - (d00 / tf) * p1[i] + d11 * v1[i]) as Vec3);
    const T = 0.5 * (q.throttle[0] + q.throttle[1]) * VEHICLE.thrustSl * q.engines * q.thrustScale;
    const m = q.mass - (T / (VEHICLE.ispSl * G0)) * tf * s;
    ref.mass.push(m);
    if (k < n) ref.u.push(scale(unit(scale(ref.vel[k], -1)), T / m));
  }
  return ref;
};

const solveFixed = (q: DescentRequest, tf: number, ref: Reference, n: number, tol: number): (Plan & { ref: Reference; cost: number }) | null => {
  const dt = tf / n;
  const h = dt / TU;
  // Per stage: thrust acceleration (3), its bound σ, lean slack, then the state it leads to (7)
  const nv = 12 * n + 3;
  const iu = (k: number) => 12 * k;
  const ix = (k: number) => 12 * (k - 1) + 5; // node k ≥ 1
  const ie = 12 * n;

  const c = new Float64Array(nv);
  const eq: Socp["eq"] = [];
  const cones: Cone[] = [];
  const cone = (vars: number[], rows: number[][], hv: number[]) =>
    cones.push({ vars, G: Float64Array.from(rows.flat()), h: Float64Array.from(hv) });

  const r0 = scale(sub(q.pos, q.target), 1 / LU);
  const v0 = scale(q.vel, 1 / VU);
  const vt = scale(q.targetVel, 1 / VU);
  const alphaZ = VU / (VEHICLE.ispSl * G0); // d(ln m) per unit of σ·h
  const m0 = q.mass;
  const elev = Math.atan2(r0[2], Math.hypot(r0[0], r0[1]) + 1e-9);
  const gs = Math.tan(Math.min(q.glideslope, 0.85 * elev));

  for (let k = 0; k < n; k++) {
    const pm = scale(add(ref.pos[k], ref.pos[k + 1]), 0.5), vm = scale(add(ref.vel[k], ref.vel[k + 1]), 0.5);
    const mk = 0.5 * (ref.mass[k] + ref.mass[k + 1]);
    const alt = Math.max(pm[2], 0);
    const air = standardAtmosphere(alt);
    const wind = q.wind(alt);
    const uRef = norm(ref.u[k]);
    const split = aeroSplit(alt, vm, uRef * mk, mk, wind);
    const { base, qbar, into } = split;
    const kappa = split.slope / uRef;
    const g = gravity(pm);
    const acc = scale(add(base, g), 1 / G0);
    const U = iu(k), X = ix(k + 1), P = k > 0 ? ix(k) : -1;

    // Exact double-integrator dynamics for a thrust held over the interval. Lift from leaning is
    // linear in the thrust across the wind: net sideways effect (1 - κ) u⊥.
    for (let i = 0; i < 3; i++) {
      const idx = [X + i, U, U + 1, U + 2], val = [1];
      for (let j = 0; j < 3; j++) val.push(-0.5 * h * h * ((i === j ? 1 - kappa : 0) + kappa * into[i] * into[j]));
      let b = 0.5 * h * h * acc[i];
      if (P >= 0) { idx.push(P + i, P + 3 + i); val.push(-1, -h); } else b += r0[i] + h * v0[i];
      eq.push({ idx, val, b });
    }
    for (let i = 0; i < 3; i++) {
      const idx = [X + 3 + i, U, U + 1, U + 2], val = [1];
      for (let j = 0; j < 3; j++) val.push(-h * ((i === j ? 1 - kappa : 0) + kappa * into[i] * into[j]));
      let b = h * acc[i];
      if (P >= 0) { idx.push(P + 3 + i); val.push(-1); } else b += v0[i];
      eq.push({ idx, val, b });
    }
    {
      const idx = [X + 6, U + 3], val = [1, alphaZ * h];
      if (P >= 0) { idx.push(P + 6); val.push(-1); }
      eq.push({ idx, val, b: 0 });
    }

    // ‖u‖ ≤ σ
    cone([U, U + 1, U + 2, U + 3], [[0, 0, 0, -1], [-1, 0, 0, 0], [0, -1, 0, 0], [0, 0, -1, 0]], [0, 0, 0, 0]);
    // Throttle band, linearised in log-mass about the reference
    const full = (lvl: number) => (q.engines * q.thrustScale * engineThrust(lvl, air.p)) / (m0 * G0);
    // Give up some of the top of the band near the ground, where there's no time left to recover
    const late = clamp((k / n - 0.6) / 0.3, 0, 1);
    const lo = full(q.throttle[0]), hi = full(q.throttle[1] - late * q.lateReserve);
    const z0 = Math.log(ref.mass[k] / m0);
    const ez = Math.exp(-z0);
    if (P >= 0) {
      cone([U + 3, P + 6], [[1, hi * ez]], [hi * ez * (1 + z0)]);
      cone([U + 3, P + 6], [[-1, -lo * ez]], [-lo * ez * (1 + z0)]);
    } else {
      cone([U + 3], [[1]], [hi]);
      cone([U + 3], [[-1]], [-lo]);
    }
    // Pointing: lean at most θ from a preferred axis that turns from the oncoming wind to vertical
    const wq = clamp(qbar / 5000, 0, 1);
    const axis = unit(addScaled(scale(into, wq), [0, 0, 1], 1 - wq + 1e-3));
    const last = k >= n - 2;
    const lim = last ? 0.06 : q.maxTilt * clamp(12_000 / Math.max(qbar, 1), 0.45, 1);
    const ax: Vec3 = last ? [0, 0, 1] : axis;
    const e1 = unit(cross(ax, [0, 1, 0])), e2 = cross(ax, e1);
    const sl = Math.sin(lim);
    // ‖u⊥‖ ≤ σ sin θ + slack. The slack keeps the program feasible while the reference settles.
    cone([U, U + 1, U + 2, U + 3, U + 4], [[0, 0, 0, -sl, -1], [-e1[0], -e1[1], -e1[2], 0, 0], [-e2[0], -e2[1], -e2[2], 0, 0]], [0, 0, 0]);
    cone([U + 4], [[-1]], [0]);
    c[U + 4] = 4 * h;
    // Turn rate: the thrust vector may only swing as fast as the airframe can
    const swing = (0.16 * dt * norm(ref.u[k])) / G0 + 0.25 * dt;
    if (P >= 0) {
      const V = iu(k - 1);
      cone([V, V + 1, V + 2, U, U + 1, U + 2], [[0, 0, 0, 0, 0, 0], [1, 0, 0, -1, 0, 0], [0, 1, 0, 0, -1, 0], [0, 0, 1, 0, 0, -1]], [swing, 0, 0, 0]);
    }
    // Glide slope at the interior nodes
    if (k < n - 1) cone([X, X + 1, X + 2], [[0, 0, -1 / gs], [-1, 0, 0], [0, -1, 0]], [0.02, 0, 0]);
    c[U + 3] = h;
  }
  // Touch down at the target; a miss is allowed but costs far more than any fuel it saves.
  const X = ix(n);
  eq.push({ idx: [X, ie], val: [1, 1], b: 0 }, { idx: [X + 1, ie + 1], val: [1, 1], b: 0 }, { idx: [X + 2], val: [1], b: 0 });
  for (let i = 0; i < 3; i++) eq.push({ idx: [X + 3 + i], val: [1], b: vt[i] });
  cone([ie, ie + 1, ie + 2], [[0, 0, -1], [-1, 0, 0], [0, -1, 0]], [0, 0, 0]);
  c[ie + 2] = 6;

  // Elimination order: controls, multipliers, then states, one stage at a time
  const order = new Int32Array(nv + eq.length);
  for (let k = 0; k < n; k++) {
    for (let i = 0; i < 5; i++) order[iu(k) + i] = 19 * k + i;
    for (let i = 0; i < 7; i++) order[nv + 7 * k + i] = 19 * k + 5 + i;
    for (let i = 0; i < 7; i++) order[ix(k + 1) + i] = 19 * k + 12 + i;
  }
  for (let i = 0; i < 6; i++) order[nv + 7 * n + i] = 19 * n + i;
  for (let i = 0; i < 3; i++) order[ie + i] = 19 * n + 6 + i;

  const res = solveSocp({ n: nv, c, eq, cones, order }, { tol, maxIter: 30 });
  if (res.status === "failed") return null;

  const x = res.x;
  const plan: Plan & { ref: Reference; cost: number } = {
    t0: 0, tf, dt, n, pos: [[...q.pos]], vel: [[...q.vel]], u: [], aero: [], mass: [m0],
    missDistance: Math.hypot(x[ie], x[ie + 1]) * LU, fuel: 0, iterations: res.iterations, gap: res.gap, slack: 0,
    ref, cost: res.objective,
  };
  for (let k = 0; k < n; k++) {
    const U = iu(k), Xk = ix(k + 1);
    const u: Vec3 = [x[U] * G0, x[U + 1] * G0, x[U + 2] * G0];
    plan.u.push(u);
    const dv = scale(sub([x[Xk + 3] * VU, x[Xk + 4] * VU, x[Xk + 5] * VU], plan.vel[k]), 1 / dt);
    plan.aero.push(sub(sub(dv, u), gravity(plan.pos[k])));
    plan.slack = Math.max(plan.slack, (x[U + 3] * G0 - norm(u)) / Math.max(x[U + 3] * G0, 1e-6));
    plan.pos.push(add(q.target, [x[Xk] * LU, x[Xk + 1] * LU, x[Xk + 2] * LU]));
    plan.vel.push([x[Xk + 3] * VU, x[Xk + 4] * VU, x[Xk + 5] * VU]);
    plan.mass.push(m0 * Math.exp(x[Xk + 6]));
  }
  plan.fuel = m0 - plan.mass[n];
  plan.ref = { pos: plan.pos, vel: plan.vel, u: plan.u, mass: plan.mass };
  return plan;
};

/** Solve for a given flight time, refreshing the aerodynamic forces `passes` times. */
export const planForTime = (q: DescentRequest, tf: number, passes = 3, n = NODES, warm?: Reference | null, tol = 1e-6): (Plan & { cost: number }) | null => {
  let ref = warm ?? straightReference(q, tf, n);
  let out: ReturnType<typeof solveFixed> = null;
  for (let i = 0; i < passes; i++) {
    const r = solveFixed(q, tf, ref, n, tol);
    if (!r) return out;
    out = r;
    ref = r.ref;
  }
  return out;
};

/** Free final time: scan, then refine around the cheapest feasible flight time. */
export const planDescent = (q: DescentRequest, tGuess: number, wide: boolean): Plan | null => {
  let best: (Plan & { cost: number }) | null = null;
  const seen = new Map<string, number>();
  const tryTime = (tf: number): number => {
    const key = tf.toFixed(3);
    if (seen.has(key)) return seen.get(key)!;
    const r = tf > 0.8 ? planForTime(q, tf, wide ? 3 : 2) : null;
    // A loose relaxation means the time is too short for the thrust floor: not flyable as planned
    const cost = r && r.slack < 0.03 ? r.cost : Infinity;
    seen.set(key, cost);
    if (r && cost < Infinity && (!best || cost < best.cost)) best = r;
    return cost;
  };
  const steps = wide ? [0.8, 0.9, 1, 1.12, 1.3] : [0.95, 1, 1.05];
  for (const s of steps) tryTime(tGuess * s);
  let centre: number = best ? (best as Plan).tf : 0;
  if (centre) {
    let w = (wide ? 0.05 : 0.025) * centre;
    for (let i = 0; i < (wide ? 3 : 1); i++) {
      tryTime(centre - w);
      tryTime(centre + w);
      centre = (best! as Plan).tf;
      w /= 2;
    }
  }
  return best;
};

/** Reference state at a time after the plan began. */
export const samplePlan = (p: Plan, t: number): { pos: Vec3; vel: Vec3; u: Vec3; aero: Vec3 } => {
  const s = clamp(t, 0, p.tf - 1e-6);
  const k = Math.min(p.n - 1, Math.floor(s / p.dt));
  const d = s - k * p.dt;
  // Between nodes the plan's own acceleration is constant
  const a = scale(sub(p.vel[k + 1], p.vel[k]), 1 / p.dt);
  return { pos: add(p.pos[k], addScaled(scale(p.vel[k], d), a, 0.5 * d * d)), vel: addScaled(p.vel[k], a, d), u: p.u[k], aero: p.aero[k] };
};


