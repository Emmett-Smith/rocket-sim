import {
  add, addScaled, clamp, cross, DEG, dot, limitNorm, norm, scale, sub, unit, type Quat, type Vec3, qRot,
} from "./math.ts";
import { altitudeOf, earthRate, G0, gravity, standardAtmosphere, type SiteKind } from "./environment.ts";
import { aeroSplit, expectedAero, planDescent, samplePlan, type DescentRequest, type Plan } from "./descent.ts";
import { ENGINE_POS, engineThrust, EXIT_AREA, MDOT_FULL, THRUST_VAC, VEHICLE } from "./vehicle.ts";

export type Phase = "coast" | "entry burn" | "glide" | "landing burn" | "touchdown" | "shutdown";

export interface MissionProfile {
  /** start the entry burn here, m */
  entryAlt: number;
  /** and stop it at this speed, m/s */
  entrySpeed: number;
  /** throttle the landing ignition point assumes; above the floor and below full, for margin both ways */
  landingThrottle: number;
}
export const PROFILES: Record<SiteKind, MissionProfile> = {
  pad: { entryAlt: 52_000, entrySpeed: 480, landingThrottle: 0.72 },
  ship: { entryAlt: 58_000, entrySpeed: 780, landingThrottle: 0.72 },
};

/** What guidance believes, all of it from the navigation filter and the vehicle's own reports. */
export interface GuidanceInput {
  t: number;
  /** centre of mass */
  pos: Vec3;
  vel: Vec3;
  q: Quat;
  mass: number;
  prop: number;
  cg: number;
  /** thrust-to-mass ratio actually being delivered over what was expected */
  thrustScale: number;
  /** thrust acceleration being delivered now */
  thrustAcc: Vec3;
  /** engines believed usable */
  engineOk: [boolean, boolean, boolean];
  gimbalOk: [boolean, boolean, boolean];
  /** engines with chamber pressure right now */
  lit: [boolean, boolean, boolean];
  target: Vec3; // surface point, as reported
  targetVel: Vec3;
  /** surface height averaged over the swell, and its motion now */
  footContacts: number;
  forecast: (alt: number) => Vec3;
}

export interface GuidanceCommand {
  phase: Phase;
  /** direction the long axis should point */
  axis: Vec3;
  engines: [boolean, boolean, boolean];
  throttle: number;
  legs: boolean;
}

export interface Prediction {
  /** where the booster comes to rest over the surface if it keeps doing what it's doing */
  point: Vec3;
  time: number;
  /** height at which the landing burn would stop it, relative to the target */
  stopAlt: number;
  path: Vec3[];
}

/** Earth rotation at the landing site; over a two-minute fall Coriolis moves the landing point by hundreds of metres. */
const Om = earthRate(28.5 * DEG);
/** Entry-burn throttle: full, until that would push past 5 g. */
const entryThrottle = (mass: number, engines: number): number => clamp((5 * G0 * mass) / (Math.max(engines, 1) * THRUST_VAC), VEHICLE.minThrottle, 1);
const FOOT_TO_ENGINE = -VEHICLE.footStation;

/**
 * Coarse point-mass flight to the end of a landing burn: optional entry burn, fall, retrograde burn.
 * `ignite` starts the landing burn at once and reports how high it would stop.
 */
export const predict = (
  g: Pick<GuidanceInput, "pos" | "vel" | "mass" | "thrustScale" | "forecast" | "target" | "cg">,
  prof: MissionProfile, opts: { entryBurnEngines: number; landingEngines: number; igniteNow?: boolean; landing?: boolean; path?: boolean },
): Prediction => {
  let p: Vec3 = [...g.pos], v: Vec3 = [...g.vel], m = g.mass, t = 0;
  let entry = opts.entryBurnEngines > 0;
  const zEnd = g.target[2] + FOOT_TO_ENGINE + g.cg;
  const path: Vec3[] = opts.path ? [[...p]] : [];
  let burning = !!opts.igniteNow;
  let delay = burning && !opts.landing ? VEHICLE.startDelay + 0.2 : 0;
  const nominalLevel = prof.landingThrottle;
  for (let i = 0; i < 1200; i++) {
    const alt = altitudeOf(p);
    const air = standardAtmosphere(alt);
    const speed = norm(v);
    let T = 0, mdot = 0;
    if (entry && alt < prof.entryAlt) {
      if (speed < prof.entrySpeed) entry = false;
      else {
        const lvl = entryThrottle(m, opts.entryBurnEngines);
        T = opts.entryBurnEngines * engineThrust(lvl, air.p) * g.thrustScale;
        mdot = opts.entryBurnEngines * MDOT_FULL * lvl;
      }
    }
    if (burning) {
      if (delay > 0) delay -= 0.25;
      else {
        T = opts.landingEngines * engineThrust(nominalLevel, air.p) * g.thrustScale;
        mdot = opts.landingEngines * MDOT_FULL * nominalLevel;
      }
    }
    const dt = burning ? 0.25 : alt > 20_000 ? 1 : 0.5;
    const accel = (pp: Vec3, vv: Vec3): Vec3 => {
      const w = g.forecast(altitudeOf(pp));
      const into = unit(scale(sub(vv, w), -1));
      return add(add(expectedAero(pp, vv, into, T, m, w), addScaled(gravity(pp), cross(Om, vv), -2)), scale(unit(scale(vv, -1)), T / m));
    };
    // Midpoint method
    const a1 = accel(p, v);
    const a2 = accel(addScaled(p, v, dt / 2), addScaled(v, a1, dt / 2));
    const vn = addScaled(v, a2, dt);
    if (burning && T > 0 && (vn[2] >= -2 || dot(vn, v) <= 0)) {
      const f = clamp((-2 - v[2]) / Math.max(vn[2] - v[2], 1e-6), 0, 1);
      p = addScaled(p, v, dt * f * 0.5);
      return { point: p, time: t + dt * f, stopAlt: p[2] - zEnd, path };
    }
    p = addScaled(p, addScaled(v, a2, dt / 2), dt);
    v = vn;
    m -= mdot * dt;
    t += dt;
    if (path.length && i % 2 === 0) path.push([...p]);
    if (!burning && opts.landing !== false && !entry && p[2] < 14_000 + zEnd) {
      // Light the engine when the remaining height is what the burn needs
      const need = burnHeight(v, m, opts.landingEngines, nominalLevel * g.thrustScale, p[2]);
      if (p[2] - zEnd < need) { burning = true; delay = 0; }
    }
    if (p[2] < zEnd - (opts.igniteNow ? 3000 : 0)) break;
  }
  return { point: p, time: t, stopAlt: p[2] - zEnd, path };
};

/** Closed-form height to stop from speed v with constant net deceleration, allowing for some drag. */
const burnHeight = (v: Vec3, m: number, engines: number, level: number, alt: number): number => {
  const s = -v[2];
  const air = standardAtmosphere(alt);
  const drag = 0.5 * air.rho * s * s * VEHICLE.area * 0.35;
  const a = (engines * engineThrust(level, air.p) + drag) / m - G0;
  return a > 1 ? (s * s) / (2 * a) : 1e5;
};

export class Guidance {
  phase: Phase = "coast";
  prof: MissionProfile;
  plan: Plan | null = null;
  planCount = 0;
  planFailures = 0;
  solveMs = 0;
  prediction: Prediction | null = null;
  /** which engines the landing burn uses: the centre, or the outer pair if the centre is lost */
  landingSet: [boolean, boolean, boolean] = [true, false, false];
  miss: Vec3 = [0, 0, 0];
  tgo = 0;
  events: { t: number; text: string }[] = [];
  private lastPredict = -10;
  private lastPlan = -10;
  private steer: Vec3 = [0, 0, 0];
  private entryDone = false;
  private entryStart = 0;
  private legs = false;
  private contactSince = -1;
  private rising = 0;
  private lastStep = 0;
  private dt = 0.1;
  /** engines with thrust at the last step, plans failed in a row, and whether extra engines were called */
  private burning = 0;
  private failStreak = 0;
  private boosted = false;
  private lastVel: { t: number; v: Vec3 } | null = null;
  private push: Vec3 = [0, 0, 0];

  constructor(prof: MissionProfile) {
    this.prof = prof;
  }

  private say(t: number, text: string) {
    this.events.push({ t, text });
  }

  private entryEngines(g: GuidanceInput): [boolean, boolean, boolean] {
    return [g.engineOk[0], g.engineOk[1], g.engineOk[2]];
  }

  /** Pick landing engines: centre if healthy, otherwise the outer pair, otherwise whatever is left. */
  private chooseLandingSet(g: GuidanceInput): [boolean, boolean, boolean] {
    const [c, l, r] = g.engineOk;
    const [gc] = g.gimbalOk;
    if (c && gc) return [true, false, false];
    if (l && r) return [false, true, true];
    if (c) return [true, false, false];
    return [false, l, !l && r];
  }

  /**
   * If one engine can't stop the booster even flat out, light the others; once the extra thrust has
   * done its job and would stop the fall too high, go back to the centre engine.
   */
  private boost(g: GuidanceInput, litN: number, n: number, alt: number, pAmb: number): void {
    const v = -g.vel[2];
    const spare = g.engineOk.filter(Boolean).length > n;
    if (n === 1 && spare && !this.boosted && alt > 120 && this.failStreak >= 2) {
      this.boosted = true;
      this.failStreak = 0;
      this.landingSet = [g.engineOk[0], g.engineOk[1], g.engineOk[2]];
      this.say(g.t, "One engine isn't enough: lighting the outer pair as well");
    } else if (this.boosted && this.landingSet[0] && n === 3 && litN === 3) {
      const one = (engineThrust(0.8, pAmb) * g.thrustScale) / g.mass - G0;
      const need = one > 1 ? (v * v) / (2 * one) : Infinity;
      if (need < alt * 0.93) {
        this.landingSet = [true, false, false];
        this.say(g.t, "Back to one engine");
      }
    }
  }

  step(g: GuidanceInput): GuidanceCommand {
    const dt = clamp(g.t - this.lastStep, 0.01, 0.1);
    this.lastStep = g.t;
    this.dt = dt;
    const alt = g.pos[2] - g.target[2] - FOOT_TO_ENGINE - g.cg; // feet above the surface
    const wind = g.forecast(altitudeOf(g.pos));
    const rel = sub(g.vel, wind);
    const into = unit(scale(rel, -1));
    const air = standardAtmosphere(altitudeOf(g.pos));
    const speed = norm(g.vel);
    const qbar = 0.5 * air.rho * dot(rel, rel);
    let engines: [boolean, boolean, boolean] = [false, false, false];
    let throttle = 0;
    let axis = into;

    if (this.phase === "coast" || this.phase === "entry burn" || this.phase === "glide") {
      if (g.t - this.lastPredict >= (this.phase === "glide" ? 0.2 : 0.4)) this.retarget(g);
    }

    switch (this.phase) {
      case "coast": {
        axis = this.steered(into, 0.22);
        if (altitudeOf(g.pos) < this.prof.entryAlt && !this.entryDone) {
          this.phase = "entry burn";
          this.entryStart = g.t;
          this.say(g.t, `Entry burn: ${this.entryEngines(g).filter(Boolean).length} engines`);
        }
        break;
      }
      case "entry burn": {
        axis = this.steered(into, 0.22);
        engines = this.entryEngines(g);
        throttle = entryThrottle(g.mass, engines.filter(Boolean).length);
        const reserve = 5200;
        const none = !engines.some(Boolean);
        if (speed < this.prof.entrySpeed || g.prop < reserve || none || g.t - this.entryStart > 60) {
          this.phase = "glide";
          this.entryDone = true;
          engines = [false, false, false];
          this.say(g.t, none ? "No engines left for the entry burn" : `Entry burn done at ${speed.toFixed(0)} m/s${g.prop < reserve ? ", stopped early to save landing propellant" : ""}`);
        }
        break;
      }
      case "glide": {
        // Lean the body so its lift pushes toward the target: away from the way it needs to go.
        const slope = qbar * VEHICLE.area * 4.6;
        const maxLean = clamp(420_000 / Math.max(qbar, 1), 2, 11) * DEG;
        const lean = limitNorm(scale(this.steer, -g.mass / Math.max(slope, 1)), qbar > 400 ? maxLean : 0);
        axis = unit(add(into, lean));
        this.landingSet = this.chooseLandingSet(g);
        const n = this.landingSet.filter(Boolean).length;
        if (alt < 14_000 && n > 0) {
          const p = predict(g, this.prof, { entryBurnEngines: 0, landingEngines: n, igniteNow: true });
          if (p.stopAlt < 6 * n) {
            this.phase = "landing burn";
            this.plan = null;
            this.lastPlan = -10;
            this.lastVel = null;
            this.say(g.t, `Landing burn: ${n === 1 ? "one engine" : "two engines"} at ${Math.round(alt)} m, ${speed.toFixed(0)} m/s`);
          }
        }
        break;
      }
      case "landing burn": {
        const want = this.boosted && !this.landingSet.some((e, i) => e && !g.engineOk[i]) ? this.landingSet : this.chooseLandingSet(g);
        // A stuck gimbal is only worth switching away from with height to spare; a dead engine always is
        const mustSwitch = this.landingSet.some((e, i) => e && !g.engineOk[i]);
        const canSwitch = () => predict(g, this.prof, { entryBurnEngines: 0, landingEngines: Math.max(1, want.filter(Boolean).length), igniteNow: true }).stopAlt > 30;
        if (want.some((e, i) => e !== this.landingSet[i]) && (mustSwitch || canSwitch())) {
          this.landingSet = want;
          const n = want.filter(Boolean).length;
          if (n) {
            this.say(g.t, `Switching to the ${n === 2 ? "outer pair" : "remaining engine"}`);
            // Two engines stop the booster much faster, so it may have to fall further first
            this.phase = "glide";
            this.plan = null;
            this.lastPredict = -10;
            return { phase: this.phase, axis: into, engines, throttle, legs: this.legs };
          }
        }
        engines = [...this.landingSet];
        const n = Math.max(1, engines.filter(Boolean).length);
        const litN = engines.filter((e, i) => e && g.lit[i]).length;
        if (litN !== this.burning) { this.burning = litN; this.plan = null; this.lastPlan = -10; }
        if (litN === 0) {
          throttle = this.prof.landingThrottle;
          break; // still spinning up: hold into the wind
        }
        const r = this.descend(g, litN, alt, rel, qbar, air.p);
        axis = r.axis;
        throttle = r.throttle;
        this.tgo = r.tgo;
        if (!this.legs && (r.tgo < 7.5 || alt < 220)) {
          this.legs = true;
          this.say(g.t, "Legs down");
        }
        this.boost(g, litN, n, alt, air.p);
        const vRel = g.vel[2] - g.targetVel[2];
        this.rising = vRel > 0.2 && alt < 25 ? this.rising + dt : 0;
        // Cut just before the engines would stop the fall, since even at the floor they'd lift it off again
        const net = Math.max(norm(g.thrustAcc) - G0, 2);
        const stopping = alt < 2.2 && -vRel / net < 0.17;
        if (g.footContacts >= 1 && this.contactSince < 0) this.contactSince = g.t;
        if (g.footContacts >= 2 || (this.contactSince > 0 && g.t - this.contactSince > 0.12) || this.rising > 0.3 || stopping) {
          this.phase = "shutdown";
          this.say(g.t, "Engine cutoff");
          engines = [false, false, false];
          throttle = 0;
          axis = [0, 0, 1];
        }
        break;
      }
      default:
        axis = [0, 0, 1];
    }
    return { phase: this.phase, axis, engines, throttle, legs: this.legs };
  }

  /** Thrust direction for a burn, tipped by the wanted velocity change. */
  private steered(into: Vec3, max: number): Vec3 {
    if (this.phase === "coast") return into;
    return unit(add(into, limitNorm(this.steer, max)));
  }

  /**
   * Predict where the booster ends up, difference that against small velocity changes, and turn the
   * miss into a steering command.
   */
  private retarget(g: GuidanceInput): void {
    this.lastPredict = g.t;
    const burnLeft = !this.entryDone;
    const n = this.entryEngines(g).filter(Boolean).length;
    const nl = Math.max(1, this.chooseLandingSet(g).filter(Boolean).length);
    const o = { entryBurnEngines: burnLeft ? n : 0, landingEngines: nl };
    const p0 = predict(g, this.prof, { ...o, path: true });
    this.prediction = p0;
    this.tgo = p0.time;
    this.miss = [g.target[0] - p0.point[0], g.target[1] - p0.point[1], 0];
    // Two directions across the velocity
    const vh = unit(g.vel);
    const e1 = unit(cross(vh, Math.abs(vh[1]) < 0.9 ? [0, 1, 0] : [1, 0, 0]));
    const e2 = cross(vh, e1);
    const dv = 4;
    const d1 = predict({ ...g, vel: addScaled(g.vel, e1, dv) }, this.prof, o).point;
    const d2 = predict({ ...g, vel: addScaled(g.vel, e2, dv) }, this.prof, o).point;
    const a = (d1[0] - p0.point[0]) / dv, b = (d2[0] - p0.point[0]) / dv;
    const c = (d1[1] - p0.point[1]) / dv, d = (d2[1] - p0.point[1]) / dv;
    const det = a * d - b * c;
    if (Math.abs(det) < 1e-3) return;
    const k1 = (d * this.miss[0] - b * this.miss[1]) / det, k2 = (-c * this.miss[0] + a * this.miss[1]) / det;
    const need = add(scale(e1, k1), scale(e2, k2)); // velocity change that would null the miss, m/s
    if (this.phase === "glide") {
      // Close it out over a fraction of the time left
      this.steer = scale(need, 1 / clamp(p0.time / 8, 2, 5));
    } else {
      const left = Math.max(norm(g.vel) - this.prof.entrySpeed, 60);
      this.steer = scale(need, 1.6 / left);
    }
  }

  /** Landing burn: replan with the convex solver, track the plan, and turn acceleration into thrust. */
  private descend(g: GuidanceInput, n: number, alt: number, rel: Vec3, qbar: number, pAmb: number) {
    const footOffset = FOOT_TO_ENGINE + g.cg;
    const target: Vec3 = [g.target[0], g.target[1], g.target[2] + footOffset - 0.1];
    const since = this.plan ? g.t - this.plan.t0 : 0;
    const left = this.plan ? this.plan.tf - since : 0;
    const due = !this.plan || (g.t - this.lastPlan >= 1 && left > 2.2);
    if (due) {
      this.lastPlan = g.t;
      const guess = this.plan ? Math.max(left, 1) : Math.max(2 * alt / Math.max(-g.vel[2], 5), 2) * 0.95;
      const t0 = performance.now();
      const ask = {
          pos: g.pos, vel: g.vel, mass: g.mass, cg: g.cg, target,
          targetVel: [g.targetVel[0], g.targetVel[1], -1.6 + 0.6 * g.targetVel[2]],
          engines: n, throttle: [0.43, 0.86], thrustScale: g.thrustScale, lateReserve: 0.08, smoothing: 0.8, thrustNow: norm(g.thrustAcc) / G0,
          maxTilt: 16 * DEG, glideslope: 70 * DEG, wind: g.forecast, unexplained: { acc: this.push, qbar },
      } satisfies DescentRequest;
      const prev = this.plan && left > 1 ? { plan: this.plan, elapsed: since } : null;
      // If no plan keeps the usual margin, try again with everything the engine has
      const plan = planDescent({ ...ask, throttle: [0.43, 0.86], lateReserve: 0.08 }, guess, prev)
        ?? planDescent({ ...ask, throttle: [0.4, 0.99], lateReserve: 0 }, guess, null);
      this.solveMs = performance.now() - t0;
      if (plan) {
        plan.t0 = g.t;
        this.plan = plan;
        this.planCount++;
        this.failStreak = 0;
      } else { this.planFailures++; this.failStreak++; }
    }

    /* Learn the sideways push the model doesn't predict, mostly wind that isn't as forecast */
    const h = altitudeOf(g.pos);
    const wNow = g.forecast(h);
    const into = unit(scale(rel, -1));
    const accNow = norm(g.thrustAcc);
    const split = aeroSplit(h, g.vel, Math.max(accNow, 5) * g.mass, g.mass, wNow, g.cg);
    if (this.lastVel) {
      const seen = sub(scale(sub(g.vel, this.lastVel.v), 1 / (g.t - this.lastVel.t)), gravity(g.pos));
      const nose = qRot(g.q, [0, 0, 1]);
      const lean = sub(nose, scale(into, dot(nose, into)));
      const model = add(add(g.thrustAcc, split.base), scale(lean, -split.slope));
      const k = this.dt / 1.2;
      for (let i = 0; i < 2; i++) this.push[i] += k * (clamp(seen[i] - model[i], -6, 6) - this.push[i]);
    }
    this.lastVel = { t: g.t, v: [...g.vel] };

    let a: Vec3; // wanted acceleration from thrust, before undoing body lift
    let tgo: number;
    let plannedU: Vec3 = [0, 0, 0];
    const p = this.plan;
    if (p && g.t - p.t0 < p.tf) {
      const s = samplePlan(p, g.t - p.t0);
      // The airframe takes most of a second to swing, so ask for the thrust direction early
      const ahead = samplePlan(p, g.t - p.t0 + 0.7).u;
      s.u = [ahead[0], ahead[1], s.u[2]];
      plannedU = s.u;
      tgo = p.tf - (g.t - p.t0);
      const dr = sub(s.pos, g.pos), dv = sub(s.vel, g.vel);
      // Close in, arriving without sideways speed matters more than arriving on the mark
      const near = clamp(1 - alt / 120, 0, 1);
      const kp = 0.35 - 0.2 * near, kd = 1.15 + 0.5 * near;
      a = add(s.u, [kp * dr[0] + kd * dv[0], kp * dr[1] + kd * dv[1], 0.9 * dr[2] + 1.8 * dv[2]]);
    } else {
      // Past the plan, or never had one: constant-deceleration stop, and null the sideways drift
      const vz = Math.min(g.vel[2] - g.targetVel[2], -0.1);
      const h = Math.max(alt, 0.5);
      tgo = alt > 1 ? (2 * h) / Math.max(-vz + 1.5, 1) : 0;
      const stop = alt > 3 ? (vz * vz - 2) / (2 * h) : 1.5 * (-1.5 - vz);
      const T = clamp(tgo, 1.5, 10);
      a = [
        (6 * (target[0] - g.pos[0])) / (T * T) - (4 * (g.vel[0] - g.targetVel[0])) / T,
        (6 * (target[1] - g.pos[1])) / (T * T) - (4 * (g.vel[1] - g.targetVel[1])) / T,
        G0 + stop,
      ];
      a = [clamp(a[0], -4, 4), clamp(a[1], -4, 4), a[2]];
    }

    if (alt < 150 && tgo < 3.6) {
      // Final seconds: stop chasing the mark and arrive without sideways speed, holding against the wind
      const fade = clamp(tgo / 2.5, 0, 1);
      const drift = limitNorm([0.3 * (target[0] - g.pos[0]), 0.3 * (target[1] - g.pos[1]), 0], 2.5 * fade);
      for (let i = 0; i < 2; i++) a[i] = 0.95 * (g.targetVel[i] + drift[i] - g.vel[i]) - split.base[i] - this.push[i];
      plannedU = [a[0], a[1], plannedU[2]];
    }

    // Undo the lift that leaning makes: only (1 - κ) of the sideways thrust survives it.
    const uz = Math.max(a[2], 4);
    const feedback = sub(a, plannedU);
    const kappa = split.slope / Math.max(uz, 5);
    const gain = clamp((1 - kappa) / Math.max((1 - kappa) ** 2, 0.25), -1.2, 2);
    const fbLat = sub(feedback, scale(into, dot(feedback, into)));
    const fbAx = scale(into, dot(feedback, into));
    let u = add(plannedU, add(fbAx, scale(fbLat, gain)));

    // Near the ground stay upright whatever the position error
    const maxLean = alt < 8 ? 4 * DEG : alt < 60 ? 9 * DEG : 18 * DEG;
    const lateral = Math.hypot(u[0], u[1]);
    const cap = Math.max(u[2], 6) * Math.tan(maxLean + (qbar > 3000 ? Math.acos(clamp(into[2], -1, 1)) : 0));
    if (lateral > cap) u = [(u[0] * cap) / lateral, (u[1] * cap) / lateral, u[2]];
    const axis = unit([u[0], u[1], Math.max(u[2], 3)]);

    // Throttle for the vertical acceleration wanted, at the lean the vehicle really has
    const up = Math.max(qRot(g.q, [0, 0, 1])[2], 0.6);
    const thrust = (g.mass * Math.max(u[2], 0)) / up / g.thrustScale;
    const throttle = clamp((thrust / n + EXIT_AREA * pAmb) / THRUST_VAC, VEHICLE.minThrottle, 1);
    return { axis, throttle, tgo };
  }
}

/** Lateral offset of the thrust line, for flying with an unbalanced set of engines. */
export const thrustCentroid = (engines: readonly boolean[]): Vec3 => {
  let c: Vec3 = [0, 0, 0], n = 0;
  engines.forEach((e, i) => { if (e) { c = add(c, ENGINE_POS[i]); n++; } });
  return n ? scale(c, 1 / n) : c;
};
