import {
  add, clamp, cross, DEG, dot, norm, qExp, qLog, qConj, qMul, qNormalize, qRot, scale, sub, tiltOf, unit, attitudeFor, addScaled, matVec, qToMat,
  type Quat, type Vec3,
} from "./math.ts";
import {
  altitudeOf, gustsAt, LandingSite, meanWind, standardAtmosphere, Turbulence,
  type DeckState, type Gust, type SiteKind, type WindConfig,
} from "./environment.ts";
import { Rng } from "./rng.ts";
import { emptyLoads, footBody, NOMINAL_TRUTH, rk4, type Actuation, type BodyState, type Loads, type TruthParams, type Vec2 } from "./dynamics.ts";
import { engineThrust, massProps, MDOT_FULL, VEHICLE } from "./vehicle.ts";
import { pointState, SENSOR, Sensors } from "./sensors.ts";
import { Ekf, type NavState } from "./ekf.ts";
import { Guidance, predict, PROFILES, type GuidanceCommand, type GuidanceInput, type Phase } from "./guidance.ts";
import { Controller } from "./control.ts";
import { expectedAero } from "./descent.ts";

export type FailureKind =
  | "engineOut" | "thrustLoss" | "gimbalStuck" | "finsStuck" | "gpsLoss" | "radarLoss" | "imuFault" | "windShear";

export interface Scenario {
  seed: number;
  site: SiteKind;
  /** 0 calm, 1 the reference sea */
  seaState: number;
  wind: WindConfig;
  /** scales every random dispersion; 0 flies the nominal vehicle on the nominal day */
  dispersion: number;
  /** failures that fire on their own at a given time */
  failures?: { kind: FailureKind; t: number }[];
  /** or when the booster first falls below a height above the surface */
  failuresAt?: { kind: FailureKind; alt: number }[];
}

export const defaultScenario = (site: SiteKind = "pad", seed = 1): Scenario => ({
  seed, site, seaState: 1, dispersion: 1,
  wind: { surfaceSpeed: 5, heading: 0.6, jetSpeed: 28, jetHeading: 0.2, turbulence: 1 },
});

export interface Outcome {
  success: boolean;
  /** one plain sentence */
  text: string;
  cause: "landed" | "hard landing" | "tipped over" | "missed the deck" | "impact" | "leg collapse" | "timeout" | "broke up";
  /** first contact, relative to the surface */
  vz: number;
  vh: number;
  tilt: number;
  /** offset from the centre of the pad or deck, m */
  offset: [number, number];
  miss: number;
  propLeft: number;
  t: number;
}

/** One recorded instant, for the plots, replay and 3D view. */
export interface Frame {
  t: number;
  phase: Phase;
  pos: Vec3; vel: Vec3; q: Quat; omega: Vec3;
  ePos: Vec3; eVel: Vec3; eQ: Quat;
  sPos: Vec3; sVel: Vec3; sAtt: Vec3; // one-sigma, from the filter covariance
  gps: Vec3 | null;
  radar: number | null;
  mass: number; prop: number;
  level: [number, number, number];
  gimbal: [number, number][];
  fins: [number, number, number, number];
  rcs: Vec3;
  legs: number;
  mach: number; qbar: number; alpha: number; gload: number; heat: number;
  thrust: number;
  alt: number; // feet above the surface below the target
  deck: DeckState;
  wind: Vec3;
  nis: number;
  miss: Vec3;
  tgo: number;
  tiltCmd: number;
}

const DT = 0.01;
/** Airframe limit on q·α. Falcon-class estimate; exceeding it breaks the booster up. */
export const QALPHA_LIMIT = 2.2e6; // Pa·deg

export class Flight {
  readonly sc: Scenario;
  t = 0;
  s: BodyState;
  tp: TruthParams;
  site: LandingSite;
  deck: DeckState;
  sensors: Sensors;
  ekf: Ekf;
  guidance: Guidance;
  control = new Controller();
  loads: Loads = emptyLoads();
  cmd: GuidanceCommand;
  act: Actuation = {
    level: [0, 0, 0], gimbal: [[0, 0], [0, 0], [0, 0]], fins: [0, 0, 0, 0], rcs: [0, 0, 0], legs: 0,
  };
  outcome: Outcome | null = null;
  frames: Frame[] = [];
  events: { t: number; text: string; kind: "info" | "fault" | "end" }[] = [];
  record = true;
  /** truth of failures */
  dead: [boolean, boolean, boolean] = [false, false, false];
  thrustFactor = 1;
  gimbalStuck: [boolean, boolean, boolean] = [false, false, false];
  finsStuck = false;
  gusts: Gust[] = [];
  /** flight computer's knowledge of failures */
  engineOk: [boolean, boolean, boolean] = [true, true, true];
  gimbalOk: [boolean, boolean, boolean] = [true, true, true];
  finsOk = true;
  thrustScale = 1;
  massEst: number;
  propEst: number;
  peak = { qbar: 0, heat: 0, gload: 0, qalpha: 0, alpha: 0 };
  contact: { vz: number; vh: number; tilt: number; t: number } | null = null;

  private rngTurb: Rng;
  private rngMisc: Rng;
  private turb: Turbulence;
  private wind: Vec3 = [0, 0, 0];
  private engineTimer: [number, number, number] = [0, 0, 0];
  private engineBad: [number, number, number] = [0, 0, 0];
  private gimbalBad: [number, number, number] = [0, 0, 0];
  private finsBad = 0;
  private startDelay: number;
  private tick = 0;
  private lastGps: Vec3 | null = null;
  private lastRadar: number | null = null;
  private pendingFailures: { kind: FailureKind; t?: number; alt?: number }[];
  private forecastScale: number;
  private settle = 0;
  private lastEventCount = 0;
  private finCmd: [number, number, number, number] = [0, 0, 0, 0];
  private gimCmd: [Vec2, Vec2, Vec2] = [[0, 0], [0, 0], [0, 0]];
  private rcsCmd: Vec3 = [0, 0, 0];
  private stackedLegs = 0;
  private levelModel = 0;
  private gimbalModel: [Vec2, Vec2, Vec2] = [[0, 0], [0, 0], [0, 0]];
  private deckReport: { pos: Vec3; vel: Vec3 } = { pos: [0, 0, 0], vel: [0, 0, 0] };

  constructor(sc: Scenario) {
    this.sc = sc;
    const d = sc.dispersion;
    const rng = new Rng(sc.seed, 0);
    this.rngTurb = new Rng(sc.seed, 1);
    this.rngMisc = new Rng(sc.seed, 2);
    this.site = new LandingSite(sc.site, sc.seaState, new Rng(sc.seed, 3));
    this.deck = this.site.at(0);
    this.tp = {
      ...NOMINAL_TRUTH,
      dryMass: VEHICLE.dryMass * (1 + rng.gauss(0.01 * d)),
      thrustScale: 1 + rng.gauss(0.012 * d),
      dragScale: 1 + rng.gauss(0.05 * d),
      finScale: 1 + rng.gauss(0.08 * d),
      rhoScale: 1 + rng.gauss(0.03 * d),
      cgOffset: [rng.gauss(0.03 * d), rng.gauss(0.03 * d)],
      gimbalBias: [rng.gauss(0.1 * DEG * d), rng.gauss(0.1 * DEG * d)],
    };
    this.startDelay = VEHICLE.startDelay + rng.gauss(0.08 * d);
    this.forecastScale = 1 + rng.gauss(0.2 * d);
    this.wind = meanWind(sc.wind, 60_000);
    this.turb = new Turbulence(sc.wind, this.rngTurb);
    this.pendingFailures = [...(sc.failures ?? []), ...(sc.failuresAt ?? [])];

    /* Entry state: falling back from a lofted trajectory. The nominal start is placed so that the
       nominal vehicle, flown by the onboard predictor, comes down on the target. */
    const ship = sc.site === "ship";
    const v0: Vec3 = ship ? [1500, 60, -980] : [-330, -45, -860];
    const h0 = ship ? 70_000 : 66_000;
    const prop0 = ship ? 32_500 : 21_500;
    const start = nominalStart(sc.site, h0, v0, prop0);
    const pos = add(start, [rng.gauss(250 * d), rng.gauss(250 * d), rng.gauss(150 * d)]);
    const vel = add(v0, rng.gauss3(4 * d));
    const prop = prop0 * (1 + rng.gauss(0.01 * d));
    const mis: Vec3 = d ? [rng.gauss(3 * DEG * d), rng.gauss(3 * DEG * d), rng.gauss(2 * DEG * d)] : [0, 0, 0];
    this.s = {
      pos, vel, q: qNormalize(qMul(attitudeFor(unit(scale(vel, -1))), qExp(mis))),
      omega: rng.gauss3(0.2 * DEG * d), prop,
    };
    this.massEst = VEHICLE.dryMass + prop0;
    this.propEst = prop0;

    this.sensors = new Sensors(new Rng(sc.seed, 4), this.tp, this.site);
    const imu = pointState(this.s, this.tp, VEHICLE.imuStation);
    const I = SENSOR.init;
    const nav: NavState = {
      pos: add(imu.pos, rng.gauss3(I.pos)), vel: add(imu.vel, rng.gauss3(I.vel)),
      q: qNormalize(qMul(this.s.q, qExp(rng.gauss3(I.att)))),
      bg: [0, 0, 0], ba: [0, 0, 0], gpsBias: [0, 0, 0], surfaceErr: 0, omega: [...this.s.omega], acc: [0, 0, 0],
    };
    this.ekf = new Ekf(nav, this.tp.latitude, SENSOR.survey[sc.site]);
    this.guidance = new Guidance(PROFILES[sc.site]);
    this.cmd = { phase: "coast", axis: qRot(this.s.q, [0, 0, 1]), engines: [false, false, false], throttle: 0, legs: false };
    this.readDeck();
    this.say("Falling from " + (h0 / 1000).toFixed(0) + " km, engines first", "info");
  }

  private say(text: string, kind: "info" | "fault" | "end" = "info") {
    this.events.push({ t: this.t, text, kind });
  }

  /** The surface position the flight computer is told: survey for a pad, radio broadcast for a ship. */
  private readDeck() {
    const r = this.rngMisc;
    const d = this.deck;
    const ship = this.sc.site === "ship";
    const n = ship ? 1 : 0;
    this.deckReport = {
      pos: [d.pos[0] + n * r.gauss(0.25), d.pos[1] + n * r.gauss(0.25), d.pos[2] + this.sensors.surveyError + n * r.gauss(0.05)],
      vel: [d.vel[0] + n * r.gauss(0.03), d.vel[1] + n * r.gauss(0.03), d.vel[2] + n * r.gauss(0.03)],
    };
  }

  /** Winds the flight computer expects: the right shape, the wrong strength. */
  forecast = (alt: number): Vec3 => scale(meanWind(this.sc.wind, alt), this.forecastScale);

  /** Trigger a failure now. Sensor failures can be cleared again with `repair`. */
  fail(kind: FailureKind): void {
    const lit = this.act.level.map((l) => l > 0.05);
    switch (kind) {
      case "engineOut": {
        // The centre engine if it's burning or nothing is, else whichever is
        const i = lit[0] || !lit.some(Boolean) ? (this.dead[0] ? (this.dead[1] ? 2 : 1) : 0) : lit[1] ? 1 : 2;
        this.dead[i] = true;
        this.say(`${["Centre", "Left", "Right"][i]} engine out`, "fault");
        break;
      }
      case "thrustLoss":
        this.thrustFactor = 0.75;
        this.say("All engines down to 75% thrust", "fault");
        break;
      case "gimbalStuck": {
        const i = this.act.level[0] > 0.05 || !lit.some(Boolean) ? 0 : 1;
        this.gimbalStuck[i] = true;
        this.say(`${["Centre", "Left", "Right"][i]} engine gimbal stuck`, "fault");
        break;
      }
      case "finsStuck":
        this.finsStuck = true;
        this.say("Grid fins lost hydraulics and froze", "fault");
        break;
      case "gpsLoss": this.sensors.health.gps = false; this.say("GPS lost", "fault"); break;
      case "radarLoss": this.sensors.health.radar = false; this.say("Radar altimeter lost", "fault"); break;
      case "imuFault": this.sensors.health.imu = false; this.say("IMU fault: gyro bias jump and 25× noise", "fault"); break;
      case "windShear": {
        const a = this.rngMisc.range(0, 2 * Math.PI);
        const alt = altitudeOf(this.s.pos);
        const v = alt > 3000 ? 35 : 16;
        this.gusts.push({ t0: this.t, rise: 1.2, hold: alt > 3000 ? 6 : 4, vector: [v * Math.cos(a), v * Math.sin(a), 0] });
        this.say(`Wind shear: ${v} m/s`, "fault");
        break;
      }
    }
  }
  repair(kind: "gpsLoss" | "radarLoss" | "imuFault"): void {
    const k = ({ gpsLoss: "gps", radarLoss: "radar", imuFault: "imu" } as const)[kind];
    this.sensors.health[k] = true;
    this.say(`${{ gps: "GPS", radar: "Radar altimeter", imu: "IMU" }[k]} back`, "info");
  }

  /** Centre-of-mass state as the flight computer sees it, moved from the IMU by the known lever arm. */
  navCg(): { pos: Vec3; vel: Vec3; q: Quat; cg: number } {
    const x = this.ekf.x;
    const mp = massProps(this.propEst);
    const r: Vec3 = [0, 0, mp.cg - VEHICLE.imuStation];
    return { pos: add(x.pos, qRot(x.q, r)), vel: add(x.vel, qRot(x.q, cross(x.omega, r))), q: x.q, cg: mp.cg };
  }

  /** Height of the lowest foot above the surface at the target. */
  height(): number {
    const cg = this.loads.mp.cg;
    let low = Infinity;
    for (let i = 0; i < 4; i++) {
      const p = add(this.s.pos, qRot(this.s.q, sub(footBody(i), [0, 0, cg])));
      low = Math.min(low, p[2] - this.site.surface(this.deck, p[0], p[1]).z);
    }
    return low;
  }

  step(): void {
    if (this.outcome) return;
    const near = this.s.pos[2] < 40;

    /* scheduled failures */
    if (this.pendingFailures.length) {
      const h = this.s.pos[2];
      this.pendingFailures = this.pendingFailures.filter((f) => {
        const go = f.t !== undefined ? this.t >= f.t : h <= (f.alt ?? -1);
        if (go) this.fail(f.kind);
        return !go;
      });
    }

    /* flight computer: guidance 10 Hz, or 50 Hz close to the ground; control 50 Hz */
    const nav = this.navCg();
    const alt = altitudeOf(nav.pos);
    const air = standardAtmosphere(alt);
    if (this.tick % (nav.pos[2] < 90 ? 2 : 10) === 0) {
      const contacts = this.loads.legForce.filter((f) => f > 2e4).length;
      const input: GuidanceInput = {
        t: this.t, pos: nav.pos, vel: nav.vel, q: nav.q, cg: nav.cg, mass: this.massEst, prop: this.propEst,
        thrustScale: this.thrustScale, thrustAcc: scale(qRot(nav.q, [0, 0, 1]), (this.thrustScale * this.act.level.reduce((a, l) => a + engineThrust(l, air.p), 0)) / this.massEst), engineOk: this.engineOk, gimbalOk: this.gimbalOk,
        lit: this.act.level.map((l) => l > 0.3) as [boolean, boolean, boolean],
        target: add(this.deckReport.pos, [0, 0, this.ekf.x.surfaceErr]), targetVel: this.deckReport.vel,
        footContacts: contacts, forecast: this.forecast,
      };
      this.cmd = this.guidance.step(input);
      const ev = this.guidance.events;
      for (; this.lastEventCount < ev.length; this.lastEventCount++) this.say(ev[this.lastEventCount].text);
    } else if (near && this.cmd.phase === "landing burn" && this.loads.legForce.filter((f) => f > 2e4).length >= 2) {
      // Leg switches cut the engine without waiting for the next guidance cycle
      this.cmd = { ...this.cmd, phase: "shutdown", engines: [false, false, false], throttle: 0 };
      if (this.guidance.phase !== "shutdown") { this.guidance.phase = "shutdown"; this.say("Engine cutoff"); }
    }
    if (this.tick % 2 === 0) {
      const w = this.forecast(alt);
      const rel = sub(nav.vel, w);
      const sp = norm(rel);
      const out = this.control.step({
        dt: 2 * DT, q: nav.q, omega: this.ekf.x.omega, axis: this.cmd.axis, mp: massProps(this.propEst),
        qbar: 0.5 * air.rho * sp * sp, mach: sp / air.a,
        thrust: this.act.level.map((l) => engineThrust(l, air.p)) as [number, number, number],
        gimbalOk: this.gimbalOk, gimbalMeasured: this.act.gimbal, finsOk: this.finsOk, finsMeasured: this.act.fins,
        grounded: this.cmd.phase === "shutdown" && this.loads.legForce.some((f) => f > 0),
      });
      this.gimCmd = out.gimbal;
      this.finCmd = out.fins;
      this.rcsCmd = out.rcs;
    }
    this.actuators();

    /* truth */
    this.deck = this.site.at(this.t);
    const h = altitudeOf(this.s.pos);
    const rel = norm(sub(this.s.vel, this.wind));
    this.wind = add(add(meanWind(this.sc.wind, h), this.turb.step(DT, rel, h)), gustsAt(this.gusts, this.t));
    const before = this.s;
    const sub_ = near && this.act.legs > 0.95 ? 5 : 1;
    let s = this.s;
    for (let i = 0; i < sub_; i++) {
      const deck = i ? this.site.at(this.t + (i * DT) / sub_) : this.deck;
      s = rk4(s, this.act, this.wind, this.tp, this.site, deck, DT / sub_, i === 0 ? this.loads : undefined);
    }
    this.s = s;
    this.t += DT;
    this.tick++;

    /* sensors and filter */
    const imu = this.sensors.imu(before, this.s, DT);
    this.ekf.predict(imu, DT);
    if (this.tick % (100 / SENSOR.gpsRate) === 0) {
      const z = this.sensors.gps(this.s, this.t);
      this.lastGps = z ? z.pos : null;
      if (z) this.ekf.updateGps(z);
    }
    if (this.tick % (100 / SENSOR.radarRate) === 0) {
      const z = this.sensors.radar(this.s, this.site, this.deck, this.loads.thrustTotal > 0);
      this.lastRadar = z;
      if (z !== null && this.beamOnTarget()) this.ekf.updateRadar(z, this.deckReport.pos[2]);
    }
    if (this.tick % 10 === 0) this.readDeck();
    this.estimateThrust(imu.acc);

    /* loads and limits */
    const A = this.loads.aero;
    const qa = A.qbar * Math.min(A.alpha, Math.PI - A.alpha) / DEG;
    const heat = 1.7415e-4 * Math.sqrt(Math.max(this.loads.air.rho, 0) / 1.0) * rel ** 3 / 1e4; // Sutton-Graves, W/cm²
    this.peak.qbar = Math.max(this.peak.qbar, A.qbar);
    this.peak.heat = Math.max(this.peak.heat, heat);
    this.peak.qalpha = Math.max(this.peak.qalpha, qa);
    this.peak.gload = Math.max(this.peak.gload, norm(imu.acc) / 9.80665);
    if (qa > QALPHA_LIMIT) this.end("broke up", `Broke up: ${(A.alpha / DEG).toFixed(0)}° off the airflow at ${(A.qbar / 1000).toFixed(0)} kPa`);
    this.checkGround();
    if (!this.outcome && this.t > 420) this.end("timeout", "Ran out of time");
    if (this.record && (this.tick % 5 === 0 || this.outcome)) this.frames.push(this.snapshot(heat, norm(imu.acc) / 9.80665));
  }

  private actuators(): void {
    const V = VEHICLE, a = this.act;
    for (let i = 0; i < 3; i++) {
      const want = this.cmd.engines[i] && this.s.prop > 0 && !this.dead[i];
      // Chamber
      if (want) this.engineTimer[i] += DT;
      else this.engineTimer[i] = 0;
      const lit = want && this.engineTimer[i] > this.startDelay;
      const target = lit ? clamp(this.cmd.throttle, V.minThrottle, 1) * this.thrustFactor : 0;
      const tau = target > a.level[i] || lit ? V.engineLag : V.shutdownLag;
      a.level[i] += (target - a.level[i]) * (1 - Math.exp(-DT / tau));
      if (a.level[i] < 0.02 && !lit) a.level[i] = 0;
      // Gimbal
      if (!this.gimbalStuck[i]) for (let k = 0; k < 2; k++) {
        const r = clamp((this.gimCmd[i][k] - a.gimbal[i][k]) / V.gimbalLag, -V.gimbalRate, V.gimbalRate);
        a.gimbal[i][k] = clamp(a.gimbal[i][k] + r * DT, -V.gimbalMax, V.gimbalMax);
      }
      // Fault detection: chamber pressure or gimbal position not following the command
      if (this.cmd.engines[i] && this.engineTimer[i] + (this.dead[i] ? 9 : 0) > V.startDelay + 0.6 && a.level[i] < 0.25) {
        if ((this.engineBad[i] += DT) > 0.15 && this.engineOk[i]) { this.engineOk[i] = false; this.say("Flight computer: engine failure detected"); }
      } else this.engineBad[i] = 0;
      // Compare the gimbal with a model of a healthy one, so ordinary slewing isn't mistaken for a fault
      for (let k = 0; k < 2; k++) {
        const m = this.gimbalModel[i];
        m[k] = clamp(m[k] + clamp((this.gimCmd[i][k] - m[k]) / V.gimbalLag, -V.gimbalRate, V.gimbalRate) * DT, -V.gimbalMax, V.gimbalMax);
      }
      const ge = Math.hypot(this.gimbalModel[i][0] - a.gimbal[i][0], this.gimbalModel[i][1] - a.gimbal[i][1]);
      if (a.level[i] > 0.2 && ge > 0.6 * DEG) {
        if ((this.gimbalBad[i] += DT) > 0.2 && this.gimbalOk[i]) { this.gimbalOk[i] = false; this.say("Flight computer: gimbal not responding"); }
      } else this.gimbalBad[i] = 0;
    }
    if (!this.finsStuck) for (let i = 0; i < 4; i++) {
      const r = clamp((this.finCmd[i] - a.fins[i]) / V.finLag, -V.finRate, V.finRate);
      a.fins[i] = clamp(a.fins[i] + r * DT, -V.finMax, V.finMax);
    }
    const fe = Math.max(...this.finCmd.map((c, i) => Math.abs(c - a.fins[i])));
    if (this.finsOk && fe > 3 * DEG && this.finsStuck) {
      if ((this.finsBad += DT) > 0.4) { this.finsOk = false; this.say("Flight computer: grid fins not responding"); }
    } else this.finsBad = 0;
    a.rcs = this.rcsCmd;
    if (this.cmd.legs) this.stackedLegs = Math.min(1, this.stackedLegs + DT / 2.2);
    a.legs = this.stackedLegs;
  }

  /** Only trust the radar as height over the target when the beam should land well inside the deck. */
  private beamOnTarget(): boolean {
    if (this.sc.site === "pad") return true;
    const x = this.ekf.x;
    const down = matVec(qToMat(x.q), [0, 0, -1]);
    const p = add(x.pos, scale(down, VEHICLE.imuStation));
    const r = (p[2] - this.deckReport.pos[2]) / Math.max(-down[2], 0.5);
    const hit = addScaled(p, down, r);
    const pad = 3 * Math.max(this.ekf.sigma(0), this.ekf.sigma(1)) + 3 * r * this.ekf.sigma(6) + 1;
    return Math.abs(hit[0] - this.deckReport.pos[0]) < this.site.half[0] - pad && Math.abs(hit[1] - this.deckReport.pos[1]) < this.site.half[1] - pad;
  }

  /** Mass bookkeeping, and the ratio of felt to expected thrust acceleration. */
  private estimateThrust(acc: Vec3): void {
    const mdot = this.act.level.reduce((a, l) => a + l, 0) * MDOT_FULL;
    this.propEst = Math.max(0, this.propEst - mdot * DT);
    this.massEst = VEHICLE.dryMass + this.propEst;
    const nav = this.navCg();
    const air = standardAtmosphere(altitudeOf(nav.pos));
    // Commanded, not measured, chamber level: a weak engine must show up as a low ratio
    this.levelModel += (this.cmd.throttle - this.levelModel) * (1 - Math.exp(-DT / VEHICLE.engineLag));
    let T = 0, steady = true;
    for (let i = 0; i < 3; i++) {
      if (!this.cmd.engines[i] || !this.engineOk[i]) continue;
      if (this.engineTimer[i] < this.startDelay + 1) steady = false;
      T += engineThrust(this.levelModel, air.p);
    }
    if (T < 1e5 || !steady) return;
    const axis = qRot(nav.q, [0, 0, 1]);
    const drag = dot(expectedAero(nav.pos, nav.vel, axis, T, this.massEst, this.forecast(altitudeOf(nav.pos))), axis);
    const ratio = ((acc[2] - this.ekf.x.ba[2] - drag) * this.massEst) / T;
    this.thrustScale = clamp(this.thrustScale + (DT / 0.8) * (ratio - this.thrustScale), 0.4, 1.12);
  }

  private end(cause: Outcome["cause"], text: string): void {
    const c = this.contact;
    const p = this.basePoint();
    const off: [number, number] = [p[0] - this.deck.pos[0], p[1] - this.deck.pos[1]];
    this.outcome = {
      success: cause === "landed", cause, text, offset: off, miss: Math.hypot(...off), t: this.t, propLeft: this.s.prop,
      vz: c ? c.vz : this.s.vel[2], vh: c ? c.vh : Math.hypot(this.s.vel[0], this.s.vel[1]), tilt: c ? c.tilt : tiltOf(this.s.q),
    };
    this.say(text, "end");
  }
  private basePoint(): Vec3 {
    return add(this.s.pos, qRot(this.s.q, [0, 0, VEHICLE.footStation - this.loads.mp.cg]));
  }

  private checkGround(): void {
    if (this.s.pos[2] > 60) return;
    const mp = massProps(this.s.prop, this.tp.dryMass);
    const tilt = tiltOf(this.s.q);
    const L = this.loads;
    const touching = L.legForce.filter((f) => f > 0).length;
    if (touching && !this.contact) {
      const base = this.basePoint();
      const sf = this.site.surface(this.deck, base[0], base[1]);
      const foot = cross(this.s.omega, [0, 0, VEHICLE.footStation - mp.cg]);
      const v = sub(add(this.s.vel, qRot(this.s.q, foot)), sf.vel);
      this.contact = { vz: v[2], vh: Math.hypot(v[0], v[1]), tilt, t: this.t };
      this.say(`Touchdown at ${Math.abs(v[2]).toFixed(1)} m/s`, "info");
      if (this.sc.site === "ship" && !sf.onDeck) return this.end("missed the deck", `Came down in the water, ${Math.hypot(base[0] - this.deck.pos[0], base[1] - this.deck.pos[1]).toFixed(0)} m from the ship's centre`);
    }
    const speed = Math.abs(this.contact?.vz ?? this.s.vel[2]);
    const fin = this.s.prop <= 0 ? " with the tanks dry" : "";
    // Airframe touching the surface anywhere
    for (const z of [-1.5, VEHICLE.length]) for (const [x, y] of [[1.8, 0], [-1.8, 0], [0, 1.8], [0, -1.8]]) {
      const p = add(this.s.pos, qRot(this.s.q, [x, y, z - mp.cg]));
      const sf = this.site.surface(this.deck, p[0], p[1]);
      if (p[2] < sf.z) {
        if (!sf.onDeck && this.sc.site === "ship" && !this.contact) return this.end("missed the deck", `Hit the water at ${norm(this.s.vel).toFixed(0)} m/s${fin}`);
        if (tilt > 25 * DEG && this.contact) return this.end("tipped over", `Tipped over after touching down at ${speed.toFixed(1)} m/s`);
        return this.end("impact", `Hit the ${this.sc.site === "ship" ? "deck" : "ground"} at ${norm(this.s.vel).toFixed(0)} m/s${fin}`);
      }
    }
    if (Math.max(...L.legPen) > VEHICLE.legStroke) return this.end("leg collapse", `A leg collapsed: touched down at ${speed.toFixed(1)} m/s${fin}`);
    if (tilt > 50 * DEG && this.contact) return this.end("tipped over", `Tipped over after touching down at ${speed.toFixed(1)} m/s`);
    if (touching >= 3 && this.loads.thrustTotal === 0) {
      const vr = sub(this.s.vel, this.deck.vel);
      if (Math.hypot(vr[0], vr[1]) < 0.4 && Math.abs(vr[2]) < 0.5 && norm(this.s.omega) < 2.5 * DEG) this.settle += DT;
      else this.settle = 0;
      if (this.settle > 2.5) {
        const base = this.basePoint();
        const sf = [0, 1, 2, 3].map((i) => add(this.s.pos, qRot(this.s.q, sub(footBody(i), [0, 0, mp.cg])))).every((p) => this.site.surface(this.deck, p[0], p[1]).onDeck);
        const miss = Math.hypot(base[0] - this.deck.pos[0], base[1] - this.deck.pos[1]);
        if (sf) this.end("landed", `Landed ${miss.toFixed(1)} m from centre at ${speed.toFixed(1)} m/s`);
        else this.end("missed the deck", `Upright, but ${miss.toFixed(0)} m from centre and off the ${this.sc.site === "ship" ? "deck" : "pad"}`);
      }
    }
  }

  private snapshot(heat: number, gload: number): Frame {
    const L = this.loads, a = this.act, n = this.navCg(), k = this.ekf;
    return {
      t: this.t, phase: this.cmd.phase, pos: [...this.s.pos], vel: [...this.s.vel], q: [...this.s.q], omega: [...this.s.omega],
      ePos: n.pos, eVel: n.vel, eQ: [...n.q] as Quat,
      sPos: [k.sigma(0), k.sigma(1), k.sigma(2)], sVel: [k.sigma(3), k.sigma(4), k.sigma(5)], sAtt: [k.sigma(6), k.sigma(7), k.sigma(8)],
      gps: this.lastGps, radar: this.lastRadar, mass: L.mp.mass, prop: this.s.prop,
      level: [...a.level], gimbal: a.gimbal.map((g) => [g[0], g[1]] as [number, number]), fins: [...a.fins], rcs: [...a.rcs], legs: a.legs,
      mach: L.aero.mach, qbar: L.aero.qbar, alpha: L.aero.alpha, gload, heat, thrust: L.thrustTotal, alt: this.height(),
      deck: this.deck, wind: [...this.wind], nis: k.gpsInfo.nis, miss: this.guidance.miss, tgo: this.guidance.tgo,
      tiltCmd: Math.acos(clamp(dot(unit(this.cmd.axis), qRot(this.s.q, [0, 0, 1])), -1, 1)),
    };
  }

  /** Error of the filter against truth, in its own 19-state coordinates (the first 9 are used in tests). */
  navError(): number[] {
    const tr = pointState(this.s, this.tp, VEHICLE.imuStation), x = this.ekf.x;
    const th = qLog(qMul(qConj(x.q), this.s.q));
    return [...sub(tr.pos, x.pos), ...sub(tr.vel, x.vel), ...th];
  }

  run(maxT = 420): Outcome {
    while (!this.outcome && this.t < maxT) this.step();
    if (!this.outcome) this.end("timeout", "Ran out of time");
    return this.outcome!;
  }
}

const startCache = new Map<string, Vec3>();
const nominalStart = (site: SiteKind, h0: number, v0: Vec3, prop0: number): Vec3 => {
  const c = startCache.get(site);
  if (c) return [...c];
  let p: Vec3 = [0, 0, h0];
  for (let i = 0; i < 4; i++) {
    const r = predict(
      { pos: p, vel: v0, mass: VEHICLE.dryMass + prop0, thrustScale: 1, forecast: () => [0, 0, 0], target: [0, 0, 0], cg: 15 },
      PROFILES[site], { entryBurnEngines: 3, landingEngines: 1 },
    );
    p = [p[0] - r.point[0], p[1] - r.point[1], p[2]];
    // Keep the height above the curved Earth the same as the start moves downrange
    p[2] += h0 - altitudeOf(p);
  }
  startCache.set(site, p);
  return [...p];
};

