import { add, addScaled, cross, DEG, matVec, qConj, qExp, qLog, qMul, qRot, qRotInv, qToMat, scale, sub, tiltOf, type Vec3 } from "./math.ts";
import { earthRate, gravity, type DeckState, type LandingSite } from "./environment.ts";
import type { BodyState, TruthParams } from "./dynamics.ts";
import { massProps, VEHICLE } from "./vehicle.ts";
import { Rng } from "./rng.ts";

/** Sensor error budgets. The filter is told these numbers; the simulator draws from them. */
export const SENSOR = {
  imuRate: 100,
  gyroArw: (0.05 * DEG) / 60, // rad/√s, i.e. 0.05 °/√h
  gyroBias: (3 * DEG) / 3600, // rad/s turn-on
  gyroBiasWalk: 1e-7, // rad/s/√s
  accVrw: 8e-4, // m/s/√s
  accBias: 5e-3, // m/s²
  accBiasWalk: 2e-5,
  accScale: 1.5e-4, // unmodelled in the filter except as extra noise
  gpsRate: 5,
  gpsPos: 1.2, // m white, horizontal; vertical is 1.6× worse
  gpsVel: 0.06, // m/s
  gpsWander: 1.0, // m, slowly wandering part
  gpsWanderTau: 90,
  gpsDropRate: 0.004, // chance per fix that a dropout begins
  gpsDropMean: 1.5, // s
  radarRate: 20,
  radarMax: 4000, // m
  radarFloor: 0.12, // m
  radarScale: 0.004,
  radarOutlier: 0.01,
  radarDrop: 0.03,
  survey: { pad: 0.1, ship: 0.35 }, // m, error in the reported surface height
  init: { pos: 6, vel: 0.15, att: 0.12 * DEG },
} as const;

export interface ImuSample { gyro: Vec3; acc: Vec3 }
export interface GpsSample { pos: Vec3; vel: Vec3 }

/** Position and velocity of a point fixed to the airframe. */
export const pointState = (s: BodyState, tp: TruthParams, station: number): { pos: Vec3; vel: Vec3 } => {
  const mp = massProps(s.prop, tp.dryMass);
  const r: Vec3 = [-tp.cgOffset[0], -tp.cgOffset[1], station - mp.cg];
  const wRel = sub(s.omega, qRotInv(s.q, earthRate(tp.latitude)));
  return { pos: add(s.pos, qRot(s.q, r)), vel: add(s.vel, qRot(s.q, cross(wRel, r))) };
};

export interface SensorHealth { gps: boolean; radar: boolean; imu: boolean }

export class Sensors {
  health: SensorHealth = { gps: true, radar: true, imu: true };
  readonly gyroBias: Vec3;
  readonly accBias: Vec3;
  private accScale: Vec3;
  readonly surveyError: number;
  private wander: Vec3;
  private rng: Rng;
  private tp: TruthParams;
  private dropUntil = -1;
  gpsLocked = true;
  radarLocked = false;

  constructor(rng: Rng, tp: TruthParams, site: LandingSite) {
    this.rng = rng;
    this.tp = tp;
    this.gyroBias = rng.gauss3(SENSOR.gyroBias);
    this.accBias = rng.gauss3(SENSOR.accBias);
    this.accScale = rng.gauss3(SENSOR.accScale);
    this.wander = rng.gauss3(SENSOR.gpsWander);
    this.surveyError = rng.gauss(SENSOR.survey[site.kind]);
  }

  /** What the strapdown IMU reports over one step, from the exact change of state across it. */
  imu(a: BodyState, b: BodyState, dt: number): ImuSample {
    const S = SENSOR, rng = this.rng;
    const pa = pointState(a, this.tp, VEHICLE.imuStation), pb = pointState(b, this.tp, VEHICLE.imuStation);
    const Om = earthRate(this.tp.latitude);
    const g = gravity(scale(add(pa.pos, pb.pos), 0.5));
    const vm = scale(add(pa.vel, pb.vel), 0.5);
    const fw = sub(scale(sub(pb.vel, pa.vel), 1 / dt), addScaled(g, cross(Om, vm), -2));
    const dth = qLog(qMul(qConj(a.q), b.q));
    const half = qMul(a.q, qExp(scale(dth, 0.5)));
    const f = qRotInv(half, fw);
    const w = add(scale(dth, 1 / dt), qRotInv(half, Om));
    for (let i = 0; i < 3; i++) {
      this.gyroBias[i] += rng.gauss(S.gyroBiasWalk * Math.sqrt(dt));
      this.accBias[i] += rng.gauss(S.accBiasWalk * Math.sqrt(dt));
    }
    const bad = this.health.imu ? 1 : 25;
    const fault: Vec3 = this.health.imu ? [0, 0, 0] : [0.25 * DEG, -0.18 * DEG, 0.1 * DEG];
    const gn = (S.gyroArw / Math.sqrt(dt)) * bad, an = (S.accVrw / Math.sqrt(dt)) * bad;
    return {
      gyro: [0, 1, 2].map((i) => w[i] + this.gyroBias[i] + fault[i] + rng.gauss(gn)) as Vec3,
      acc: [0, 1, 2].map((i) => f[i] * (1 + this.accScale[i]) + this.accBias[i] + rng.gauss(an)) as Vec3,
    };
  }

  gps(s: BodyState, t: number): GpsSample | null {
    const S = SENSOR, rng = this.rng;
    const phi = Math.exp(-1 / (S.gpsRate * S.gpsWanderTau));
    for (let i = 0; i < 3; i++) this.wander[i] = phi * this.wander[i] + rng.gauss(S.gpsWander * Math.sqrt(1 - phi * phi));
    if (t > this.dropUntil && rng.uniform() < S.gpsDropRate) this.dropUntil = t - S.gpsDropMean * Math.log(1 - rng.uniform());
    const e = rng.gauss3(1), ev = rng.gauss3(S.gpsVel);
    this.gpsLocked = this.health.gps && t > this.dropUntil;
    if (!this.gpsLocked) return null;
    const p = pointState(s, this.tp, VEHICLE.gpsStation);
    return {
      pos: [p.pos[0] + this.wander[0] + e[0] * S.gpsPos, p.pos[1] + this.wander[1] + e[1] * S.gpsPos, p.pos[2] + this.wander[2] + e[2] * S.gpsPos * 1.6],
      vel: add(p.vel, ev),
    };
  }

  /** Slant range from the base along the body axis to whatever surface the beam meets. */
  radar(s: BodyState, site: LandingSite, deck: DeckState, burning: boolean): number | null {
    const S = SENSOR, rng = this.rng;
    const u1 = rng.uniform(), u2 = rng.uniform(), e = rng.gauss(), o = rng.gauss(60);
    this.radarLocked = false;
    if (!this.health.radar || tiltOf(s.q) > 35 * DEG) return null;
    const p = pointState(s, this.tp, VEHICLE.radarStation).pos;
    const down = matVec(qToMat(s.q), [0, 0, -1]);
    // Two passes find the footprint, since the surface depends on where the beam lands
    let r = p[2] / -down[2];
    for (let i = 0; i < 2; i++) {
      const hit = addScaled(p, down, r);
      r = (p[2] - site.surface(deck, hit[0], hit[1]).z) / -down[2];
    }
    if (r > S.radarMax || r < 0) return null;
    if (u1 < S.radarDrop * (burning && r < 60 ? 5 : 1)) return null;
    this.radarLocked = true;
    return Math.max(0, r + e * (S.radarFloor + S.radarScale * r) + (u2 < S.radarOutlier ? o : 0));
  }
}
