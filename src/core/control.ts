import { add, addScaled, attitudeFor, clamp, cross, qConj, qLog, qMul, scale, sub, unit, type Quat, type Vec3 } from "./math.ts";
import { ENGINE_POS, FIN_ANGLES, finMachFactor, VEHICLE, type MassProps } from "./vehicle.ts";
import type { Vec2 } from "./dynamics.ts";

export interface ControlInput {
  dt: number;
  q: Quat;
  omega: Vec3;
  /** direction to point the thrust line (or the body, with engines off) */
  axis: Vec3;
  mp: MassProps;
  qbar: number;
  mach: number;
  /** estimated thrust of each engine, N */
  thrust: [number, number, number];
  gimbalOk: [boolean, boolean, boolean];
  gimbalMeasured: [Vec2, Vec2, Vec2];
  finsOk: boolean;
  finsMeasured: [number, number, number, number];
  grounded: boolean;
}

export interface ControlOutput {
  gimbal: [Vec2, Vec2, Vec2];
  fins: [number, number, number, number];
  rcs: Vec3;
}

/**
 * Attitude control: quaternion error to a wanted body rate, rate error to a wanted torque, with an
 * observer that learns steady disturbance torques (cg offset, a dead engine, a stuck fin). The
 * torque is shared between engine gimbals, grid fins and cold gas by what each can do right now.
 */
export class Controller {
  private lastOmega: Vec3 | null = null;
  private applied: Vec3 = [0, 0, 0];
  disturbance: Vec3 = [0, 0, 0];
  error: Vec3 = [0, 0, 0];
  private rcsAcc: Vec3 = [0, 0, 0];

  step(c: ControlInput): ControlOutput {
    const { mp, dt } = c;
    const V = VEHICLE;
    const I: Vec3 = [mp.it, mp.it, mp.ia];
    const total = c.thrust[0] + c.thrust[1] + c.thrust[2];

    /* attitude error, with the thrust line rather than the body put on the wanted axis */
    let qd = attitudeFor(c.axis);
    if (total > 1e4) {
      let centre: Vec3 = [0, 0, 0];
      for (let i = 0; i < 3; i++) centre = addScaled(centre, ENGINE_POS[i], c.thrust[i] / total);
      const line = unit(sub([0, 0, mp.cg], centre));
      qd = qMul(qd, qConj(attitudeFor(line)));
    }
    const e = qLog(qMul(qConj(c.q), qd));
    this.error = e;

    /* authority available, N·m */
    const slope = V.finSlope * finMachFactor(c.mach) * V.finArea * c.qbar;
    const finArm = V.finStation - mp.cg;
    const finLat = c.finsOk ? 2 * slope * finArm * V.finMax * 0.6 : 0;
    const finRoll = c.finsOk ? 4 * slope * V.finRadius * V.finMax * 0.6 : 0;
    let free = 0;
    for (let i = 0; i < 3; i++) if (c.gimbalOk[i]) free += c.thrust[i];
    const gimLat = free * mp.cg * Math.sin(V.gimbalMax) * 0.8;
    const rcsLat = V.rcsLateral * (V.rcsStation - mp.cg);
    const latAuth = finLat + gimLat + rcsLat;
    const rollAuth = finRoll + V.rcsRoll + (free > 1e4 && (c.thrust[1] > 0 || c.thrust[2] > 0) ? 0.05 * free : 0);

    const rateFor = (err: number, auth: number, inertia: number, kp: number, max: number) => {
      const brake = Math.sqrt(2 * 0.45 * (auth / inertia) * Math.abs(err));
      return Math.sign(err) * Math.min(kp * Math.abs(err), brake, max);
    };
    const strong = clamp((latAuth / I[0] - 0.05) / 0.15, 0, 1);
    const kp = 0.45 + 0.75 * strong, kr = 1.1 + 1.9 * strong;
    // Pitch and yaw as one rotation, so the nose takes the short way round
    const lat = Math.hypot(e[0], e[1]);
    const wl = rateFor(lat, latAuth, I[0], kp, 0.09 + 0.16 * strong);
    const wd: Vec3 = lat > 1e-9 ? [(e[0] / lat) * wl, (e[1] / lat) * wl, 0] : [0, 0, 0];
    wd[2] = rateFor(e[2], rollAuth, I[2], 0.5, 0.15);
    let M: Vec3 = [
      I[0] * kr * (wd[0] - c.omega[0]),
      I[1] * kr * (wd[1] - c.omega[1]),
      I[2] * 1.4 * (wd[2] - c.omega[2]),
    ];
    M = add(M, cross(c.omega, [I[0] * c.omega[0], I[1] * c.omega[1], I[2] * c.omega[2]]));

    /* disturbance observer */
    if (this.lastOmega && !c.grounded) {
      const tau = 0.5;
      const k = dt / tau;
      for (let i = 0; i < 3; i++) {
        const seen = (I[i] * (c.omega[i] - this.lastOmega[i])) / dt - this.applied[i];
        this.disturbance[i] += k * (seen - this.disturbance[i]);
      }
      const cap = [latAuth, latAuth, rollAuth];
      for (let i = 0; i < 3; i++) this.disturbance[i] = clamp(this.disturbance[i], -cap[i], cap[i]);
    }
    this.lastOmega = [...c.omega];
    M = sub(M, this.disturbance);
    // A lone outboard engine pushes off-centre; that torque is known, so cancel it directly
    for (let i = 0; i < 3; i++) M = sub(M, cross(ENGINE_POS[i], [0, 0, c.thrust[i]]));
    if (c.grounded) M = [0, 0, 0];

    /* share it out */
    const applied: Vec3 = [0, 0, 0];
    let rest: Vec3 = [...M];

    // Engines first for pitch and yaw. Stuck ones push where they push; the free ones make up the rest.
    const gimbal: [Vec2, Vec2, Vec2] = [[0, 0], [0, 0], [0, 0]];
    const L = mp.cg;
    if (free > 1e4) {
      const share = gimLat / (gimLat + 0.6 * finLat + 1);
      const Mx = rest[0] * share, My = rest[1] * share;
      let Fy = Mx / L, Fx = -My / L;
      for (let i = 0; i < 3; i++) if (!c.gimbalOk[i]) {
        Fx -= c.thrust[i] * c.gimbalMeasured[i][0];
        Fy -= c.thrust[i] * c.gimbalMeasured[i][1];
      }
      const d: Vec2 = [Fx / free, Fy / free];
      const n = Math.hypot(d[0], d[1]);
      const k = n > V.gimbalMax ? V.gimbalMax / n : 1;
      for (let i = 0; i < 3; i++) gimbal[i] = c.gimbalOk[i] ? [d[0] * k, d[1] * k] : [...c.gimbalMeasured[i]];
      // Outer engines can also twist the body, gimballing opposite ways
      if (c.thrust[1] > 1e4 && c.thrust[2] > 1e4 && c.gimbalOk[1] && c.gimbalOk[2] && slope < 60_000) {
        const g = clamp(rest[2] / (2 * 1.25 * c.thrust[1]), -0.03, 0.03);
        gimbal[1][1] += g;
        gimbal[2][1] -= g;
      }
    } else for (let i = 0; i < 3; i++) if (!c.gimbalOk[i]) gimbal[i] = [...c.gimbalMeasured[i]];
    // What the actuators are really producing, from their own position feedback
    let act: Vec3 = [0, 0, 0];
    for (let i = 0; i < 3; i++) {
      const [gx, gy] = c.gimbalMeasured[i];
      act = add(act, cross(sub(ENGINE_POS[i], [0, 0, L]), [c.thrust[i] * gx, c.thrust[i] * gy, c.thrust[i]]));
    }
    applied[0] += act[0];
    applied[1] += act[1];
    applied[2] += act[2];
    if (free > 1e4) {
      let gm: Vec3 = [0, 0, 0];
      for (let i = 0; i < 3; i++) gm = add(gm, cross(sub(ENGINE_POS[i], [0, 0, L]), [c.thrust[i] * gimbal[i][0], c.thrust[i] * gimbal[i][1], 0]));
      rest = [rest[0] - gm[0], rest[1] - gm[1], rest[2] - gm[2]];
    }

    // Grid fins, wherever there's enough air
    let fins: ControlOutput["fins"] = [...c.finsMeasured];
    if (c.finsOk) {
      if (slope > 1500) {
        fins = FIN_ANGLES.map((a) => {
          const d = (-rest[0] * Math.cos(a) - rest[1] * Math.sin(a)) / (2 * finArm) + rest[2] / (4 * V.finRadius);
          return clamp(d / slope, -V.finMax, V.finMax);
        }) as ControlOutput["fins"];
      } else fins = [0, 0, 0, 0];
    }
    let fm: Vec3 = [0, 0, 0], fc: Vec3 = [0, 0, 0];
    FIN_ANGLES.forEach((a, i) => {
      const u: Vec3 = [-finArm * Math.cos(a), -finArm * Math.sin(a), V.finRadius];
      fm = add(fm, scale(u, slope * c.finsMeasured[i]));
      fc = add(fc, scale(u, slope * fins[i]));
    });
    applied[0] += fm[0]; applied[1] += fm[1]; applied[2] += fm[2];
    rest = sub(rest, fc);

    // Cold gas for what's left: on/off jets, averaged by a pulse modulator
    const rcs: Vec3 = [0, 0, 0];
    if (!c.grounded) {
      const armR = V.rcsStation - mp.cg;
      const want: Vec3 = [clamp(rest[1] / rcsLat, -1, 1), clamp(-rest[0] / rcsLat, -1, 1), clamp(rest[2] / V.rcsRoll, -1, 1)];
      for (let i = 0; i < 3; i++) {
        this.rcsAcc[i] = clamp(this.rcsAcc[i] + (Math.abs(want[i]) > 0.04 ? want[i] : 0), -6, 6);
        if (Math.abs(this.rcsAcc[i]) >= 2.5) {
          rcs[i] = Math.sign(this.rcsAcc[i]);
          this.rcsAcc[i] -= rcs[i];
        }
      }
      applied[0] += -rcs[1] * V.rcsLateral * armR;
      applied[1] += rcs[0] * V.rcsLateral * armR;
      applied[2] += rcs[2] * V.rcsRoll;
    }
    this.applied = applied;
    return { gimbal, fins, rcs };
  }
}
