import {
  add, addScaled, clamp, cross, norm, qMul, qNormalize, qRot, qRotInv, scale, sub,
  type Quat, type Vec3,
} from "./math.ts";
import { earthRate, gravity, altitudeOf, standardAtmosphere, type Air, type DeckState, type LandingSite } from "./environment.ts";
import {
  axialCoeff, BODY_CN_ALPHA, BODY_CP, CROSSFLOW_CD, ENGINE_POS, engineThrust, FIN_ANGLES, FIN_DRAG,
  finMachFactor, LEG_ANGLES, massProps, MDOT_FULL, plumeDragFactor, VEHICLE, type MassProps,
} from "./vehicle.ts";

/** Integrated rigid-body state. `pos` is the centre of mass; `omega` is in body axes, relative to inertial space. */
export interface BodyState {
  pos: Vec3;
  vel: Vec3;
  q: Quat;
  omega: Vec3;
  prop: number;
}

/** Everything held constant across one integration step. */
export interface Actuation {
  /** chamber level per engine, 0..1, after losses */
  level: [number, number, number];
  /** gimbal angle about body x and y per engine: thrust leans toward +x by g[0], +y by g[1] */
  gimbal: [Vec2, Vec2, Vec2];
  fins: [number, number, number, number];
  /** cold-gas demand, -1..1: lateral force along x, y and roll torque */
  rcs: Vec3;
  legs: number; // 0 stowed, 1 down
}
export type Vec2 = [number, number];

/** How this particular vehicle and day differ from the nominal ones the flight computer believes in. */
export interface TruthParams {
  dryMass: number;
  thrustScale: number;
  dragScale: number;
  finScale: number;
  rhoScale: number;
  cgOffset: Vec2;
  gimbalBias: Vec2;
  latitude: number;
}
export const NOMINAL_TRUTH: TruthParams = {
  dryMass: VEHICLE.dryMass, thrustScale: 1, dragScale: 1, finScale: 1, rhoScale: 1,
  cgOffset: [0, 0], gimbalBias: [0, 0], latitude: 28.5 * (Math.PI / 180),
};

export interface AeroResult {
  force: Vec3; // body axes
  moment: Vec3; // about the cg, body axes
  mach: number;
  qbar: number;
  alpha: number; // angle between the airflow and the tail-first axis
}

/** Aerodynamic force and moment, body axes, for the velocity of the vehicle through the air. */
export const aero = (
  vAirBody: Vec3, omega: Vec3, air: Air, cg: number, fins: readonly number[], legs: number,
  thrust: number, dragScale: number, finScale: number,
): AeroResult => {
  const V = VEHICLE;
  const speed = norm(vAirBody);
  const qbar = 0.5 * air.rho * speed * speed;
  if (speed < 0.05 || air.rho < 1e-9) return { force: [0, 0, 0], moment: [0, 0, 0], mach: 0, qbar: 0, alpha: 0 };
  const mach = speed / air.a;
  // u: airflow direction past the body. Falling tail-first gives u ≈ +z.
  const u: Vec3 = [-vAirBody[0] / speed, -vAirBody[1] / speed, -vAirBody[2] / speed];
  const sin = Math.hypot(u[0], u[1]);
  const cos = u[2];
  const alpha = Math.atan2(sin, cos);

  // Axial force along the flow. The plume shields the base when engines burn into the wind.
  const ct = thrust / Math.max(qbar * V.area, 1);
  const shield = cos > 0 ? plumeDragFactor(ct) : 1;
  const ca = (axialCoeff(mach) * shield + 0.18 * legs) * dragScale;
  let fz = qbar * V.area * ca * cos * Math.abs(cos);
  let fx = 0, fy = 0, mx = 0, my = 0, mz = 0;

  // Slender-body lift at the leading end, and crossflow drag along the length.
  const slender = qbar * V.area * BODY_CN_ALPHA * Math.abs(cos) * dragScale;
  const zLead = cos >= 0 ? BODY_CP : V.length - BODY_CP;
  const zMid = V.length / 2;
  // Crossflow uses the local lateral speed, so spinning end over end is damped too.
  const cross1 = qbar * V.diameter * V.length * CROSSFLOW_CD * sin * dragScale;
  for (const [k, z] of [[slender, zLead], [cross1, zMid]] as const) {
    const x = k * u[0], y = k * u[1], arm = z - cg;
    fx += x; fy += y;
    mx += -arm * y; my += arm * x;
  }
  // Rate damping of the body from lateral velocity varying along its length (strip theory).
  const L = V.length;
  const m3 = ((L - cg) ** 3 + cg ** 3) / 3;
  const damp = 0.5 * air.rho * V.diameter * CROSSFLOW_CD * dragScale * (speed * sin + 0.12 * speed + 3) * m3;
  mx -= damp * omega[0];
  my -= damp * omega[1];

  // Grid fins: each turns about its own radial hinge and pushes tangentially.
  const slope = V.finSlope * finMachFactor(mach) * V.finArea * finScale * qbar;
  const arm = V.finStation - cg;
  const flow = Math.max(Math.abs(u[2]), 0.05) * Math.sign(u[2] || 1);
  for (let i = 0; i < 4; i++) {
    const a = FIN_ANGLES[i];
    const er: Vec3 = [Math.cos(a), Math.sin(a), 0];
    const et: Vec3 = [-er[1], er[0], 0];
    // Local flow, including the fin's own motion as the body turns.
    const rx = V.finRadius * er[0], ry = V.finRadius * er[1];
    const vx = omega[1] * arm - omega[2] * ry, vy = omega[2] * rx - omega[0] * arm;
    const lx = u[0] - vx / speed, ly = u[1] - vy / speed;
    const at = clamp((lx * et[0] + ly * et[1]) / flow, -0.45, 0.45) * Math.abs(flow);
    const ar = clamp((lx * er[0] + ly * er[1]) / flow, -0.45, 0.45) * Math.abs(flow);
    const eff = clamp(at + fins[i], -0.6, 0.6);
    const ft = slope * eff;
    const fr = slope * 0.6 * ar;
    const x = ft * et[0] + fr * er[0], y = ft * et[1] + fr * er[1];
    const z = qbar * V.finArea * FIN_DRAG * (1 + 2.5 * eff * eff) * cos * Math.abs(cos) * dragScale;
    fx += x; fy += y; fz += z;
    mx += ry * z - arm * y;
    my += arm * x - rx * z;
    mz += rx * y - ry * x;
  }
  return { force: [fx, fy, fz], moment: [mx, my, mz], mach, qbar, alpha };
};

export interface Derivative {
  dpos: Vec3;
  dvel: Vec3;
  omega: Vec3;
  domega: Vec3;
  dprop: number;
}

/** Diagnostics gathered at the start of a step. */
export interface Loads {
  thrustBody: Vec3;
  thrustTotal: number;
  aero: AeroResult;
  aeroWorld: Vec3;
  legForce: [number, number, number, number];
  legPen: [number, number, number, number];
  mp: MassProps;
  mdot: number;
  air: Air;
}

export const footBody = (i: number): Vec3 => [
  VEHICLE.footRadius * Math.cos(LEG_ANGLES[i]),
  VEHICLE.footRadius * Math.sin(LEG_ANGLES[i]),
  VEHICLE.footStation,
];

/** Equations of motion. Wind is held over the step; deck motion is taken at the step's start. */
export const derivative = (
  s: BodyState, act: Actuation, wind: Vec3, tp: TruthParams, site: LandingSite, deck: DeckState, out?: Loads,
): Derivative => {
  const V = VEHICLE;
  const mp = massProps(s.prop, tp.dryMass);
  const cg: Vec3 = [tp.cgOffset[0], tp.cgOffset[1], mp.cg];
  const alt = altitudeOf(s.pos);
  const air = standardAtmosphere(alt);
  air.rho *= tp.rhoScale;

  // Engines
  let F: Vec3 = [0, 0, 0];
  let M: Vec3 = [0, 0, 0];
  let mdot = 0;
  let thrustTotal = 0;
  const burning = s.prop > 0;
  if (burning) {
    for (let i = 0; i < 3; i++) {
      const lvl = act.level[i];
      if (lvl <= 0.01) continue;
      const T = engineThrust(lvl * tp.thrustScale, air.p);
      mdot += lvl * MDOT_FULL * tp.thrustScale;
      thrustTotal += T;
      const gx = act.gimbal[i][0] + tp.gimbalBias[0], gy = act.gimbal[i][1] + tp.gimbalBias[1];
      const sx = Math.sin(gx), sy = Math.sin(gy);
      const f: Vec3 = [T * sx, T * sy, T * Math.sqrt(Math.max(0, 1 - sx * sx - sy * sy))];
      F = add(F, f);
      M = add(M, cross(sub(ENGINE_POS[i], cg), f));
    }
  }
  const thrustBody: Vec3 = [...F];

  // Air
  const vAir = qRotInv(s.q, sub(s.vel, wind));
  const ae = aero(vAir, s.omega, air, mp.cg, act.fins, act.legs, thrustTotal, tp.dragScale, tp.finScale);
  // Aero moments act about the geometric axis; shift for a lateral cg offset.
  F = add(F, ae.force);
  M = add(M, add(ae.moment, cross([-cg[0], -cg[1], 0], ae.force)));

  // Cold gas
  if (act.rcs[0] || act.rcs[1] || act.rcs[2]) {
    const f: Vec3 = [act.rcs[0] * V.rcsLateral, act.rcs[1] * V.rcsLateral, 0];
    F = add(F, f);
    M = add(M, cross([0, 0, V.rcsStation - mp.cg], f));
    M[2] += act.rcs[2] * V.rcsRoll;
  }

  let Fw = qRot(s.q, F);
  const aeroWorld = qRot(s.q, ae.force);

  // Legs: spring-damper feet with Coulomb friction against a possibly moving deck.
  const legForce: Loads["legForce"] = [0, 0, 0, 0];
  const legPen: Loads["legPen"] = [0, 0, 0, 0];
  if (act.legs > 0.95 && alt < 60) {
    for (let i = 0; i < 4; i++) {
      const rb = sub(footBody(i), cg);
      const rw = qRot(s.q, rb);
      const p = add(s.pos, rw);
      const surf = site.surface(deck, p[0], p[1]);
      const pen = surf.z - p[2];
      legPen[i] = pen;
      if (pen <= 0) continue;
      const vp = sub(add(s.vel, qRot(s.q, cross(s.omega, rb))), surf.vel);
      const n = Math.max(0, V.legStiffness * pen - V.legDamping * vp[2]);
      const vt = Math.hypot(vp[0], vp[1]);
      const mu = (V.friction * n) / Math.max(vt, 0.25); // viscous below 0.25 m/s, to stay integrable
      const f: Vec3 = [-mu * vp[0], -mu * vp[1], n];
      legForce[i] = n;
      Fw = add(Fw, f);
      M = add(M, cross(rb, qRotInv(s.q, f)));
    }
  }

  // Translation, in the Earth-fixed frame, with Coriolis. The cg slides along the body as
  // propellant drains; both terms that causes are kept so the IMU sees a consistent history.
  const Om = earthRate(tp.latitude);
  const cgRate: Vec3 = [0, 0, -mdot * mp.dcg];
  const acc = add(
    add(scale(Fw, 1 / mp.mass), gravity(s.pos)),
    add(scale(cross(Om, s.vel), -2), qRot(s.q, cross(s.omega, cgRate))),
  );

  // Rotation about a principal-axis body with draining mass: thrust carries away angular momentum
  // (jet damping) while the inertia itself falls.
  const w = s.omega;
  const lever = mp.cg * mp.cg;
  const Iw: Vec3 = [mp.it * w[0], mp.it * w[1], mp.ia * w[2]];
  const gyro = cross(w, Iw);
  const dIt = -mdot * mp.dit, dIa = -mdot * mp.dia;
  const domega: Vec3 = [
    (M[0] - gyro[0] - dIt * w[0] - mdot * lever * w[0]) / mp.it,
    (M[1] - gyro[1] - dIt * w[1] - mdot * lever * w[1]) / mp.it,
    (M[2] - gyro[2] - dIa * w[2]) / mp.ia,
  ];

  if (out) {
    out.thrustBody = thrustBody; out.thrustTotal = thrustTotal; out.aero = ae; out.aeroWorld = aeroWorld;
    out.legForce = legForce; out.legPen = legPen; out.mp = mp; out.mdot = mdot; out.air = air;
  }
  // Attitude is kept relative to the rotating Earth, so remove Earth rate from the body rate.
  const wRel = sub(w, qRotInv(s.q, Om));
  return { dpos: addScaled(s.vel, qRot(s.q, cgRate), 1), dvel: acc, omega: wRel, domega, dprop: burning ? -mdot : 0 };
};

export const emptyLoads = (): Loads => ({
  thrustBody: [0, 0, 0], thrustTotal: 0,
  aero: { force: [0, 0, 0], moment: [0, 0, 0], mach: 0, qbar: 0, alpha: 0 },
  aeroWorld: [0, 0, 0], legForce: [0, 0, 0, 0], legPen: [-1, -1, -1, -1], mp: massProps(0), mdot: 0,
  air: standardAtmosphere(0),
});

/** dq/dt = ½ q ⊗ ω, as a plain 4-vector so the RK4 stages combine linearly. */
const qDot = (q: Quat, w: Vec3): Quat => scale4(qMul(q, [0, w[0], w[1], w[2]]), 0.5);
const scale4 = (q: Quat, s: number): Quat => [q[0] * s, q[1] * s, q[2] * s, q[3] * s];

/** One classical fourth-order Runge-Kutta step. */
export const rk4 = (
  s: BodyState, act: Actuation, wind: Vec3, tp: TruthParams, site: LandingSite, deck: DeckState, h: number, out?: Loads,
): BodyState => {
  const lin = (d: Derivative, base: BodyState, k: number): BodyState => {
    const dq = qDot(base.q, d.omega);
    return {
      pos: addScaled(s.pos, d.dpos, k), vel: addScaled(s.vel, d.dvel, k),
      q: qNormalize([s.q[0] + dq[0] * k, s.q[1] + dq[1] * k, s.q[2] + dq[2] * k, s.q[3] + dq[3] * k]),
      omega: addScaled(s.omega, d.domega, k), prop: Math.max(0, s.prop + d.dprop * k),
    };
  };
  const k1 = derivative(s, act, wind, tp, site, deck, out);
  const s2 = lin(k1, s, h / 2);
  const k2 = derivative(s2, act, wind, tp, site, deck);
  const s3 = lin(k2, s2, h / 2);
  const k3 = derivative(s3, act, wind, tp, site, deck);
  const s4 = lin(k3, s3, h);
  const k4 = derivative(s4, act, wind, tp, site, deck);
  const c3 = (a: Vec3, b: Vec3, c: Vec3, d: Vec3): Vec3 => [
    (a[0] + 2 * b[0] + 2 * c[0] + d[0]) / 6, (a[1] + 2 * b[1] + 2 * c[1] + d[1]) / 6, (a[2] + 2 * b[2] + 2 * c[2] + d[2]) / 6,
  ];
  const q1 = qDot(s.q, k1.omega), q2 = qDot(s2.q, k2.omega), q3 = qDot(s3.q, k3.omega), q4 = qDot(s4.q, k4.omega);
  const q: Quat = [0, 1, 2, 3].map((i) => s.q[i] + (h / 6) * (q1[i] + 2 * q2[i] + 2 * q3[i] + q4[i])) as Quat;
  return {
    pos: addScaled(s.pos, c3(k1.dpos, k2.dpos, k3.dpos, k4.dpos), h),
    vel: addScaled(s.vel, c3(k1.dvel, k2.dvel, k3.dvel, k4.dvel), h),
    q: qNormalize(q),
    omega: addScaled(s.omega, c3(k1.domega, k2.domega, k3.domega, k4.domega), h),
    prop: Math.max(0, s.prop + ((k1.dprop + 2 * k2.dprop + 2 * k3.dprop + k4.dprop) / 6) * h),
  };
};
