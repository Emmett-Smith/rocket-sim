import { clamp, interp, type Vec3 } from "./math.ts";
import { G0, P_SL } from "./environment.ts";

/**
 * A Falcon 9 class first stage, from public figures and textbook estimates. Nothing here is
 * proprietary: length, diameter, engine thrust and specific impulse are published; masses, inertias,
 * aerodynamic coefficients and actuator limits are estimates of the right size.
 */
export const VEHICLE = {
  length: 46, // engine plane to top of interstage, m
  diameter: 3.66,
  area: Math.PI * 1.83 * 1.83,
  dryMass: 25_600,
  dryCg: 16.5, // m above the engine gimbal plane
  dryInertiaLat: 4.9e6, // about the dry cg
  dryInertiaAxial: 9.0e4,
  // propellant
  mixture: 2.36, // LOX:RP-1 by mass
  rhoLox: 1230,
  rhoFuel: 833,
  fuelTankBase: 3.0,
  loxTankBase: 18.5,
  tankArea: 10.2,
  // engine
  ispSl: 282,
  ispVac: 311,
  thrustSl: 845_000, // per engine, full throttle, sea level
  minThrottle: 0.4,
  engineLag: 0.18, // s, first-order chamber response
  startDelay: 0.9, // s, spin-up before thrust builds
  shutdownLag: 0.12,
  gimbalMax: (7 * Math.PI) / 180,
  gimbalRate: (20 * Math.PI) / 180,
  gimbalLag: 0.05,
  // grid fins
  finStation: 42.5,
  finArea: 3.0, // each, m²
  finSlope: 2.6, // normal-force slope per rad, on finArea
  finRadius: 2.7,
  finMax: (22 * Math.PI) / 180,
  finRate: (45 * Math.PI) / 180,
  finLag: 0.08,
  // cold-gas thrusters
  rcsStation: 44,
  rcsLateral: 9_000, // N of side force, either way, each axis
  rcsRoll: 6_000, // N·m
  // sensors
  imuStation: 41,
  gpsStation: 43,
  radarStation: 0.5,
  // legs
  footRadius: 9.0,
  footStation: -4.2,
  legStiffness: 4.2e5,
  legDamping: 6.0e4,
  legStroke: 0.95, // m, beyond which a leg collapses
  friction: 0.55,
} as const;

/** Full-throttle mass flow of one engine, from sea-level thrust and Isp. */
export const MDOT_FULL = VEHICLE.thrustSl / (VEHICLE.ispSl * G0);
export const THRUST_VAC = MDOT_FULL * VEHICLE.ispVac * G0;
/** Nozzle exit area implied by the vacuum and sea-level figures: T = mdot·Isp_vac·g0 - p·Ae. */
export const EXIT_AREA = (THRUST_VAC - VEHICLE.thrustSl) / P_SL;

/** Thrust of one engine at a chamber level 0..1 and ambient pressure. */
export const engineThrust = (level: number, pAmb: number): number =>
  level <= 0.01 ? 0 : Math.max(0, level * THRUST_VAC - EXIT_AREA * pAmb);

/** The three engines that can relight sit in a row: centre, then one either side. */
export const ENGINE_POS: readonly Vec3[] = [
  [0, 0, 0],
  [1.25, 0, 0],
  [-1.25, 0, 0],
];
/** Grid fins sit in an X, at 45° to the body axes. */
export const FIN_ANGLES: readonly number[] = [Math.PI / 4, (3 * Math.PI) / 4, (5 * Math.PI) / 4, (7 * Math.PI) / 4];
export const LEG_ANGLES: readonly number[] = [0, Math.PI / 2, Math.PI, (3 * Math.PI) / 2];

export interface MassProps {
  mass: number;
  /** cg height above the engine plane */
  cg: number;
  /** transverse and axial inertia about the cg */
  it: number;
  ia: number;
  /** d(cg)/d(propellant) and d(inertia)/d(propellant), for the variable-mass terms */
  dcg: number;
  dit: number;
  dia: number;
}

const rawMass = (prop: number, dryMass: number): { mass: number; cg: number; it: number; ia: number } => {
  const V = VEHICLE;
  const lox = (prop * V.mixture) / (1 + V.mixture);
  const fuel = prop - lox;
  const hl = lox / (V.rhoLox * V.tankArea);
  const hf = fuel / (V.rhoFuel * V.tankArea);
  const zl = V.loxTankBase + hl / 2;
  const zf = V.fuelTankBase + hf / 2;
  const mass = dryMass + prop;
  const cg = (dryMass * V.dryCg + lox * zl + fuel * zf) / mass;
  const r2 = V.tankArea / Math.PI;
  const k = dryMass / V.dryMass;
  const it =
    k * V.dryInertiaLat + dryMass * (V.dryCg - cg) ** 2 +
    lox * (r2 / 4 + (hl * hl) / 12 + (zl - cg) ** 2) +
    fuel * (r2 / 4 + (hf * hf) / 12 + (zf - cg) ** 2);
  // Liquid barely turns with the tank walls in roll, so only a fraction counts.
  const ia = k * V.dryInertiaAxial + 0.15 * prop * (r2 / 2);
  return { mass, cg, it, ia };
};

/** Mass, cg and inertia with propellant settled at the bottom of each tank. */
export const massProps = (prop: number, dryMass: number = VEHICLE.dryMass): MassProps => {
  const p = Math.max(prop, 0);
  const a = rawMass(p, dryMass);
  const e = 5;
  const b = rawMass(p + e, dryMass);
  return { ...a, dcg: (b.cg - a.cg) / e, dit: (b.it - a.it) / e, dia: (b.ia - a.ia) / e };
};

/* ---------- aerodynamics, engines-first ---------- */

const CA_M = [0, 0.6, 0.8, 0.95, 1.1, 1.5, 2, 3, 5, 10];
const CA_V = [0.8, 0.83, 0.9, 1.1, 1.3, 1.45, 1.5, 1.52, 1.52, 1.52];
/** Axial-force coefficient of a flat-based cylinder flying base-first, on frontal area. */
export const axialCoeff = (mach: number): number => interp(CA_M, CA_V, mach);
const FIN_M = [0, 0.7, 0.9, 1.1, 1.4, 2, 5];
const FIN_V = [1, 1, 0.72, 0.62, 0.8, 0.95, 0.85];
/** Grid fins choke and lose lift around Mach 1. */
export const finMachFactor = (mach: number): number => interp(FIN_M, FIN_V, mach);
export const FIN_DRAG = 0.2; // axial drag coefficient of each fin, on finArea
export const BODY_CN_ALPHA = 2.0; // slender-body slope per rad, on frontal area
export const BODY_CP = 2.0; // where that force acts, m above the engine plane
export const CROSSFLOW_CD = 1.05;
/**
 * Fraction of base drag that survives a burning engine. Wind-tunnel work on supersonic
 * retropropulsion shows the plume shields the base, with drag nearly gone once thrust
 * coefficient C_T = T/(qS) passes about 3.
 */
export const plumeDragFactor = (ct: number): number => clamp(1 - 0.3 * ct, 0.1, 1);
