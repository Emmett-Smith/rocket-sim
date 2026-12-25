import { add, addScaled, cross, matVec, qExp, qMul, qNormalize, qRot, qToMat, scale, sub, type Mat3, type Quat, type Vec3 } from "./math.ts";
import { earthRate, gravity } from "./environment.ts";
import { SENSOR, type GpsSample, type ImuSample } from "./sensors.ts";
import { VEHICLE } from "./vehicle.ts";

/**
 * Error-state (multiplicative) extended Kalman filter for a strapdown inertial navigator.
 *
 * The nominal state (position and velocity of the IMU, attitude, sensor biases) is integrated from
 * the IMU at 100 Hz. The filter estimates small errors in it:
 *
 *   0-2   position           m, world
 *   3-5   velocity           m/s, world
 *   6-8   attitude           rad, body: q_true = q ⊗ exp(δθ)
 *   9-11  gyro bias          rad/s
 *   12-14 accelerometer bias m/s²
 *   15-17 slowly wandering GPS position error, m
 *   18    height error of the reported landing surface, m
 */
export const NX = 19;

export interface NavState {
  pos: Vec3;
  vel: Vec3;
  q: Quat;
  bg: Vec3;
  ba: Vec3;
  gpsBias: Vec3;
  surfaceErr: number;
  /** bias-corrected body rate and specific force from the last IMU sample */
  omega: Vec3;
  acc: Vec3;
}

export interface UpdateInfo { nis: number; dof: number; accepted: boolean }

export class Ekf {
  x: NavState;
  P = new Float64Array(NX * NX);
  private tmp = new Float64Array(NX * NX);
  private latitude: number;
  private Om: Vec3;
  gpsInfo: UpdateInfo = { nis: 0, dof: 6, accepted: true };
  radarInfo: UpdateInfo = { nis: 0, dof: 1, accepted: true };
  private span = 0;
  private odd = false;
  private gpsRejects = 0;
  private radarRejects = 0;

  constructor(x0: NavState, latitude: number, surveySigma: number) {
    this.x = x0;
    this.latitude = latitude;
    this.Om = earthRate(this.latitude);
    const S = SENSOR;
    const sd = [S.init.pos, S.init.pos, S.init.pos, S.init.vel, S.init.vel, S.init.vel, S.init.att, S.init.att, S.init.att,
      S.gyroBias, S.gyroBias, S.gyroBias, S.accBias, S.accBias, S.accBias, S.gpsWander, S.gpsWander, S.gpsWander, surveySigma];
    sd.forEach((v, i) => { this.P[i * NX + i] = v * v; });
  }

  /** Strapdown mechanisation plus covariance propagation P ← ΦPΦᵀ + Q. */
  predict(imu: ImuSample, dt: number): void {
    const x = this.x;
    const w = sub(imu.gyro, x.bg);
    const f = sub(imu.acc, x.ba);
    const wRel = sub(w, matVecT(qToMat(x.q), this.Om));
    const half = qNormalize(qMul(x.q, qExp(scale(wRel, dt / 2))));
    const R = qToMat(half);
    const a = add(add(matVec(R, f), gravity(x.pos)), scale(cross(this.Om, x.vel), -2));
    x.pos = addScaled(addScaled(x.pos, x.vel, dt), a, 0.5 * dt * dt);
    x.vel = addScaled(x.vel, a, dt);
    x.q = qNormalize(qMul(x.q, qExp(scale(wRel, dt))));
    x.omega = w;
    x.acc = f;

    // The covariance changes slowly, so carry it forward every other sample over both
    this.span += dt;
    if ((this.odd = !this.odd)) return;
    this.propagate(R, f, w, this.span);
    this.span = 0;
  }

  private propagate(R: Mat3, f: Vec3, w: Vec3, dt: number): void {
    const S = SENSOR;
    // Φ = I + F·dt, stored as its off-diagonal non-zeros
    const phiG = Math.exp(-dt / S.gpsWanderTau);
    const rows: [number, number, number][] = [];
    for (let i = 0; i < 3; i++) rows.push([i, 3 + i, dt]);
    // δv̇ = -R[f]× δθ - R δba - 2Ω×δv ; δθ̇ = -[ω]× δθ - δbg
    for (let i = 0; i < 3; i++) {
      const r0 = R[3 * i], r1 = R[3 * i + 1], r2 = R[3 * i + 2];
      rows.push([3 + i, 6, -(r1 * f[2] - r2 * f[1]) * dt], [3 + i, 7, -(r2 * f[0] - r0 * f[2]) * dt], [3 + i, 8, -(r0 * f[1] - r1 * f[0]) * dt]);
      rows.push([3 + i, 12, -r0 * dt], [3 + i, 13, -r1 * dt], [3 + i, 14, -r2 * dt]);
      rows.push([6 + i, 9 + i, -dt]);
    }
    const O = this.Om, o2 = 2 * dt;
    rows.push([3, 4, o2 * O[2]], [3, 5, -o2 * O[1]], [4, 3, -o2 * O[2]], [4, 5, o2 * O[0]], [5, 3, o2 * O[1]], [5, 4, -o2 * O[0]]);
    rows.push([6, 7, w[2] * dt], [6, 8, -w[1] * dt], [7, 6, -w[2] * dt], [7, 8, w[0] * dt], [8, 6, w[1] * dt], [8, 7, -w[0] * dt]);

    const P = this.P, T = this.tmp;
    T.set(P);
    for (const [i, j, v] of rows) for (let k = 0; k < NX; k++) T[i * NX + k] += v * P[j * NX + k];
    for (let i = 15; i < 18; i++) for (let k = 0; k < NX; k++) T[i * NX + k] *= phiG;
    P.set(T);
    for (const [i, j, v] of rows) for (let k = 0; k < NX; k++) P[k * NX + i] += v * T[k * NX + j];
    for (let i = 15; i < 18; i++) for (let k = 0; k < NX; k++) P[k * NX + i] *= phiG;

    const fm = Math.hypot(f[0], f[1], f[2]);
    const qv = S.accVrw ** 2 * dt + (S.accScale * fm) ** 2 * dt * 2;
    const qa = S.gyroArw ** 2 * dt;
    const add1 = (i: number, v: number) => { P[i * NX + i] += v; };
    for (let i = 0; i < 3; i++) {
      add1(3 + i, qv);
      add1(6 + i, qa);
      add1(9 + i, S.gyroBiasWalk ** 2 * dt);
      add1(12 + i, S.accBiasWalk ** 2 * dt);
      add1(15 + i, S.gpsWander ** 2 * (1 - phiG * phiG));
    }
    // Symmetrise, which keeps rounding from building up
    for (let i = 0; i < NX; i++) for (let j = 0; j < i; j++) {
      const m = 0.5 * (P[i * NX + j] + P[j * NX + i]);
      P[i * NX + j] = P[j * NX + i] = m;
    }
  }

  /**
   * One scalar measurement: residual y = z - h(x), row H (sparse), variance r. Vector measurements
   * with independent noise are applied one component at a time, which is exact and avoids inverting
   * an innovation matrix.
   */
  private scalarGain(H: [number, number][], r: number): { K: Float64Array; s: number } {
    const P = this.P;
    const PH = new Float64Array(NX);
    for (let i = 0; i < NX; i++) for (const [j, v] of H) PH[i] += P[i * NX + j] * v;
    let s = r;
    for (const [j, v] of H) s += v * PH[j];
    return { K: PH, s };
  }
  private applyScalar(H: [number, number][], r: number, y: number, dx: Float64Array): void {
    // Later components see the corrections of earlier ones through dx
    let innov = y;
    for (const [j, v] of H) innov -= v * dx[j];
    const { K, s } = this.scalarGain(H, r);
    const P = this.P;
    for (let i = 0; i < NX; i++) dx[i] += (K[i] / s) * innov;
    for (let i = 0; i < NX; i++) for (let j = 0; j < NX; j++) P[i * NX + j] -= (K[i] * K[j]) / s;
  }

  /** Fold the estimated error into the nominal state and reset it to zero. */
  private inject(dx: Float64Array): void {
    const x = this.x;
    x.pos = add(x.pos, [dx[0], dx[1], dx[2]]);
    x.vel = add(x.vel, [dx[3], dx[4], dx[5]]);
    const th: Vec3 = [dx[6], dx[7], dx[8]];
    x.q = qNormalize(qMul(x.q, qExp(th)));
    x.bg = add(x.bg, [dx[9], dx[10], dx[11]]);
    x.ba = add(x.ba, [dx[12], dx[13], dx[14]]);
    x.gpsBias = add(x.gpsBias, [dx[15], dx[16], dx[17]]);
    x.surfaceErr += dx[18];
    // Rotating the attitude error into the new frame: P ← GPGᵀ with G = I - ½[δθ]×
    const P = this.P, T = this.tmp;
    const [a, b, c] = scale(th, 0.5);
    const rows: [number, number, number][] = [[6, 7, c], [6, 8, -b], [7, 6, -c], [7, 8, a], [8, 6, b], [8, 7, -a]];
    T.set(P);
    for (const [i, j, v] of rows) for (let k = 0; k < NX; k++) T[i * NX + k] += v * P[j * NX + k];
    P.set(T);
    for (const [i, j, v] of rows) for (let k = 0; k < NX; k++) P[k * NX + i] += v * T[k * NX + j];
  }

  /** GPS position and velocity at the antenna, including the lever arm to the IMU. */
  updateGps(z: GpsSample): UpdateInfo {
    const x = this.x, S = SENSOR;
    const R = qToMat(x.q);
    const r: Vec3 = [0, 0, VEHICLE.gpsStation - VEHICLE.imuStation];
    const wRel = sub(x.omega, matVecT(R, this.Om));
    const pHat = add(add(x.pos, matVec(R, r)), x.gpsBias);
    const vr = cross(wRel, r);
    const vHat = add(x.vel, matVec(R, vr));
    const yp = sub(z.pos, pHat), yv = sub(z.vel, vHat);
    const rowsP = skewRows(R, r), rowsV = skewRows(R, vr);
    const Hs: { H: [number, number][]; r: number; y: number }[] = [];
    for (let i = 0; i < 3; i++) {
      const sp = i === 2 ? S.gpsPos * 1.6 : S.gpsPos;
      Hs.push({ H: [[i, 1], [6, rowsP[i][0]], [7, rowsP[i][1]], [8, rowsP[i][2]], [15 + i, 1]], r: sp * sp, y: yp[i] });
    }
    for (let i = 0; i < 3; i++) {
      Hs.push({ H: [[3 + i, 1], [6, rowsV[i][0]], [7, rowsV[i][1]], [8, rowsV[i][2]]], r: S.gpsVel ** 2, y: yv[i] });
    }
    // Normalised innovation squared, accumulated through sequential whitening
    const saveP = this.P.slice();
    const dx = new Float64Array(NX);
    let nis = 0;
    for (const h of Hs) {
      let innov = h.y;
      for (const [j, v] of h.H) innov -= v * dx[j];
      nis += (innov * innov) / this.scalarGain(h.H, h.r).s;
      this.applyScalar(h.H, h.r, h.y, dx);
    }
    const accepted = nis < 28; // χ²(6), about 1 in 10 000
    if (accepted) {
      this.inject(dx);
      this.gpsRejects = 0;
    } else {
      this.P.set(saveP);
      // Repeated disagreement means the inertial solution is the one that's wrong: open the filter up.
      if (++this.gpsRejects >= 5) {
        this.inflate(16);
        this.gpsRejects = 0;
      }
    }
    return (this.gpsInfo = { nis, dof: 6, accepted });
  }

  /** Radar slant range from the base to a flat surface at `surfaceZ` (as reported) plus its error state. */
  updateRadar(range: number, surfaceZ: number): UpdateInfo {
    const S = SENSOR;
    const h = (q: Quat, pz: number, se: number) => {
      const arm = qRot(q, [0, 0, VEHICLE.radarStation - VEHICLE.imuStation]);
      const cos = 1 - 2 * (q[1] * q[1] + q[2] * q[2]);
      return (pz + arm[2] - surfaceZ - se) / cos;
    };
    const x = this.x;
    const pred = h(x.q, x.pos[2], x.surfaceErr);
    const cos = 1 - 2 * (x.q[1] ** 2 + x.q[2] ** 2);
    const H: [number, number][] = [[2, 1 / cos], [18, -1 / cos]];
    const eps = 1e-5;
    for (let i = 0; i < 2; i++) {
      const d: Vec3 = [0, 0, 0];
      d[i] = eps;
      H.push([6 + i, (h(qMul(x.q, qExp(d)), x.pos[2], x.surfaceErr) - pred) / eps]);
    }
    const r = (S.radarFloor + S.radarScale * range) ** 2;
    const y = range - pred;
    const { s } = this.scalarGain(H, r);
    const nis = (y * y) / s;
    const accepted = nis < 12;
    if (accepted) {
      const dx = new Float64Array(NX);
      this.applyScalar(H, r, y, dx);
      this.inject(dx);
      this.radarRejects = 0;
    } else if (++this.radarRejects >= 15) {
      this.P[2 * NX + 2] += 25;
      this.radarRejects = 0;
    }
    return (this.radarInfo = { nis, dof: 1, accepted });
  }

  private inflate(k: number): void {
    for (let i = 0; i < 9; i++) for (let j = 0; j < 9; j++) this.P[i * NX + j] *= k;
    // Cross terms with the biases are dropped so the matrix stays positive definite
    for (let i = 0; i < 9; i++) for (let j = 9; j < NX; j++) this.P[i * NX + j] = this.P[j * NX + i] = 0;
    for (let i = 9; i < 12; i++) this.P[i * NX + i] += 1e-6;
  }

  sigma(i: number): number {
    return Math.sqrt(Math.max(0, this.P[i * NX + i]));
  }
}

const matVecT = (m: readonly number[], v: Vec3): Vec3 => [
  m[0] * v[0] + m[3] * v[1] + m[6] * v[2],
  m[1] * v[0] + m[4] * v[1] + m[7] * v[2],
  m[2] * v[0] + m[5] * v[1] + m[8] * v[2],
];
/** Rows of -R[r]×, the derivative of R(δθ)r with respect to δθ. */
const skewRows = (R: readonly number[], r: Vec3): Vec3[] =>
  [0, 1, 2].map((i) => {
    const a = R[3 * i], b = R[3 * i + 1], c = R[3 * i + 2];
    return [-(b * r[2] - c * r[1]), -(c * r[0] - a * r[2]), -(a * r[1] - b * r[0])] as Vec3;
  });
