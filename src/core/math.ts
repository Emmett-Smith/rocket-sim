/**
 * Small fixed-size linear algebra used by the simulator, filter and guidance.
 *
 * Conventions
 *  - World frame: local tangent plane at the landing site, x east, y north, z up.
 *  - Body frame: z along the long axis, engines to nose. x and y are lateral.
 *  - Quaternions are [w, x, y, z] and rotate body vectors into the world frame.
 */
export type Vec3 = [number, number, number];
export type Quat = [number, number, number, number];
export type Mat3 = [number, number, number, number, number, number, number, number, number]; // row-major

export const DEG = Math.PI / 180;

export const v3 = (x = 0, y = 0, z = 0): Vec3 => [x, y, z];
export const add = (a: Vec3, b: Vec3): Vec3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
export const sub = (a: Vec3, b: Vec3): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
export const scale = (a: Vec3, s: number): Vec3 => [a[0] * s, a[1] * s, a[2] * s];
/** a + b*s */
export const addScaled = (a: Vec3, b: Vec3, s: number): Vec3 => [a[0] + b[0] * s, a[1] + b[1] * s, a[2] + b[2] * s];
export const dot = (a: Vec3, b: Vec3): number => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
export const cross = (a: Vec3, b: Vec3): Vec3 => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];
export const norm = (a: Vec3): number => Math.hypot(a[0], a[1], a[2]);
export const unit = (a: Vec3, fallback: Vec3 = [0, 0, 1]): Vec3 => {
  const n = norm(a);
  return n > 1e-12 ? [a[0] / n, a[1] / n, a[2] / n] : [...fallback];
};
export const clamp = (x: number, lo: number, hi: number): number => (x < lo ? lo : x > hi ? hi : x);
export const lerp = (a: number, b: number, t: number): number => a + (b - a) * t;
/** Shorten a vector to at most `max` long. */
export const limitNorm = (a: Vec3, max: number): Vec3 => {
  const n = norm(a);
  return n > max ? scale(a, max / n) : [...a];
};

export const qIdentity = (): Quat => [1, 0, 0, 0];
export const qMul = (a: Quat, b: Quat): Quat => [
  a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
  a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
  a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
  a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
];
export const qConj = (q: Quat): Quat => [q[0], -q[1], -q[2], -q[3]];
export const qNormalize = (q: Quat): Quat => {
  const n = Math.hypot(q[0], q[1], q[2], q[3]);
  return [q[0] / n, q[1] / n, q[2] / n, q[3] / n];
};
/** Rotate v by q (body to world). */
export const qRot = (q: Quat, v: Vec3): Vec3 => {
  const [w, x, y, z] = q;
  const tx = 2 * (y * v[2] - z * v[1]);
  const ty = 2 * (z * v[0] - x * v[2]);
  const tz = 2 * (x * v[1] - y * v[0]);
  return [v[0] + w * tx + y * tz - z * ty, v[1] + w * ty + z * tx - x * tz, v[2] + w * tz + x * ty - y * tx];
};
/** Rotate v by the inverse of q (world to body). */
export const qRotInv = (q: Quat, v: Vec3): Vec3 => qRot([q[0], -q[1], -q[2], -q[3]], v);
/** Quaternion exponential of a rotation vector. */
export const qExp = (r: Vec3): Quat => {
  const a = norm(r);
  const s = a < 1e-8 ? 0.5 - (a * a) / 48 : Math.sin(a / 2) / a;
  return [Math.cos(a / 2), r[0] * s, r[1] * s, r[2] * s];
};
/** Rotation vector of a quaternion, always the short way round. */
export const qLog = (q: Quat): Vec3 => {
  const s = q[0] < 0 ? -1 : 1;
  const w = q[0] * s;
  const v: Vec3 = [q[1] * s, q[2] * s, q[3] * s];
  const n = norm(v);
  if (n < 1e-9) return scale(v, 2);
  return scale(v, (2 * Math.atan2(n, w)) / n);
};
export const qToMat = (q: Quat): Mat3 => {
  const [w, x, y, z] = q;
  return [
    1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
    2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
    2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y),
  ];
};
export const matVec = (m: Mat3, v: Vec3): Vec3 => [
  m[0] * v[0] + m[1] * v[1] + m[2] * v[2],
  m[3] * v[0] + m[4] * v[1] + m[5] * v[2],
  m[6] * v[0] + m[7] * v[1] + m[8] * v[2],
];
/** Shortest rotation taking unit vector a to unit vector b. */
export const qBetween = (a: Vec3, b: Vec3): Quat => {
  const d = dot(a, b);
  if (d < -0.999999) {
    const axis = unit(cross(Math.abs(a[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0], a));
    return [0, axis[0], axis[1], axis[2]];
  }
  const c = cross(a, b);
  return qNormalize([1 + d, c[0], c[1], c[2]]);
};
/** Attitude whose body z points along `axis`, twisted so body x stays as close as it can to east. */
export const attitudeFor = (axis: Vec3): Quat => qBetween([0, 0, 1], unit(axis));
/** Angle between the body long axis and local vertical. */
export const tiltOf = (q: Quat): number => Math.acos(clamp(1 - 2 * (q[1] * q[1] + q[2] * q[2]), -1, 1));

/** Piecewise-linear table lookup, clamped at both ends. */
export const interp = (xs: readonly number[], ys: readonly number[], x: number): number => {
  if (x <= xs[0]) return ys[0];
  const n = xs.length;
  if (x >= xs[n - 1]) return ys[n - 1];
  let i = 1;
  while (xs[i] < x) i++;
  const t = (x - xs[i - 1]) / (xs[i] - xs[i - 1]);
  return ys[i - 1] + t * (ys[i] - ys[i - 1]);
};
