/**
 * A primal-dual interior-point solver for second-order cone programs, written from scratch:
 *
 *     minimise    cᵀx
 *     subject to  A x = b
 *                 h - G x ∈ K,   K a product of second-order cones
 *
 * A cone of dimension 1 is an ordinary linear inequality. The method is Mehrotra's
 * predictor-corrector with Nesterov-Todd scaling, following Vandenberghe's description of the
 * CVXOPT cone solver. Each Newton system is reduced to a quasi-definite matrix
 *
 *     [ GᵀW⁻²G + δI    Aᵀ  ]
 *     [ A             -δI  ]
 *
 * and factored as a banded LDLᵀ. Trajectory problems order naturally stage by stage, so the band is
 * narrow and one factorisation costs well under a millisecond.
 */
export interface Cone {
  /** variables this cone touches */
  vars: number[];
  /** row-major dim × vars.length block of G */
  G: Float64Array;
  h: Float64Array;
}

export interface Socp {
  n: number;
  c: Float64Array;
  /** each equality row: indices, values, right-hand side */
  eq: { idx: number[]; val: number[]; b: number }[];
  cones: Cone[];
  /** position of each variable, then each equality, in the banded elimination order */
  order: Int32Array;
}

export interface SocpResult {
  status: "optimal" | "inaccurate" | "failed";
  x: Float64Array;
  objective: number;
  gap: number;
  primalResidual: number;
  dualResidual: number;
  iterations: number;
}

class BandLdl {
  readonly n: number;
  readonly bw: number;
  private L: Float64Array;
  private D: Float64Array;
  constructor(n: number, bw: number) {
    this.n = n;
    this.bw = bw;
    this.L = new Float64Array(n * (bw + 1));
    this.D = new Float64Array(n);
  }
  /** K holds the lower triangle: K[i*(bw+1) + (i-j)] = K(i,j). */
  factor(K: Float64Array): void {
    const { n, bw, L, D } = this;
    const w = bw + 1;
    L.set(K);
    for (let i = 0; i < n; i++) {
      const j0 = Math.max(0, i - bw);
      const ri = i * w + i;
      for (let j = j0; j < i; j++) {
        const rj = j * w + j;
        let s = L[ri - j];
        for (let k = Math.max(j0, j - bw); k < j; k++) s -= L[ri - k] * L[rj - k];
        L[ri - j] = s; // holds L(i,j)·D(j) until the diagonal pass below
      }
      let d = L[ri - i];
      for (let j = j0; j < i; j++) {
        const u = L[ri - j];
        const l = u / D[j];
        L[ri - j] = l;
        d -= l * u;
      }
      D[i] = Math.abs(d) < 1e-14 ? (d < 0 ? -1e-14 : 1e-14) : d;
    }
  }
  solve(b: Float64Array): void {
    const { n, bw, L, D } = this;
    const w = bw + 1;
    for (let i = 0; i < n; i++) {
      let s = b[i];
      const ri = i * w + i;
      for (let j = Math.max(0, i - bw); j < i; j++) s -= L[ri - j] * b[j];
      b[i] = s;
    }
    for (let i = 0; i < n; i++) b[i] /= D[i];
    for (let i = n - 1; i >= 0; i--) {
      const x = b[i];
      const ri = i * w + i;
      for (let j = Math.max(0, i - bw); j < i; j++) b[j] -= L[ri - j] * x;
    }
  }
}

/** J-inner product of a cone vector with itself: u₀² - ‖u₁‖². */
const jnorm2 = (u: Float64Array, o: number, d: number): number => {
  let t = 0;
  for (let i = 1; i < d; i++) t += u[o + i] * u[o + i];
  const r = Math.sqrt(t);
  return (u[o] - r) * (u[o] + r);
};

/** Largest α with u + α·du still in the cone. */
const maxStep = (u: Float64Array, du: Float64Array, o: number, d: number): number => {
  if (d === 1) return du[o] < 0 ? -u[o] / du[o] : Infinity;
  let a = du[o] * du[o], b = u[o] * du[o], c = u[o] * u[o];
  for (let i = 1; i < d; i++) {
    a -= du[o + i] * du[o + i];
    b -= u[o + i] * du[o + i];
    c -= u[o + i] * u[o + i];
  }
  let best = du[o] < 0 ? -u[o] / du[o] : Infinity;
  // Roots of a·α² + 2b·α + c = 0
  if (Math.abs(a) < 1e-18) {
    if (b < 0) best = Math.min(best, -c / (2 * b));
    return best;
  }
  const disc = b * b - a * c;
  if (disc < 0) return best;
  const sq = Math.sqrt(disc);
  const t = -(b + (b >= 0 ? sq : -sq));
  for (const r of [t / a, t !== 0 ? c / t : Infinity]) if (r > 0 && r < best) best = r;
  return best;
};

export const solveSocp = (p: Socp, opts: { maxIter?: number; tol?: number } = {}): SocpResult => {
  const maxIter = opts.maxIter ?? 40;
  const tol = opts.tol ?? 1e-7;
  const n = p.n, m = p.eq.length;
  const cones = p.cones;
  const off: number[] = [];
  let mk = 0;
  for (const c of cones) { off.push(mk); mk += c.h.length; }
  const deg = cones.length; // each second-order cone contributes 1 to the barrier degree
  const N = n + m;
  const pos = p.order;

  let bw = 0;
  const span = (a: number, b: number) => { bw = Math.max(bw, Math.abs(pos[a] - pos[b])); };
  for (const c of cones) for (const i of c.vars) for (const j of c.vars) span(i, j);
  p.eq.forEach((e, r) => { for (const i of e.idx) span(n + r, i); });
  const w = bw + 1;
  const ldl = new BandLdl(N, bw);
  const K = new Float64Array(N * w);
  const delta = 1e-9;

  const x = new Float64Array(n), y = new Float64Array(m);
  const s = new Float64Array(mk), z = new Float64Array(mk);
  const wbar = new Float64Array(mk), eta = new Float64Array(deg).fill(1);
  for (let k = 0; k < deg; k++) wbar[off[k]] = 1;

  /* linear maps */
  const Gx = (v: Float64Array, out: Float64Array) => {
    for (let k = 0; k < deg; k++) {
      const { vars, G, h } = cones[k];
      const nv = vars.length;
      for (let i = 0; i < h.length; i++) {
        let t = 0;
        for (let j = 0; j < nv; j++) t += G[i * nv + j] * v[vars[j]];
        out[off[k] + i] = t;
      }
    }
  };
  const Gt = (v: Float64Array, out: Float64Array) => {
    for (let k = 0; k < deg; k++) {
      const { vars, G, h } = cones[k];
      const nv = vars.length;
      for (let i = 0; i < h.length; i++) {
        const t = v[off[k] + i];
        if (t !== 0) for (let j = 0; j < nv; j++) out[vars[j]] += G[i * nv + j] * t;
      }
    }
  };
  /** v ← W v or W⁻¹ v, in place into out */
  const applyW = (v: Float64Array, out: Float64Array, inverse: boolean) => {
    for (let k = 0; k < deg; k++) {
      const o = off[k], d = cones[k].h.length;
      const e = inverse ? 1 / eta[k] : eta[k];
      const sg = inverse ? -1 : 1;
      const w0 = wbar[o];
      let wv = 0;
      for (let i = 1; i < d; i++) wv += wbar[o + i] * v[o + i];
      const v0 = v[o];
      const f = sg * v0 + wv / (1 + w0);
      for (let i = 1; i < d; i++) out[o + i] = e * (v[o + i] + f * wbar[o + i]);
      out[o] = e * (w0 * v0 + sg * wv);
    }
  };
  /** Jordan product and its inverse */
  const jprod = (a: Float64Array, b: Float64Array, out: Float64Array) => {
    for (let k = 0; k < deg; k++) {
      const o = off[k], d = cones[k].h.length;
      let t = 0;
      for (let i = 0; i < d; i++) t += a[o + i] * b[o + i];
      const a0 = a[o], b0 = b[o];
      for (let i = 1; i < d; i++) out[o + i] = a0 * b[o + i] + b0 * a[o + i];
      out[o] = t;
    }
  };
  const jdiv = (l: Float64Array, b: Float64Array, out: Float64Array) => {
    // solve l ∘ u = b
    for (let k = 0; k < deg; k++) {
      const o = off[k], d = cones[k].h.length;
      const l0 = l[o];
      if (d === 1) { out[o] = b[o] / l0; continue; }
      const det = jnorm2(l, o, d);
      let lb = 0;
      for (let i = 1; i < d; i++) lb += l[o + i] * b[o + i];
      const b0 = b[o];
      const u0 = (l0 * b0 - lb) / det;
      for (let i = 1; i < d; i++) out[o + i] = (b[o + i] - u0 * l[o + i]) / l0;
      out[o] = u0;
    }
  };

  // GᵀW⁻²G = η⁻² (2 g gᵀ + C) for each cone, with g = GᵀJw̄ and C = -GᵀJG constant. Precompute C
  // and where each entry of its lower triangle lands in the band.
  const blocks = cones.map(({ vars, G, h }) => {
    const nv = vars.length;
    const a: number[] = [], b: number[] = [], at: number[] = [], C: number[] = [];
    for (let i = 0; i < nv; i++) for (let j = 0; j < nv; j++) {
      const pi = pos[vars[i]], pj = pos[vars[j]];
      if (pi < pj) continue;
      let t = -G[i] * G[j];
      for (let r = 1; r < h.length; r++) t += G[r * nv + i] * G[r * nv + j];
      a.push(i); b.push(j); at.push(pi * w + (pi - pj)); C.push(t);
    }
    return { a: Int32Array.from(a), b: Int32Array.from(b), at: Int32Array.from(at), C: Float64Array.from(C), g: new Float64Array(nv) };
  });
  const eqAt = p.eq.map((e, r) => Int32Array.from(e.idx, (i) => {
    const pi = pos[n + r], pj = pos[i];
    return Math.max(pi, pj) * w + Math.abs(pi - pj);
  }));

  const assemble = () => {
    K.fill(0);
    for (let k = 0; k < deg; k++) {
      const { G, h, vars } = cones[k];
      const { a, b, at, C, g } = blocks[k];
      const nv = vars.length, d = h.length, o = off[k];
      const e2 = 1 / (eta[k] * eta[k]);
      for (let j = 0; j < nv; j++) {
        let t = wbar[o] * G[j];
        for (let i = 1; i < d; i++) t -= wbar[o + i] * G[i * nv + j];
        g[j] = t;
      }
      for (let q = 0; q < at.length; q++) K[at[q]] += e2 * (2 * g[a[q]] * g[b[q]] + C[q]);
    }
    for (let i = 0; i < n; i++) K[pos[i] * w] += delta;
    for (let r = 0; r < m; r++) {
      const e = p.eq[r];
      K[pos[n + r] * w] -= delta;
      for (let q = 0; q < e.idx.length; q++) {
        K[eqAt[r][q]] += e.val[q];
      }
    }
    ldl.factor(K);
  };

  const rhs = new Float64Array(N), res = new Float64Array(N);
  const tk1 = new Float64Array(mk), tk2 = new Float64Array(mk);
  /** residual of the unregularised reduced system */
  const reducedResidual = (bx: Float64Array, by: Float64Array, dx: Float64Array, dy: Float64Array, rx: Float64Array, ry: Float64Array) => {
    Gx(dx, tk1);
    applyW(tk1, tk2, true);
    applyW(tk2, tk1, true);
    for (let i = 0; i < n; i++) rx[i] = 0;
    Gt(tk1, rx);
    for (let i = 0; i < n; i++) rx[i] = bx[i] - rx[i];
    for (let r = 0; r < m; r++) {
      const e = p.eq[r];
      let t = 0;
      for (let q = 0; q < e.idx.length; q++) {
        t += e.val[q] * dx[e.idx[q]];
        rx[e.idx[q]] -= e.val[q] * dy[r];
      }
      ry[r] = by[r] - t;
    }
  };
  const rx2 = new Float64Array(n), ry2 = new Float64Array(m);
  const solveKkt = (bx: Float64Array, by: Float64Array, dx: Float64Array, dy: Float64Array) => {
    for (let i = 0; i < n; i++) rhs[pos[i]] = bx[i];
    for (let r = 0; r < m; r++) rhs[pos[n + r]] = by[r];
    ldl.solve(rhs);
    for (let i = 0; i < n; i++) dx[i] = rhs[pos[i]];
    for (let r = 0; r < m; r++) dy[r] = rhs[pos[n + r]];
    // Iterative refinement removes the effect of the regularisation.
    for (let it = 0; it < 1; it++) {
      reducedResidual(bx, by, dx, dy, rx2, ry2);
      for (let i = 0; i < n; i++) res[pos[i]] = rx2[i];
      for (let r = 0; r < m; r++) res[pos[n + r]] = ry2[r];
      ldl.solve(res);
      for (let i = 0; i < n; i++) dx[i] += res[pos[i]];
      for (let r = 0; r < m; r++) dy[r] += res[pos[n + r]];
    }
  };

  /* starting point: least-norm slack and multiplier, pushed inside the cones */
  const h = new Float64Array(mk);
  cones.forEach((c, k) => h.set(c.h, off[k]));
  const b = Float64Array.from(p.eq, (e) => e.b);
  const pushInside = (v: Float64Array) => {
    let a = -Infinity;
    for (let k = 0; k < deg; k++) {
      const o = off[k], d = cones[k].h.length;
      let t = 0;
      for (let i = 1; i < d; i++) t += v[o + i] * v[o + i];
      a = Math.max(a, Math.sqrt(t) - v[o]);
    }
    if (a >= -1e-8) for (let k = 0; k < deg; k++) v[off[k]] += 1 + Math.max(a, 0);
  };
  assemble();
  const bx = new Float64Array(n), by = new Float64Array(m);
  Gt(h, bx);
  solveKkt(bx, b, x, y);
  Gx(x, s);
  for (let i = 0; i < mk; i++) s[i] = h[i] - s[i];
  pushInside(s);
  const xd = new Float64Array(n);
  for (let i = 0; i < n; i++) bx[i] = -p.c[i];
  solveKkt(bx, by, xd, y);
  Gx(xd, z);
  pushInside(z);

  const rx = new Float64Array(n), ry = new Float64Array(m), rz = new Float64Array(mk);
  const lam = new Float64Array(mk), ds = new Float64Array(mk), dz = new Float64Array(mk);
  const dsT = new Float64Array(mk), wdz = new Float64Array(mk), wids = new Float64Array(mk);
  const u1 = new Float64Array(mk), u2 = new Float64Array(mk);
  const dx = new Float64Array(n), dy = new Float64Array(m);
  const nb = Math.max(1, Math.hypot(...b)), nh = Math.max(1, Math.sqrt(h.reduce((a, v) => a + v * v, 0)));
  const nc = Math.max(1, Math.sqrt(p.c.reduce((a, v) => a + v * v, 0)));

  let best: SocpResult = { status: "failed", x: new Float64Array(n), objective: NaN, gap: Infinity, primalResidual: Infinity, dualResidual: Infinity, iterations: 0 };
  let bestScore = Infinity;

  const direction = (scaleR: number) => {
    // dsT holds the complementarity right-hand side, already as λ \ d
    applyW(dsT, u1, false);
    for (let i = 0; i < mk; i++) u1[i] += scaleR * rz[i];
    applyW(u1, u2, true);
    applyW(u2, u2, true);
    for (let i = 0; i < n; i++) bx[i] = 0;
    Gt(u2, bx);
    for (let i = 0; i < n; i++) bx[i] = -scaleR * rx[i] - bx[i];
    for (let r = 0; r < m; r++) by[r] = -scaleR * ry[r];
    solveKkt(bx, by, dx, dy);
    Gx(dx, dz);
    for (let i = 0; i < mk; i++) ds[i] = -scaleR * rz[i] - dz[i];
    for (let i = 0; i < mk; i++) dz[i] += u1[i];
    applyW(dz, dz, true);
    applyW(dz, dz, true);
  };
  const stepLength = (): number => {
    let a = Infinity;
    for (let k = 0; k < deg; k++) {
      const o = off[k], d = cones[k].h.length;
      a = Math.min(a, maxStep(s, ds, o, d), maxStep(z, dz, o, d));
    }
    return a;
  };

  for (let iter = 0; iter <= maxIter; iter++) {
    // Residuals
    for (let i = 0; i < n; i++) rx[i] = p.c[i];
    Gt(z, rx);
    let pcost = 0;
    for (let i = 0; i < n; i++) pcost += p.c[i] * x[i];
    for (let r = 0; r < m; r++) {
      const e = p.eq[r];
      let t = -e.b;
      for (let q = 0; q < e.idx.length; q++) {
        t += e.val[q] * x[e.idx[q]];
        rx[e.idx[q]] += e.val[q] * y[r];
      }
      ry[r] = t;
    }
    Gx(x, rz);
    let gap = 0;
    for (let i = 0; i < mk; i++) { rz[i] += s[i] - h[i]; gap += s[i] * z[i]; }
    const l2 = (v: Float64Array) => { let t = 0; for (let i = 0; i < v.length; i++) t += v[i] * v[i]; return Math.sqrt(t); };
    const pres = Math.max(l2(ry) / nb, l2(rz) / nh), dres = l2(rx) / nc;
    const relGap = gap / Math.max(1, Math.abs(pcost));
    const score = Math.max(pres, dres, relGap);
    if (!Number.isFinite(score)) break;
    if (score < bestScore) {
      bestScore = score;
      best = { status: "inaccurate", x: x.slice(), objective: pcost, gap: relGap, primalResidual: pres, dualResidual: dres, iterations: iter };
    }
    if (score < tol) { best.status = "optimal"; return best; }
    if (iter === maxIter) break;

    // Nesterov-Todd scaling
    let bad = false;
    for (let k = 0; k < deg; k++) {
      const o = off[k], d = cones[k].h.length;
      const sj = jnorm2(s, o, d), zj = jnorm2(z, o, d);
      if (!(sj > 0) || !(zj > 0)) { bad = true; break; }
      const sn = Math.sqrt(sj), zn = Math.sqrt(zj);
      let sz = 0;
      for (let i = 0; i < d; i++) sz += (s[o + i] / sn) * (z[o + i] / zn);
      const g = Math.sqrt((1 + sz) / 2);
      wbar[o] = (s[o] / sn + z[o] / zn) / (2 * g);
      for (let i = 1; i < d; i++) wbar[o + i] = (s[o + i] / sn - z[o + i] / zn) / (2 * g);
      eta[k] = Math.sqrt(sn / zn);
    }
    if (bad) break;
    applyW(z, lam, false);
    assemble();

    // Predictor
    for (let i = 0; i < mk; i++) dsT[i] = -lam[i];
    direction(1);
    const aAff = Math.min(1, stepLength());
    const sigma = Math.pow(1 - aAff, 3);
    const mu = gap / deg;

    // Corrector
    applyW(ds, wids, true);
    applyW(dz, wdz, false);
    jprod(wids, wdz, u1);
    jprod(lam, lam, u2);
    for (let i = 0; i < mk; i++) u1[i] = -u2[i] - u1[i];
    for (let k = 0; k < deg; k++) u1[off[k]] += sigma * mu;
    jdiv(lam, u1, dsT);
    direction(1 - sigma);
    const a = Math.min(1, 0.985 * stepLength());
    if (!(a > 1e-10)) break;
    for (let i = 0; i < n; i++) x[i] += a * dx[i];
    for (let r = 0; r < m; r++) y[r] += a * dy[r];
    for (let i = 0; i < mk; i++) { s[i] += a * ds[i]; z[i] += a * dz[i]; }
  }
  if ((globalThis as any).DBG) console.log("socp", bestScore, best.gap, best.primalResidual, best.dualResidual, best.iterations);
  if (bestScore > 1e-4) best.status = "failed";
  return best;
};
