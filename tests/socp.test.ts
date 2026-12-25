import { test } from "node:test";
import assert from "node:assert/strict";
import { solveSocp, type Cone, type Socp } from "../src/core/socp.ts";
import { Rng } from "../src/core/rng.ts";
import { near } from "./helpers.ts";

const F = (a: number[]) => Float64Array.from(a);
const seq = (n: number) => Int32Array.from({ length: n }, (_, i) => i);

test("linear program with a known corner", () => {
  const r = solveSocp({
    n: 2, c: F([-1, -1]), eq: [], order: seq(2),
    cones: [
      { vars: [0, 1], G: F([1, 2]), h: F([4]) }, { vars: [0, 1], G: F([3, 1]), h: F([6]) },
      { vars: [0], G: F([-1]), h: F([0]) }, { vars: [1], G: F([-1]), h: F([0]) },
    ],
  });
  assert.equal(r.status, "optimal");
  near(r.x[0], 1.6, 1e-6);
  near(r.x[1], 1.2, 1e-6);
});

test("nearest point in a ball, on a line", () => {
  // minimise x+y with ‖(x,y)‖ ≤ 1 and x-y = 0.2
  const r = solveSocp({
    n: 2, c: F([1, 1]), eq: [{ idx: [0, 1], val: [1, -1], b: 0.2 }], order: seq(3),
    cones: [{ vars: [0, 1], G: F([0, 0, -1, 0, 0, -1]), h: F([1, 0, 0]) }],
  });
  near(r.x[0], -0.6, 1e-6);
  near(r.x[1], -0.8, 1e-6);
});

test("random problems built around a known optimum are solved to it", () => {
  // Pick x*, a complementary pair (s*, z*) on the cone boundary, then define h, b and c so the
  // optimality conditions hold exactly. The solver must recover the same objective.
  for (let seed = 1; seed <= 30; seed++) {
    const r = new Rng(seed);
    const n = 8, m = 3, nc = 6;
    const xs = Array.from({ length: n }, () => r.gauss());
    const c = new Float64Array(n);
    const cones: Cone[] = [];
    for (let k = 0; k < nc; k++) {
      const d = 1 + (k % 4);
      const G = Float64Array.from({ length: d * n }, () => r.gauss());
      const s = new Float64Array(d), z = new Float64Array(d);
      if (d === 1) { if (k % 2) s[0] = 1 + r.uniform(); else z[0] = 1 + r.uniform(); }
      else {
        const u = Array.from({ length: d - 1 }, () => r.gauss());
        const l = Math.hypot(...u);
        const a = 0.5 + r.uniform(), b = 0.5 + r.uniform();
        s[0] = a; z[0] = b;
        u.forEach((v, i) => { s[i + 1] = (a * v) / l; z[i + 1] = (-b * v) / l; });
      }
      const h = new Float64Array(d);
      for (let i = 0; i < d; i++) {
        h[i] = s[i];
        for (let j = 0; j < n; j++) { h[i] += G[i * n + j] * xs[j]; c[j] -= G[i * n + j] * z[i]; }
      }
      cones.push({ vars: [...seq(n)], G, h });
    }
    const eq: Socp["eq"] = [];
    for (let i = 0; i < m; i++) {
      const val = Array.from({ length: n }, () => r.gauss()), y = r.gauss();
      eq.push({ idx: [...seq(n)], val, b: val.reduce((a, v, j) => a + v * xs[j], 0) });
      val.forEach((v, j) => { c[j] -= v * y; });
    }
    const res = solveSocp({ n, c, eq, cones, order: seq(n + m) }, { tol: 1e-8 });
    const want = xs.reduce((a, v, j) => a + v * c[j], 0);
    assert.notEqual(res.status, "failed", `seed ${seed}`);
    near(res.objective, want, 1e-5 * (1 + Math.abs(want)), `seed ${seed}`);
  }
});

test("infeasible problems are reported, not solved", () => {
  const r = solveSocp({
    n: 1, c: F([1]), eq: [], order: seq(1),
    cones: [{ vars: [0], G: F([1]), h: F([0]) }, { vars: [0], G: F([-1]), h: F([-1]) }], // x ≤ 0 and x ≥ 1
  });
  assert.equal(r.status, "failed");
});
