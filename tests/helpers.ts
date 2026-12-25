import assert from "node:assert/strict";
export const near = (a: number, b: number, tol: number, msg = "") =>
  assert.ok(Math.abs(a - b) <= tol, `${msg} expected ${b} ± ${tol}, got ${a}`);
export const relNear = (a: number, b: number, rel: number, msg = "") => near(a, b, Math.abs(b) * rel, msg);
