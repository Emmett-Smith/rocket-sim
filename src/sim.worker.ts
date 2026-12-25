/**
 * Flies the booster off the main thread. The page says how far to advance; this sends back every
 * recorded frame since the last time, plus the newest plan and prediction.
 */
import { Flight, type FailureKind, type Frame, type Outcome, type Scenario } from "./core/flight.ts";
import type { Vec3 } from "./core/math.ts";

export type SimRequest =
  | { type: "start"; scenario: Scenario; id: number }
  | { type: "advance"; to: number; id: number }
  | { type: "fail"; kind: FailureKind }
  | { type: "repair"; kind: "gpsLoss" | "radarLoss" | "imuFault" };

export interface PlanView { t0: number; tf: number; pos: Vec3[]; u: Vec3[]; solveMs: number; iterations: number; fuel: number; mass: number[] }
export interface SimUpdate {
  id: number;
  t: number;
  frames: Frame[];
  events: { t: number; text: string; kind: "info" | "fault" | "end" }[];
  plan: PlanView | null;
  prediction: { t: number; path: Vec3[]; point: Vec3 } | null;
  outcome: Outcome | null;
  peak: Flight["peak"];
  cost: number;
}

let flight: Flight | null = null;
let id = 0;
let sentPlan = 0;
let sentEvents = 0;
let lastPrediction: unknown = null;

const post = (m: SimUpdate) => (self as unknown as Worker).postMessage(m);

self.onmessage = (e: MessageEvent<SimRequest>) => {
  const m = e.data;
  if (m.type === "start") {
    flight = new Flight(m.scenario);
    id = m.id;
    sentPlan = 0; sentEvents = 0; lastPrediction = null;
    return;
  }
  if (!flight) return;
  if (m.type === "fail") return flight.fail(m.kind);
  if (m.type === "repair") return flight.repair(m.kind);
  if (m.type === "advance" && m.id === id) {
    const f = flight;
    const t0 = performance.now();
    // Give up after 60 ms of work so a slow machine lags gracefully instead of freezing
    while (f.t < m.to && !f.outcome && performance.now() - t0 < 60) f.step();
    const g = f.guidance;
    const plan = g.planCount !== sentPlan && g.plan ? g.plan : null;
    sentPlan = g.planCount;
    const pr = g.prediction && g.prediction !== lastPrediction ? g.prediction : null;
    lastPrediction = g.prediction;
    const events = f.events.slice(sentEvents);
    sentEvents = f.events.length;
    const frames = f.frames;
    f.frames = [];
    post({
      id, t: f.t, frames, events, outcome: f.outcome, peak: f.peak, cost: performance.now() - t0,
      plan: plan && { t0: plan.t0, tf: plan.tf, pos: plan.pos, u: plan.u, solveMs: g.solveMs, iterations: plan.iterations, fuel: plan.fuel, mass: plan.mass },
      prediction: pr && { t: f.t, path: pr.path, point: pr.point },
    });
  }
};
