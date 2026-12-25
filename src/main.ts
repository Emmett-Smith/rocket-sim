import "@fontsource/b612/400.css";
import "@fontsource/b612/700.css";
import "./style.css";
import { defaultScenario, type FailureKind, type Frame, type Outcome, type Scenario } from "./core/flight.ts";
import { DEFAULT_MC, mcScenario, type McConfig } from "./core/montecarlo.ts";
import { clamp, DEG, tiltOf, type Vec3 } from "./core/math.ts";
import type { SimRequest, SimUpdate } from "./sim.worker.ts";
import { View, type CameraMode, type Light } from "./view/scene.ts";
import { lower, Strip, TABS } from "./ui/strip.ts";
import { FAIL, MonteCarlo } from "./ui/mc.ts";
import { ABOUT } from "./ui/about.ts";

const $ = <T extends HTMLElement>(s: string) => document.querySelector<T>(s)!;
const params = new URLSearchParams(location.search);

/* ---------- state ---------- */

let scenario: Scenario = defaultScenario((params.get("site") as "pad" | "ship") ?? "pad", +(params.get("seed") ?? 1));
if (params.has("wind")) scenario.wind.surfaceSpeed = +params.get("wind")!;
let preset: { kind: FailureKind; alt: number }[] = (params.get("fail") ?? "").split(",").filter(Boolean).map((s) => { const [k, a] = s.split("@"); return { kind: k as FailureKind, alt: +(a ?? 3000) }; });
let runId = 0;
let frames: Frame[] = [];
let events: SimUpdate["events"] = [];
let plans: NonNullable<SimUpdate["plan"]>[] = [];
let predictions: NonNullable<SimUpdate["prediction"]>[] = [];
let outcome: Outcome | null = null;
let peak: SimUpdate["peak"] | null = null;
let head = 0; // how far the simulation has flown
let now = 0; // what's on screen
let speed: number | "auto" = "auto";
let rate = 1;
let paused = false;
let waiting = false;
let broken = new Set<FailureKind>();
let page: "fly" | "mc" | "about" = "fly";
let light: Light = (params.get("light") as Light) ?? "dusk";
let shownPlan: unknown = null, shownPred: unknown = null;
let verdictFor = -1;

const worker = new Worker(new URL("./sim.worker.ts", import.meta.url), { type: "module" });
const send = (m: SimRequest) => worker.postMessage(m);
const view = new View($<HTMLCanvasElement>("#view"));
const strip = new Strip($("#charts"));
const mc = new MonteCarlo($("#mc"));
view.setLight(light);

const launch = () => {
  runId++;
  frames = []; events = []; plans = []; predictions = [];
  outcome = null; peak = null; head = now = 0; waiting = false; paused = false;
  broken = new Set();
  shownPlan = shownPred = null;
  view.reset(scenario.site);
  $("#verdict").hidden = true;
  verdictFor = -1;
  send({ type: "start", scenario: { ...scenario, failuresAt: preset }, id: runId });
  ask(0.4);
  renderSide();
};
const ask = (to: number) => { if (!waiting && !outcome) { waiting = true; send({ type: "advance", to, id: runId }); } };

worker.onmessage = (e: MessageEvent<SimUpdate>) => {
  const u = e.data;
  if (u.id !== runId) return;
  waiting = false;
  head = u.t;
  frames.push(...u.frames);
  if (u.events.length) {
    events.push(...u.events);
    for (const ev of u.events) if (ev.kind === "fault") syncBroken();
  }
  if (u.plan) plans.push(u.plan);
  if (u.prediction) predictions.push(u.prediction);
  outcome = u.outcome;
  peak = u.peak;
};

/* ---------- playback ---------- */

const wantRate = (f: Frame): number => {
  if (speed !== "auto") return speed;
  if (outcome && now >= head) return 1;
  // Hurry through the quiet parts, slow down for the burns
  if (f.phase === "coast") return 4;
  if (f.phase === "glide") return f.alt > 9000 ? 5 : 2.5;
  if (f.phase === "entry burn") return 1.6;
  return f.alt > 1500 ? 1.5 : 1;
};

const mix = (a: number, b: number, k: number) => a + (b - a) * k;
const mix3 = (a: Vec3, b: Vec3, k: number): Vec3 => [mix(a[0], b[0], k), mix(a[1], b[1], k), mix(a[2], b[2], k)];
/** State between two recorded frames. Position uses their velocities too, so motion stays smooth. */
const sample = (t: number): Frame | null => {
  if (!frames.length) return null;
  const i = lower(frames, t);
  if (i <= 0) return frames[0];
  if (i >= frames.length) return frames[frames.length - 1];
  const a = frames[i - 1], b = frames[i];
  const h = b.t - a.t, k = (t - a.t) / h;
  const herm = (p0: Vec3, v0: Vec3, p1: Vec3, v1: Vec3): Vec3 => [0, 1, 2].map((j) =>
    (2 * k ** 3 - 3 * k ** 2 + 1) * p0[j] + (k ** 3 - 2 * k ** 2 + k) * h * v0[j] + (-2 * k ** 3 + 3 * k ** 2) * p1[j] + (k ** 3 - k ** 2) * h * v1[j]) as Vec3;
  const sgn = a.q[0] * b.q[0] + a.q[1] * b.q[1] + a.q[2] * b.q[2] + a.q[3] * b.q[3] < 0 ? -1 : 1;
  const q = a.q.map((x, j) => mix(x, sgn * b.q[j], k));
  const n = Math.hypot(...q);
  const n3 = (x: readonly number[], y: readonly number[]) => x.map((z, j) => mix(z, y[j], k));
  return {
    ...a, t, pos: herm(a.pos, a.vel, b.pos, b.vel), vel: mix3(a.vel, b.vel, k), q: q.map((x) => x / n) as Frame["q"],
    ePos: herm(a.ePos, a.eVel, b.ePos, b.eVel), eVel: mix3(a.eVel, b.eVel, k), alt: mix(a.alt, b.alt, k),
    level: n3(a.level, b.level) as Frame["level"], gimbal: a.gimbal.map((g, j) => n3(g, b.gimbal[j]) as [number, number]),
    fins: n3(a.fins, b.fins) as Frame["fins"], legs: mix(a.legs, b.legs, k), prop: mix(a.prop, b.prop, k), thrust: mix(a.thrust, b.thrust, k), qbar: mix(a.qbar, b.qbar, k),
    deck: { ...a.deck, pos: mix3(a.deck.pos, b.deck.pos, k), roll: mix(a.deck.roll, b.deck.roll, k), pitch: mix(a.deck.pitch, b.deck.pitch, k) },
  };
};
const live = () => now >= head - 0.6 * Math.max(1, rate);

let last = performance.now();
let slow = 0;
const tick = (ts: number) => {
  requestAnimationFrame(tick);
  const dt = Math.min(0.1, (ts - last) / 1000);
  last = ts;
  if (page !== "fly" || document.hidden) return;
  const f = sample(now);
  if (!f) return ask(0.4); // the first step does a lot of setup and can use up its whole turn
  rate += (wantRate(f) - rate) * Math.min(1, dt * 3);
  const before = now;
  if (!paused) now = Math.min(now + dt * rate, head);
  if (!paused || head < now + 0.3) ask(now + 0.25 + 0.2 * rate);
  const ended = !!outcome && now >= head - 1e-6;
  const moving = now > before || ended;

  const plan = latest(plans, now, (p) => p.t0);
  if (plan !== shownPlan) { shownPlan = plan; view.setPlan(plan ? plan.pos : []); }
  const pred = latest(predictions, now, (p) => p.t);
  if (pred !== shownPred) {
    shownPred = pred;
    if (pred) view.setPrediction(pred.path, pred.point);
    const n = lower(frames, now);
    const step = Math.max(1, Math.ceil(n / 1500));
    view.setTrail(frames.slice(0, n).filter((_, i) => i % step === 0).map((x) => x.pos));
  }
  if (ended && outcome && !outcome.success && !(outcome.cause === "missed the deck" && /Upright/.test(outcome.text))) view.explode(f);
  view.render(f, moving ? dt * (ended ? 1 : Math.max(1, Math.min(rate, 2))) : 0, moving);

  if (++slow % 3 === 0) { hud(f, plan); strip.draw(frames, now, head); track(); }
  if (ended && outcome && verdictFor !== runId) showVerdict(outcome);
};
const latest = <T>(xs: T[], t: number, at: (x: T) => number): T | null => {
  for (let i = xs.length - 1; i >= 0; i--) if (at(xs[i]) <= t) return xs[i];
  return null;
};

/* ---------- words over the picture ---------- */

const PHASE: Record<Frame["phase"], string> = {
  coast: "Falling to the entry burn", "entry burn": "Entry burn", glide: "Steering on grid fins", "landing burn": "Landing burn", touchdown: "Touchdown", shutdown: "Engines off",
};
const SHOT = { chase: "Chase view", tracker: "Ground camera", onboard: "On-board camera", orbit: "Free orbit" };
const num = (x: number, d = 0) => x.toLocaleString("en-US", { minimumFractionDigits: d, maximumFractionDigits: d });
let logged = "";
const hud = (f: Frame, plan: (typeof plans)[number] | null) => {
  $("#phase").textContent = PHASE[f.phase];
  const alt = Math.max(0, f.alt);
  const rows: [string, string][] = [
    ["Height", alt > 9999 ? `${num(alt / 1000, 1)} km` : `${num(alt, alt < 100 ? 1 : 0)} m`],
    ["Speed", `${num(Math.hypot(...f.vel), Math.hypot(...f.vel) < 100 ? 1 : 0)} m/s`],
    ["Mach", num(f.mach, 2)],
    ["Propellant", `${num(f.prop / 1000, 1)} t`],
  ];
  if (f.phase === "landing burn") {
    if (f.tgo > 0) rows.push(["Touchdown in", `${num(f.tgo, 1)} s`]);
    if (plan) rows.push(["Plan solved in", `${num(plan.solveMs)} ms`]);
  } else if (f.phase !== "shutdown") rows.push(["Predicted miss", `${num(Math.hypot(f.miss[0], f.miss[1]))} m`]);
  $("#numbers").innerHTML = rows.map(([k, v]) => `<dt>${k}</dt><dd>${v}</dd>`).join("");
  const seen = events.filter((e) => e.t <= now + 0.01).slice(-5);
  const key = seen.map((e) => e.t + e.text).join();
  if (key !== logged) {
    logged = key;
    $("#log").innerHTML = seen.map((e) => `<li class="${e.kind}"><span>${e.t.toFixed(1)}</span>${e.text}</li>`).join("");
  }
  $("#shot").textContent = SHOT[view.shot] + (Math.abs(rate - 1) > 0.08 && !paused ? `, ${rate.toFixed(1)}× speed` : "") + (paused ? ", paused" : "") + (live() || outcome ? "" : ", replay");
};

const showVerdict = (o: Outcome) => {
  verdictFor = runId;
  const v = $("#verdict");
  v.className = o.success ? "" : "bad";
  v.innerHTML = `<h2>${o.text}</h2><p>${o.success
    ? `${num(o.propLeft / 1000, 1)} t of propellant left. Peak ${num(peak?.gload ?? 0, 1)} g and ${num((peak?.qbar ?? 0) / 1000)} kPa.`
    : `${broken.size ? `Broken on the way down: ${[...broken].map((b) => FAIL[b]).join(", ")}.` : "Nothing was broken on purpose. This weather and vehicle were enough."}`}</p>
    <div><button class="btn" id="again">Fly the next one</button><button class="btn quiet" id="rewind">Watch the landing again</button></div>`;
  v.hidden = false;
  $("#again").onclick = () => { scenario = { ...scenario, seed: scenario.seed + 1 }; preset = []; launch(); };
  $("#rewind").onclick = () => { v.hidden = true; verdictFor = -1; view.reset(scenario.site); shownPlan = shownPred = null; now = Math.max(0, head - 22); paused = false; };
};

/* ---------- timeline ---------- */

const PHASE_SHORT: Record<string, string> = { coast: "Fall", "entry burn": "Entry burn", glide: "Grid fins", "landing burn": "Landing burn", shutdown: "Down" };
const trackEl = $<HTMLCanvasElement>("#track");
const spanT = () => Math.max(outcome ? head : 130, head);
const track = () => {
  const d = Math.min(devicePixelRatio, 2), W = trackEl.clientWidth, H = trackEl.clientHeight;
  if (trackEl.width !== Math.round(W * d)) { trackEl.width = Math.round(W * d); trackEl.height = Math.round(H * d); }
  const g = trackEl.getContext("2d")!;
  g.setTransform(d, 0, 0, d, 0, 0);
  g.fillStyle = "#e9ede4"; g.fillRect(0, 0, W, H);
  const T = spanT(), pad = 16;
  const X = (t: number) => pad + (t / T) * (W - 2 * pad);
  g.font = "11px B612, sans-serif"; g.textBaseline = "middle";
  // Height against time, as a filled silhouette, with each phase named under it
  const n = lower(frames, head);
  if (n > 2) {
    const top = frames[0].alt;
    g.fillStyle = "#cfdacf";
    g.beginPath(); g.moveTo(X(frames[0].t), H - 1);
    const st = Math.max(1, Math.floor(n / 500));
    for (let i = 0; i < n; i += st) g.lineTo(X(frames[i].t), H - 1 - Math.sqrt(Math.max(frames[i].alt, 0) / top) * (H - 8));
    g.lineTo(X(frames[n - 1].t), H - 1); g.fill();
  }
  let start = 0;
  for (let i = 1; i <= n; i++) {
    if (i < n && frames[i].phase === frames[start].phase) continue;
    const x0 = X(frames[start].t), x1 = X(frames[Math.min(i, n - 1)].t);
    const name = PHASE_SHORT[frames[start].phase] ?? "";
    if (start) { g.fillStyle = "#52626a"; g.fillRect(Math.round(x0), 4, 1, H - 8); }
    if (g.measureText(name).width + 12 < x1 - x0) { g.fillStyle = "#1d2a33"; g.textAlign = "left"; g.fillText(name, x0 + 6, H / 2 + 1); }
    start = i;
  }
  for (const e of events) if (e.kind !== "info") { g.fillStyle = e.kind === "fault" ? "#c4392b" : "#1d2a33"; g.beginPath(); g.moveTo(X(e.t) - 4, 2); g.lineTo(X(e.t) + 4, 2); g.lineTo(X(e.t), 9); g.fill(); }
  g.fillStyle = "#c4392b";
  g.fillRect(Math.round(X(now)) - 1, 0, 2, H);
  trackEl.setAttribute("aria-valuenow", now.toFixed(1)); trackEl.setAttribute("aria-valuemin", "0"); trackEl.setAttribute("aria-valuemax", head.toFixed(1));
};
const seek = (t: number) => {
  const to = clamp(t, 0, head);
  if (to < now - 0.5 || $("#verdict").hidden === false) { view.reset(scenario.site); shownPlan = shownPred = null; }
  now = to;
  if (now < head - 0.1) { $("#verdict").hidden = true; verdictFor = -1; }
  renderFaults();
};
trackEl.addEventListener("pointerdown", (e) => { trackEl.setPointerCapture(e.pointerId); seek(((e.offsetX - 16) / (trackEl.clientWidth - 32)) * spanT()); });
trackEl.addEventListener("pointermove", (e) => { if (e.buttons) seek(((e.offsetX - 16) / (trackEl.clientWidth - 32)) * spanT()); });
trackEl.addEventListener("keydown", (e) => { if (e.key === "ArrowLeft") seek(now - 2); if (e.key === "ArrowRight") seek(now + 2); });

const bar = $("#stripbar");
const renderBar = () => {
  bar.innerHTML = `<div class="pick" role="group" aria-label="Charts">${TABS.map((t, i) => `<button aria-pressed="${i === strip.tab}" data-tab="${i}">${t.name}</button>`).join("")}</div>
    <div class="pick" role="group" aria-label="Time shown"><button aria-pressed="${strip.window !== null}" data-w="30">Last 30 s</button><button aria-pressed="${strip.window === null}" data-w="0">Whole flight</button></div>
    <div class="key">${TABS[strip.tab].key.map((k) => `<span><i class="${k.kind}" style="${k.kind === "line" ? "border-color" : "background"}:${k.color}"></i>${k.label}</span>`).join("")}</div>`;
  bar.querySelectorAll<HTMLButtonElement>("[data-tab]").forEach((b) => { b.onclick = () => { strip.setTab(+b.dataset.tab!); renderBar(); }; });
  bar.querySelectorAll<HTMLButtonElement>("[data-w]").forEach((b) => { b.onclick = () => { strip.window = +b.dataset.w! || null; renderBar(); }; });
};

/* ---------- side panel ---------- */

const FAULTS: { kind: FailureKind; name: string; hint: string }[] = [
  { kind: "engineOut", name: "Kill an engine", hint: "Stops the engine that's burning, or the centre one if none is" },
  { kind: "thrustLoss", name: "Weak thrust", hint: "Every engine drops to 75% of what it's asked for" },
  { kind: "gimbalStuck", name: "Jam the gimbal", hint: "The burning engine can no longer swivel" },
  { kind: "finsStuck", name: "Freeze the fins", hint: "Grid fins stay wherever they are now" },
  { kind: "gpsLoss", name: "Lose GPS", hint: "Click again to bring it back" },
  { kind: "radarLoss", name: "Lose the radar", hint: "Click again to bring it back" },
  { kind: "imuFault", name: "Corrupt the IMU", hint: "Gyro bias jumps and noise grows 25 times. Click again to fix it" },
  { kind: "windShear", name: "Wind shear", hint: "A sudden gust from a random side" },
];
const SENSOR_FAULT = new Set<FailureKind>(["gpsLoss", "radarLoss", "imuFault"]);
const syncBroken = () => {
  for (const p of preset) if (events.some((e) => e.kind === "fault") && head > 0) broken.add(p.kind);
  renderFaults();
};
const trip = (k: FailureKind) => {
  if (outcome || !live()) return;
  if (SENSOR_FAULT.has(k) && broken.has(k)) { broken.delete(k); send({ type: "repair", kind: k as "gpsLoss" }); }
  else { broken.add(k); send({ type: "fail", kind: k }); }
  paused = false;
  renderFaults();
};
const renderFaults = () => {
  const box = document.querySelector("#faults");
  if (!box) return;
  const off = !!outcome || !live();
  box.querySelectorAll<HTMLButtonElement>("button").forEach((b) => {
    const k = b.dataset.k as FailureKind;
    b.classList.toggle("on", broken.has(k));
    b.disabled = off || (broken.has(k) && !SENSOR_FAULT.has(k) && k !== "windShear" && k !== "engineOut");
  });
};
setInterval(() => { if (page === "fly") renderFaults(); }, 500);

const picker = (id: string, label: string, opts: [string, string][], value: string) =>
  `<div class="pick" id="${id}" role="group" aria-label="${label}">${opts.map(([v, t]) => `<button data-v="${v}" aria-pressed="${v === value}">${t}</button>`).join("")}</div>`;
const onPick = (id: string, fn: (v: string) => void) => {
  const el = document.querySelector(`#${id}`);
  el?.querySelectorAll<HTMLButtonElement>("button").forEach((b) => {
    b.onclick = () => { el.querySelectorAll("button").forEach((o) => o.setAttribute("aria-pressed", String(o === b))); fn(b.dataset.v!); };
  });
};
const slider = (id: string, label: string, min: number, max: number, step: number, v: number, unit: string) =>
  `<div class="row"><label for="${id}">${label}</label><output id="${id}-o">${v} ${unit}</output><input type="range" id="${id}" min="${min}" max="${max}" step="${step}" value="${v}" data-u="${unit}"></div>`;
const onSlide = (id: string, fn: (v: number) => void) => {
  const el = $<HTMLInputElement>(`#${id}`);
  el.oninput = () => { $(`#${id}-o`).textContent = `${el.value} ${el.dataset.u}`; fn(+el.value); };
};

const mcForm = { n: 100, workers: 1, failure: "", alt: 3000 };
const side = $("#side");
const renderSide = () => {
  const nav = `<nav>${(["fly", "mc", "about"] as const).map((p) => `<button data-p="${p}" ${p === page ? 'aria-current="page"' : ""}>${{ fly: "Fly", mc: "Landing odds", about: "How it works" }[p]}</button>`).join("")}</nav>`;
  if (page === "fly") {
    side.innerHTML = `${nav}
      <h2>Break something</h2><p>Then see if it still lands.</p>
      <div class="faults" id="faults">${FAULTS.map((f) => `<button data-k="${f.kind}" title="${f.hint}"><i></i><span>${f.name}</span></button>`).join("")}</div>
      <h2>Next flight</h2>
      ${picker("site", "Landing on", [["pad", "Land"], ["ship", "Drone ship"]], scenario.site)}
      ${slider("wind", "Surface wind", 0, 20, 1, scenario.wind.surfaceSpeed, "m/s")}
      ${slider("jet", "Jet stream", 0, 80, 5, Math.round(scenario.wind.jetSpeed / 5) * 5, "m/s")}
      ${scenario.site === "ship" ? slider("sea", "Sea state", 0, 3, 0.5, scenario.seaState, "×") : ""}
      <div class="row"><label for="seed">Flight number</label><input type="number" id="seed" min="1" value="${scenario.seed}"></div>
      <button class="btn wide" id="go">Fly it</button>
      <h2>Playback and camera</h2>
      ${picker("speed", "Speed", [["auto", "Auto"], ["0.25", "¼×"], ["1", "1×"], ["4", "4×"], ["pause", "Pause"]], paused ? "pause" : String(speed))}
      ${picker("cam", "Camera", [["director", "Auto"], ["chase", "Chase"], ["tracker", "Ground"], ["onboard", "On board"]], view.mode)}
      <label class="check"><input type="checkbox" id="guide" ${view.showGuidance ? "checked" : ""}>Show plan and forces</label>
      ${picker("light", "Light", [["dusk", "Low sun"], ["day", "Midday"], ["night", "Night"]], light)}
`;
    side.querySelectorAll<HTMLButtonElement>("#faults button").forEach((b) => { b.onclick = () => trip(b.dataset.k as FailureKind); });
    onPick("speed", (v) => { paused = v === "pause"; if (!paused) speed = v === "auto" ? "auto" : +v; });
    onPick("cam", (v) => { view.mode = v as CameraMode; });
    onPick("light", (v) => { light = v as Light; view.setLight(light); });
    onPick("site", (v) => { scenario = { ...scenario, site: v as "pad" | "ship" }; preset = []; launch(); });
    onSlide("wind", (v) => { scenario = { ...scenario, wind: { ...scenario.wind, surfaceSpeed: v } }; });
    onSlide("jet", (v) => { scenario = { ...scenario, wind: { ...scenario.wind, jetSpeed: v } }; });
    if (scenario.site === "ship") onSlide("sea", (v) => { scenario = { ...scenario, seaState: v }; });
    $<HTMLInputElement>("#guide").onchange = (e) => { view.showGuidance = (e.target as HTMLInputElement).checked; };
    $<HTMLInputElement>("#seed").onchange = (e) => { scenario = { ...scenario, seed: Math.max(1, Math.round(+(e.target as HTMLInputElement).value) || 1) }; };
    $("#go").onclick = () => { preset = []; launch(); };
    renderFaults();
  } else if (page === "mc") {
    side.innerHTML = `${nav}
      <h2>Fly many at once</h2><p>Runs quietly in the background. Expect a few seconds per flight.</p>
      ${picker("msite", "Landing on", [["pad", "Land"], ["ship", "Drone ship"]], mc.cfg.site)}
      ${slider("mwind", "Strongest surface wind", 0, 20, 1, mc.cfg.maxSurfaceWind, "m/s")}
      <div class="row"><label for="mfail">Break</label><select id="mfail" style="width:142px"><option value="">Nothing</option>${FAULTS.map((f) => `<option value="${f.kind}" ${f.kind === mcForm.failure ? "selected" : ""}>${f.name}</option>`).join("")}</select></div>
      ${slider("malt", "Break it at", 500, 12000, 500, mcForm.alt, "m")}
      ${slider("mn", "Flights", 20, 500, 20, mcForm.n, "")}
      <button class="btn wide" id="mgo">${mc.running ? `Stop (${mc.rows.length} flown)` : "Fly them"}</button>`;
    const form: McConfig = { ...DEFAULT_MC, site: mc.cfg.site, maxSurfaceWind: mc.cfg.maxSurfaceWind };
    onPick("msite", (v) => { form.site = v as "pad"; });
    onSlide("mwind", (v) => { form.maxSurfaceWind = v; });
    onSlide("malt", (v) => { mcForm.alt = v; });
    onSlide("mn", (v) => { mcForm.n = v; });
    $<HTMLSelectElement>("#mfail").onchange = (e) => { mcForm.failure = (e.target as HTMLSelectElement).value; };
    $("#mgo").onclick = () => {
      if (mc.running) { mc.stop(); mc.draw(); renderSide(); return; }
      mc.start({ ...form, failure: mcForm.failure ? { kind: mcForm.failure as FailureKind, alt: mcForm.alt } : null }, mcForm.n, mcForm.workers);
      renderSide();
    };
  } else side.innerHTML = `${nav}<h2>Try this first</h2><p>Kill the engine at about 4 km up and watch it hand over to the outer pair.</p><p>Pick Weak thrust early in the landing burn. It often lights all three engines to save itself.</p><p>Lose GPS early, then watch the blue band widen under Estimation error.</p>`;
  side.querySelectorAll<HTMLButtonElement>("nav button").forEach((b) => { b.onclick = () => show(b.dataset.p as typeof page); });
};
mc.onChange = () => { const b = document.querySelector("#mgo"); if (b) b.textContent = mc.running ? `Stop (${mc.rows.length} flown)` : "Fly them"; };
mc.onReplay = (cfg, seed) => {
  mc.stop();
  const sc = mcScenario(cfg, seed);
  preset = sc.failuresAt as typeof preset ?? [];
  scenario = { ...sc, failuresAt: [] };
  show("fly");
  launch();
};

const show = (p: typeof page) => {
  page = p;
  $("#mc").hidden = p !== "mc";
  $("#about").hidden = p !== "about";
  $("#app").classList.toggle("no-strip", p !== "fly");
  if (p === "about" && !$("#about").firstChild) $("#about").innerHTML = ABOUT;
  if (p === "mc") { if (!mc.rows.length) void mc.load().then(renderSide); mc.draw(); }
  renderSide();
  fit();
};
const togglePause = () => { paused = !paused; renderSide(); };
window.addEventListener("keydown", (e: KeyboardEvent) => {
  if (e.target instanceof HTMLInputElement || e.target instanceof HTMLSelectElement || page !== "fly") return;
  if (e.key === " ") { e.preventDefault(); togglePause(); }
  const cam = ({ 1: "director", 2: "chase", 3: "tracker", 4: "onboard" } as Record<string, CameraMode>)[e.key];
  if (cam) { view.mode = cam; renderSide(); }
});
const fit = () => { const s = $("#stage"); view.resize(s.clientWidth, s.clientHeight); if (page === "mc") mc.draw(); };
new ResizeObserver(fit).observe($("#stage"));

// For checking the picture from outside: jump to a moment without waiting for it
(window as unknown as { sim: unknown }).sim = {
  seek, view, frames: () => frames, head: () => head, outcome: () => outcome, tilt: () => { const f = sample(now); return f ? tiltOf(f.q) / DEG : 0; },
  setSpeed: (s: number | "auto") => { speed = s; }, pause: togglePause,
};

renderBar();
launch();
requestAnimationFrame(tick);
if (params.has("page")) show(params.get("page") as typeof page);
