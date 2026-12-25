/**
 * Monte Carlo from the command line, on one low-priority worker by default.
 *   npm run mc -- --n 500 --site pad --workers 2 --out public/mc-pad.json
 *   --failure engineOut --failAlt 3000     inject a failure at a height
 *   --start 1                              first seed
 */
import { Worker, isMainThread, parentPort, workerData } from "node:worker_threads";
import { writeFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import { DEFAULT_MC, mcRun, summarize, type McConfig, type McRow } from "../src/core/montecarlo.ts";

if (isMainThread) {
  const arg = (k: string, d: string) => { const i = process.argv.indexOf("--" + k); return i > 0 ? process.argv[i + 1] : d; };
  const n = +arg("n", "100"), start = +arg("start", "1"), workers = +arg("workers", "1");
  const fk = arg("failure", "");
  const cfg: McConfig = {
    ...DEFAULT_MC, site: arg("site", "pad") as McConfig["site"], seaState: +arg("sea", "1"), dispersion: +arg("disp", "1"),
    maxSurfaceWind: +arg("wind", String(DEFAULT_MC.maxSurfaceWind)), maxJet: +arg("jet", String(DEFAULT_MC.maxJet)),
    failure: fk ? { kind: fk as never, alt: +arg("failAlt", "3000") } : null,
  };
  const rows: McRow[] = [];
  let next = start;
  const t0 = Date.now();
  await Promise.all(Array.from({ length: workers }, () => new Promise<void>((done, bad) => {
    const w = new Worker(fileURLToPath(import.meta.url), { workerData: cfg });
    const feed = () => { if (next < start + n) w.postMessage(next++); else { void w.terminate(); done(); } };
    w.on("message", (r: McRow) => { rows.push(r); feed(); });
    w.on("error", bad);
    feed();
  })));
  rows.sort((a, b) => a.seed - b.seed);
  const s = summarize(rows);
  if (arg("quiet", "") === "") for (const r of rows.filter((r) => !r.success)) console.log(`  seed ${r.seed}: ${r.text}  (wind ${r.wind.toFixed(0)}, vz ${r.vz.toFixed(1)}, off ${r.x.toFixed(0)},${r.y.toFixed(0)}, prop ${r.prop.toFixed(0)}, plan fails ${r.rejected})`);
  const avg = (f: (r: McRow) => number) => (rows.reduce((a, r) => a + f(r), 0) / rows.length);
  console.log(`${cfg.site}${fk ? ` ${fk}@${cfg.failure!.alt}` : ""}: ${s.landed}/${s.n} landed (${(100 * s.rate).toFixed(1)}%, 95% CI ${(100 * s.ci[0]).toFixed(1)}-${(100 * s.ci[1]).toFixed(1)}%)  CEP ${s.cep.toFixed(1)} m  95% within ${s.r95.toFixed(1)} m  vz mean ${s.meanVz.toFixed(1)} worst ${s.worstVz.toFixed(1)} m/s  prop left ${avg((r) => r.prop).toFixed(0)} kg  max g ${Math.max(...rows.map((r) => r.g)).toFixed(1)}  ${((Date.now() - t0) / 1000).toFixed(0)} s`);
  console.log("  " + Object.entries(s.causes).map(([k, v]) => `${k} ${v}`).join(", "));
  const out = arg("out", "");
  if (out) writeFileSync(out, JSON.stringify({ config: cfg, seeds: [start, start + n - 1], generated: new Date().toISOString().slice(0, 10), rows: rows.map((r) => ({ ...r, x: +r.x.toFixed(2), y: +r.y.toFixed(2), vz: +r.vz.toFixed(2), vh: +r.vh.toFixed(2), tilt: +r.tilt.toFixed(4), prop: Math.round(r.prop), t: +r.t.toFixed(1), qbar: Math.round(r.qbar), g: +r.g.toFixed(2), wind: +r.wind.toFixed(1), nav: +r.nav.toFixed(2) })) }));
} else {
  const cfg = workerData as McConfig;
  parentPort!.on("message", (seed: number) => parentPort!.postMessage(mcRun(cfg, seed)));
}
