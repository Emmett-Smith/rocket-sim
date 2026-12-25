/**
 * Flies the Monte Carlo sets the "Landing odds" page shows, one after another on one low-priority
 * worker, into public/mc. Takes about half an hour.  nice -n 19 node scripts/catalogue.ts [scale]
 */
import { execFileSync } from "node:child_process";
import { existsSync, mkdirSync, readFileSync, writeFileSync } from "node:fs";
import type { McEntry, McFile } from "../src/ui/mc.ts";

const scale = +(process.argv[2] ?? 1);
const SETS: [string, "pad" | "ship", string, number, number][] = [
  ["Nothing, on land", "pad", "", 0, 200],
  ["Nothing, drone ship", "ship", "", 0, 200],
  ["Engine out at 4 km", "pad", "engineOut", 4000, 40],
  ["Engine out at 1.5 km", "pad", "engineOut", 1500, 40],
  ["Thrust down to 75% at 4 km", "pad", "thrustLoss", 4000, 40],
  ["Gimbal stuck at 4 km", "pad", "gimbalStuck", 4000, 40],
  ["Fins frozen at 12 km", "pad", "finsStuck", 12000, 40],
  ["GPS lost at 20 km", "pad", "gpsLoss", 20000, 40],
  ["Radar lost at 4 km", "pad", "radarLoss", 4000, 40],
  ["IMU fault at 8 km", "pad", "imuFault", 8000, 40],
  ["Wind shear at 1.5 km", "pad", "windShear", 1500, 40],
];
mkdirSync("public/mc", { recursive: true });
const index: McEntry[] = [];
for (const [label, site, failure, alt, n0] of SETS) {
  const n = Math.max(4, Math.round(n0 * scale));
  const file = `${site}${failure ? `-${failure}-${alt}` : ""}.json`;
  const args = ["scripts/montecarlo.ts", "--n", String(n), "--site", site, "--workers", "1", "--out", `public/mc/${file}`];
  if (failure) args.push("--failure", failure, "--failAlt", String(alt));
  console.log(execFileSync("node", args, { encoding: "utf8" }));
  if (!existsSync(`public/mc/${file}`)) continue;
  const f: McFile = JSON.parse(readFileSync(`public/mc/${file}`, "utf8"));
  index.push({ file, label, site, failure: (failure || null) as McEntry["failure"], alt: alt || null, n: f.rows.length, landed: f.rows.filter((r) => r.success).length });
  writeFileSync("public/mc/index.json", JSON.stringify(index, null, 1)); // after every set, so a partial run still shows
}
