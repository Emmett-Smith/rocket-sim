import { mcRun, type McConfig } from "./core/montecarlo.ts";

self.onmessage = (e: MessageEvent<{ cfg: McConfig; seed: number; id: number }>) => {
  const { cfg, seed, id } = e.data;
  (self as unknown as Worker).postMessage({ id, row: mcRun(cfg, seed) });
};
