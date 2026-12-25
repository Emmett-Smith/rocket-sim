import { defineConfig } from "vite";
export default defineConfig({ base: "./", worker: { format: "es" }, build: { target: "es2022", chunkSizeWarningLimit: 1200 }, server: { host: "127.0.0.1" } });
