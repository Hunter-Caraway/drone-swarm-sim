// Bundles the browser app (and optionally the node unit tests) with esbuild.
import { build } from "esbuild";
const tests = process.argv.includes("--tests");
await build({ entryPoints: ["src/main.ts"], bundle: true, format: "iife", outfile: "dist/app.js", sourcemap: false, logLevel: "warning" });
if (tests) {
  await build({ entryPoints: ["tests/unit.ts"], bundle: true, format: "esm", platform: "node", outfile: "dist/unit.mjs", logLevel: "warning" });
}
