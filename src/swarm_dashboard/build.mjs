// Bundles the browser app into dist/ (a servable folder) and optionally the node unit tests, with esbuild.
import { build } from "esbuild";
import { copyFileSync } from "node:fs";
const tests = process.argv.includes("--tests");
await build({ entryPoints: ["src/main.ts"], bundle: true, format: "iife", outfile: "dist/app.js", sourcemap: false, logLevel: "warning" });
copyFileSync("public/index.html", "dist/index.html");
if (tests) {
  for (const name of ["unit", "unit_live", "unit_controls"]) {
    await build({ entryPoints: [`tests/${name}.ts`], bundle: true, format: "esm", platform: "node", outfile: `dist/${name}.mjs`, logLevel: "warning" });
  }
}
