// Runs the bundled node unit tests (built by `node build.mjs --tests`). `node tests/run.mjs [name]`, default: the skeleton tests.
import { spawnSync } from "node:child_process";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";
const d = join(dirname(fileURLToPath(import.meta.url)), "..");
const r = spawnSync("node", [join(d, `dist/${process.argv[2] ?? "unit"}.mjs`)], { stdio: "inherit" });
process.exit(r.status ?? 1);
