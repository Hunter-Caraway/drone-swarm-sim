import { spawnSync } from "node:child_process";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";
const d = join(dirname(fileURLToPath(import.meta.url)), "..");
const r = spawnSync("node", [join(d, "dist/unit.mjs")], { stdio: "inherit" });
process.exit(r.status ?? 1);
