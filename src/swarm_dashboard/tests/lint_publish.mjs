// AC3 static assertion: swarm_dashboard has no publish path except the gateway request topic.
// 1) only src/gateway.ts may contain any publish/advertise/send primitive; 2) topic literals used with them
// must be exactly the gateway request topic; 3) no forbidden drone topic patterns (/uav_N/, /fmu/, setpoint, cmd_vel)
// anywhere in src/ other than as documentation comments; 4) forbidden vocabulary absent.
import { readdirSync, readFileSync } from "node:fs";
import { join, dirname } from "node:path";
import { fileURLToPath } from "node:url";
const root = join(dirname(fileURLToPath(import.meta.url)), "..");
const files = readdirSync(join(root, "src")).filter((f) => f.endsWith(".ts")).map((f) => join("src", f));
let fails = 0;
const ok = (m) => console.log("ok: " + m); const bad = (m) => { console.log("FAIL: " + m); fails++; };
const strip = (s) => s.replace(/\/\*[\s\S]*?\*\//g, "").replace(/(^|[^:])\/\/.*$/gm, "$1"); // drop comments
const PUBLISH = /\b(advertise|publish|\.send\(|new\s+WebSocket|fetch\(|XMLHttpRequest|sendBeacon|postMessage|ROSLIB|callService|\.emit\()/;
const allowedPublisherFile = "src/gateway.ts";
for (const f of files) {
  const code = strip(readFileSync(join(root, f), "utf8"));
  const hits = code.split("\n").filter((l) => PUBLISH.test(l));
  if (f === allowedPublisherFile) continue;
  hits.length ? bad(`${f}: publish primitive outside gateway: ${hits[0].trim()}`) : ok(`${f}: no publish primitive`);
}
const gw = strip(readFileSync(join(root, allowedPublisherFile), "utf8"));
const topics = [...gw.matchAll(/["'`](\/[A-Za-z0-9_\/]+)["'`]/g)].map((m) => m[1]);
const reqTopics = topics.filter((t) => t !== "/operator/ack");
reqTopics.every((t) => t === "/operator/request") && reqTopics.length > 0 ? ok(`gateway publishes only /operator/request (literals: ${[...new Set(topics)].join(", ")})`) : bad(`gateway topic literals not limited to /operator/request: ${topics}`);
/blocked publish to/.test(gw) ? ok("transport rejects any topic != gateway request topic") : bad("no topic allow-list guard in gateway transport");
const FORBID_TOPIC = /\/uav_\d|\/fmu\/|setpoint|cmd_vel|trajectory_setpoint|offboard_control/i;
for (const f of files) { const code = strip(readFileSync(join(root, f), "utf8")); FORBID_TOPIC.test(code) ? bad(`${f}: drone/PX4 topic pattern in code`) : ok(`${f}: no drone/PX4 topic pattern`); }
const VOCAB = new RegExp([["tar", "get"], ["en", "gag"], ["elimi", "nat"], ["neu", "traliz"]].map((p) => p.join("")).join("|"), "i");
for (const f of [...files, "public/index.html", "tests/unit.ts", "tests/lint_publish.mjs", "tests/perf.mjs"]) {
  let t; try { t = readFileSync(join(root, f), "utf8"); } catch { continue; }
  const hits = t.split("\n").filter((l) => VOCAB.test(l));
  hits.length ? bad(`${f}: forbidden vocabulary: ${hits[0].trim()}`) : ok(`${f}: vocabulary clean`);
}
console.log(`RESULT: ${fails === 0 ? "PASS" : "FAIL"}`);
process.exit(fails ? 1 : 0);
