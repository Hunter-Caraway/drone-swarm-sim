// Static assertion (WP-06 AC3, WP-06L AC4): swarm_dashboard has no publish path except the gateway request topic.
// 1) only src/gateway.ts and src/rosbridge.ts may contain a publish/advertise/send primitive; 2) the transport has exactly one
// guarded socket write and a closed set of rosbridge ops; 3) no drone-command / PX4 / simulator topic patterns in src/ (comments
// excluded); 4) forbidden vocabulary absent. The runtime guard itself is tested in unit_live.ts and live.mjs.
import { readdirSync, readFileSync } from "node:fs";
import { join, dirname } from "node:path";
import { fileURLToPath } from "node:url";
const root = join(dirname(fileURLToPath(import.meta.url)), "..");
const files = readdirSync(join(root, "src")).filter((f) => f.endsWith(".ts")).map((f) => join("src", f));
let fails = 0;
const ok = (m) => console.log("ok: " + m); const bad = (m) => { console.log("FAIL: " + m); fails++; };
const strip = (s) => s.replace(/\/\*[\s\S]*?\*\//g, "").replace(/(^|[^:])\/\/.*$/gm, "$1"); // drop comments
const PUBLISH = /\b(advertise|publish|new\s+WebSocket|fetch\(|XMLHttpRequest|sendBeacon|postMessage|ROSLIB|callService|EventSource|RTCPeerConnection)|\.send\(|\.emit\(/;
// gateway.ts = the request builder; rosbridge.ts = the one socket owner, guarded at runtime. config.ts may GET its config file only.
const GATEWAY = "src/gateway.ts", TRANSPORT = "src/rosbridge.ts";
const codeOf = (f) => strip(readFileSync(join(root, f), "utf8"));
for (const f of files) {
  if (f === GATEWAY || f === TRANSPORT) continue;
  let hits = codeOf(f).split("\n").filter((l) => PUBLISH.test(l));
  if (f === "src/config.ts") hits = hits.filter((l) => !/await fetch\("config\.json"\);/.test(l));
  hits.length ? bad(`${f}: publish primitive outside gateway/transport: ${hits[0].trim()}`) : ok(`${f}: no publish primitive`);
}
const gw = codeOf(GATEWAY);
const topics = [...gw.matchAll(/["'`](\/[A-Za-z0-9_\/]+)["'`]/g)].map((m) => m[1]);
const reqTopics = topics.filter((t) => t !== "/operator/ack");
reqTopics.every((t) => t === "/operator/request") && reqTopics.length > 0 ? ok(`gateway publishes only /operator/request (literals: ${[...new Set(topics)].join(", ")})`) : bad(`gateway topic literals not limited to /operator/request: ${topics}`);
/blocked publish to/.test(gw) ? ok("mock transport rejects any topic != gateway request topic") : bad("no topic allow-list guard in the mock transport");
const tr = codeOf(TRANSPORT);
const count = (re) => (tr.match(re) ?? []).length;
count(/#ws[?!]?\.send\(/g) === 1 && /checkOutbound\(text\);[^\n]*\n[^\n]*\n\s*this\.#ws\.send\(text\);/.test(tr)
  ? ok("transport: exactly one socket write, immediately after checkOutbound on the same text") : bad("transport: socket write is not the single guarded one");
count(/new\s+WebSocket/g) === 1 && !/fetch\(|XMLHttpRequest|sendBeacon/.test(tr) ? ok("transport: one socket constructor, no other I/O") : bad("transport: unexpected I/O primitive");
/if \(f\.topic !== GATEWAY_REQUEST_TOPIC\) throw new PublishBlocked/.test(tr) && /default:\s*\n\s*throw new PublishBlocked/.test(tr)
  ? ok("transport: runtime guard present (topic allow-list, unknown ops refused)") : bad("transport: runtime guard missing");
const ops = [...new Set([...tr.matchAll(/(?:op:|case)\s*"([a-z_]+)"/g)].map((m) => m[1]))].sort().join(",");
ops === "advertise,publish,subscribe,unsubscribe" ? ok(`transport: rosbridge ops limited to ${ops}`) : bad(`transport: unexpected rosbridge ops: ${ops}`);
!/["'`]\/[A-Za-z]/.test(tr) ? ok("transport: no topic literals (request topic imported from gateway)") : bad("transport: topic literal in transport");
const FORBID_TOPIC = /\/uav_\d|\/fmu\/|setpoint|cmd_vel|trajectory_setpoint|offboard_control|\/sim\/|["'`]\/clock|ground_truth/i;
for (const f of files) { FORBID_TOPIC.test(codeOf(f)) ? bad(`${f}: drone-command / PX4 / simulator topic pattern in code`) : ok(`${f}: no drone-command / PX4 / simulator topic pattern`); }
const suffixes = [...codeOf("src/live.ts").matchAll(/suffix: "([^"]+)"/g)].map((m) => m[1]).sort().join(",");
suffixes === "agent/status,cmd/active_source,safety/events" ? ok(`live: per-vehicle subscriptions limited to ${suffixes}`) : bad(`live: unexpected subscriptions: ${suffixes}`);
const VOCAB = new RegExp([["tar", "get"], ["en", "gag"], ["elimi", "nat"], ["neu", "traliz"]].map((p) => p.join("")).join("|"), "i");
for (const f of [...files, "public/index.html", "scripts/hud_up.sh", "README.md", "../swarm_bringup/launch/hud.launch.py", ...readdirSync(join(root, "tests")).map((f) => join("tests", f))]) {
  let t; try { t = readFileSync(join(root, f), "utf8"); } catch { continue; }
  const hits = t.split("\n").filter((l) => VOCAB.test(l));
  hits.length ? bad(`${f}: forbidden vocabulary: ${hits[0].trim()}`) : ok(`${f}: vocabulary clean`);
}
console.log(`RESULT: ${fails === 0 ? "PASS" : "FAIL"}`);
process.exit(fails ? 1 : 0);
