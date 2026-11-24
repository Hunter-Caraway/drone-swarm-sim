// AC1 headless perf: serve dist+public, drive headless Chromium over CDP (real-time rAF, software rendering),
// let the HUD run ?perf=<secs> per vehicle count and read the fps report from #perf.
// Usage: node tests/perf.mjs <seconds> <minFps> <chromium-bin>
import { createServer } from "node:http";
import { readFileSync, mkdtempSync } from "node:fs";
import { spawn } from "node:child_process";
import { tmpdir } from "node:os";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";
const root = join(dirname(fileURLToPath(import.meta.url)), "..");
const [secs = "4", minFps = "30", bin = "chromium"] = process.argv.slice(2);
const srv = createServer((req, res) => {
  const p = req.url.split("?")[0];
  try { const f = p === "/app.js" ? join(root, "dist/app.js") : join(root, "public/index.html");
    res.writeHead(200, { "content-type": p === "/app.js" ? "text/javascript" : "text/html" }); res.end(readFileSync(f)); } catch { res.writeHead(404); res.end(); }
}).listen(0, "127.0.0.1");
await new Promise((r) => srv.once("listening", r));
const port = srv.address().port; const dbg = 9300 + Math.floor(Math.random() * 500);
const prof = mkdtempSync(join(tmpdir(), "wp06-chromium-"));
const ch = spawn(bin, ["--headless=new", "--no-sandbox", "--disable-gpu", "--disable-extensions", "--disable-background-networking", "--no-first-run", `--user-data-dir=${prof}`, `--remote-debugging-port=${dbg}`, "--window-size=1400,900", "about:blank"], { stdio: "ignore" });
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
let fails = 0;
let last; async function jget(path, method = "GET") { for (let i = 0; i < 50; i++) { try { return await (await fetch(`http://127.0.0.1:${dbg}${path}`, { method })).json(); } catch (e) { last = e; await sleep(200); } } throw new Error("chromium debug port unreachable: " + last); }
async function run(n) {
  const tab = await jget("/json/new?about:blank", "PUT");
  const ws = new WebSocket(tab.webSocketDebuggerUrl); await new Promise((r) => ws.addEventListener("open", r));
  let id = 0; const pend = new Map();
  ws.addEventListener("message", (m) => { const d = JSON.parse(m.data); pend.get(d.id)?.(d); });
  const evalJs = (expr) => new Promise((res) => { const i = ++id; pend.set(i, res); ws.send(JSON.stringify({ id: i, method: "Runtime.evaluate", params: { expression: expr, returnByValue: true } })); });
  await evalJs(`location.href = ${JSON.stringify(`http://127.0.0.1:${port}/?n=${n}&perf=${secs}`)}`);
  let rep = null; const deadline = Date.now() + (Number(secs) + 20) * 1000;
  while (Date.now() < deadline) { const r = await evalJs("document.getElementById('perf')&&document.getElementById('perf').textContent"); const v = r.result?.result?.value; if (v) { rep = JSON.parse(v); break; } await sleep(500); }
  ws.close(); await fetch(`http://127.0.0.1:${dbg}/json/close/${tab.id}`).catch(() => {});
  if (!rep) { console.log(`FAIL: ${n} vehicles: no perf report`); fails++; return; }
  const pass = rep.fps >= Number(minFps);
  console.log(`${pass ? "ok" : "FAIL"}: ${n} vehicles fps=${rep.fps.toFixed(1)} (>= ${minFps}) frames=${rep.frames} maxFrameMs=${rep.maxFrameMs.toFixed(1)} meanWorkMs=${rep.meanWorkMs.toFixed(2)} over ${rep.seconds.toFixed(1)}s`);
  if (!pass) fails++;
}
try { for (const n of [3, 12]) await run(n); } catch (e) { console.log("FAIL: " + e.message); fails++; }
ch.kill(); srv.close();
console.log(`RESULT: ${fails === 0 ? "PASS" : "FAIL"}`);
process.exit(fails ? 1 : 0);
