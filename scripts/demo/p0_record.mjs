// P0 demo recorder: headless Chromium (CDP) on the LIVE HUD of a running patrol. The "operator" is a fixed script that presses
// real keys in the page, so the takeover goes through the HUD's keyboard controls -> OperatorRequest -> gateway. This file sends
// nothing to ROS itself. Screenshots are taken throughout. Sim only; thresholds and durations are [ENG].
// Usage: node p0_record.mjs <hud-url> <frame-dir> <outdir> <chromium-bin>
import { mkdirSync, mkdtempSync, rmSync, writeFileSync } from "node:fs";
import { spawn } from "node:child_process";
import { tmpdir } from "node:os";
import { join } from "node:path";

const [url, frameDir, out, bin] = process.argv.slice(2);
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const IDS = ["uav_1", "uav_2", "uav_3"];
const BAND = { uav_1: [30, 40], uav_2: [10, 20], uav_3: [10, 20] };
const SPEEDUP = 3, FRAME_MS = 500, MISSION_WAIT_S = 480;
let failures = 0;
const check = (name, ok, detail = {}) => { console.log(`CHECK ${name} ${ok ? "OK" : "FAIL"} ${JSON.stringify(detail)}`); if (!ok) failures++; return !!ok; };

// ---- Chromium over CDP -------------------------------------------------------------------------------------------------------
const prof = mkdtempSync(join(tmpdir(), "p0demo-chromium-"));
const chrome = spawn(bin, ["--headless=new", "--no-sandbox", "--disable-gpu", "--disable-extensions", "--disable-background-networking", "--no-first-run",
  "--disable-background-timer-throttling", `--user-data-dir=${prof}`, "--remote-debugging-port=0", "--window-size=1500,1050", "about:blank"], { stdio: ["ignore", "ignore", "pipe"] });
const browserWs = await new Promise((res, rej) => {
  let err = ""; chrome.stderr.on("data", (d) => { err += d; const m = err.match(/DevTools listening on (ws:\/\/\S+)/); if (m) res(m[1]); });
  chrome.on("exit", () => rej(new Error("chromium exited: " + err.slice(-500))));
  setTimeout(() => rej(new Error("no DevTools endpoint")), 30000);
});
const sentFrames = [], pageErrors = [], pending = new Map();
let cdp, nextId = 0;
const call = (method, params = {}) => new Promise((res, rej) => {
  const id = ++nextId; const t = setTimeout(() => rej(new Error(`CDP timeout ${method}`)), 30000);
  pending.set(id, (d) => { clearTimeout(t); d.error ? rej(new Error(`${method}: ${d.error.message}`)) : res(d.result); });
  cdp.send(JSON.stringify({ id, method, params }));
});
async function js(expression) {
  const r = await call("Runtime.evaluate", { expression, returnByValue: true, awaitPromise: true });
  if (r.exceptionDetails) throw new Error("page: " + (r.exceptionDetails.exception?.description ?? r.exceptionDetails.text));
  return r.result.value;
}
const SNAP = `(() => ({
  conn: document.getElementById('conn')?.dataset.state ?? null,
  mode: (() => { const m = document.querySelector('#mode .mode'); return m ? { requested: m.dataset.requested, active: m.dataset.active } : null; })(),
  cards: Object.fromEntries([...document.querySelectorAll('#cards article')].map((a) => [a.dataset.id, { ...a.dataset,
    source: [...a.querySelectorAll('dt')].find((t) => t.textContent === 'source')?.nextElementSibling.textContent }])),
  events: [...document.querySelectorAll('#events li')].map((l) => ({ rule: l.dataset.rule, action: l.dataset.action, vehicle: l.dataset.vehicle, text: l.textContent })),
  ack: document.getElementById('ack')?.textContent, stream: document.getElementById('stream')?.textContent
}))()`;
const snap = () => js(SNAP);
async function until(pred, timeoutS, periodMs = 100) {
  const end = Date.now() + timeoutS * 1000;
  for (;;) { const s = await snap(); if (pred(s)) return s; if (Date.now() > end) return null; await sleep(periodMs); }
}
const card = (s, id) => s.cards[id] ?? {};
const pos = (s, id) => ({ x: +card(s, id).x, y: +card(s, id).y, z: +card(s, id).z });
const dist = (a, b) => Math.hypot(a.x - b.x, a.y - b.y);
const modeIs = (s, r, a) => s.mode?.requested === r && (a === undefined || s.mode.active === a);

// ---- recording ---------------------------------------------------------------------------------------------------------------
const frames = [];
let recording = false, recorder = Promise.resolve();
function startRecording() {
  recording = true;
  recorder = (async () => {
    while (recording) {
      const t = Date.now();
      const r = await call("Page.captureScreenshot", { format: "png" });
      const file = join(frameDir, `f${String(frames.length).padStart(5, "0")}.png`);
      writeFileSync(file, Buffer.from(r.data, "base64")); frames.push({ file, t });
      await sleep(Math.max(0, FRAME_MS - (Date.now() - t)));
    }
  })();
}
async function stopRecording() {
  recording = false; await recorder;
  const lines = ["ffconcat version 1.0"];
  frames.forEach((f, i) => lines.push(`file '${f.file}'`, `duration ${(((frames[i + 1]?.t ?? f.t + 2000) - f.t) / 1000 / SPEEDUP).toFixed(3)}`));
  if (frames.length) lines.push(`file '${frames[frames.length - 1].file}'`);
  writeFileSync(join(frameDir, "frames.txt"), lines.join("\n") + "\n");
}
const stills = join(out, "stills"); mkdirSync(stills, { recursive: true });
async function still(name) { const r = await call("Page.captureScreenshot", { format: "png" }); writeFileSync(join(stills, `${name}.png`), Buffer.from(r.data, "base64")); }
/** A labelled annotation bar added by this script (not part of the HUD). */
const caption = (text) => js(`(() => { let c = document.getElementById('demo-caption');
  if (!c) { c = document.createElement('div'); c.id = 'demo-caption';
    c.style.cssText = 'position:fixed;left:0;right:0;bottom:0;height:40px;background:#000;color:#fff;border-top:2px solid #ffd23f;font:bold 15px monospace;padding:10px 12px;white-space:nowrap;overflow:hidden';
    document.body.appendChild(c); document.body.style.height = 'calc(100vh - 40px)'; document.getElementById('map').style.maxHeight = 'calc(100vh - 215px)'; }
  c.textContent = ${JSON.stringify(`DEMO SCRIPT · simulation only · prototype · video ${SPEEDUP}x — `)} + ${JSON.stringify(text)}; })()`);

// ---- the scripted operator: real key events in the page -------------------------------------------------------------------------
const VK = { KeyW: 87, KeyQ: 81, KeyR: 82, KeyF: 70, KeyM: 77, KeyH: 72, KeyG: 71 };
const key = (type, code) => call("Input.dispatchKeyEvent", { type, code, key: code.slice(3).toLowerCase(), windowsVirtualKeyCode: VK[code] });
const tap = async (code) => { await key("rawKeyDown", code); await sleep(80); await key("keyUp", code); };
/** Hold a key until `done(snapshot)` or `maxS`; returns the snapshot at release. */
async function hold(code, maxS, done = () => false) {
  await key("rawKeyDown", code);
  const hit = await until(done, maxS);
  const s = hit ?? (await snap());
  await key("keyUp", code);
  return { s, hit: !!hit };
}

const marks = [];
const mark = (name, s) => marks.push({ name, wall_s: (Date.now() - (frames[0]?.t ?? Date.now())) / 1000, video_s: (Date.now() - (frames[0]?.t ?? Date.now())) / 1000 / SPEEDUP,
  mode: s.mode, pos: Object.fromEntries(IDS.map((i) => [i, pos(s, i)])) });

async function demo() {
  const tab = await (await fetch(`http://127.0.0.1:${new URL(browserWs).port}/json/new?about:blank`, { method: "PUT" })).json();
  cdp = new WebSocket(tab.webSocketDebuggerUrl); await new Promise((r) => cdp.addEventListener("open", r));
  cdp.addEventListener("message", (m) => {
    const d = JSON.parse(m.data);
    if (d.id) { pending.get(d.id)?.(d); pending.delete(d.id); return; }
    if (d.method === "Network.webSocketFrameSent") sentFrames.push(d.params.response.payloadData);
    if (d.method === "Runtime.exceptionThrown") pageErrors.push(d.params.exceptionDetails.exception?.description ?? d.params.exceptionDetails.text);
  });
  await call("Network.enable"); await call("Runtime.enable"); await call("Page.enable");
  await call("Emulation.setDeviceMetricsOverride", { width: 1500, height: 1050, deviceScaleFactor: 1, mobile: false });
  await call("Page.bringToFront");
  await call("Page.navigate", { url });
  if (!check("hud_connected", await until((s) => s.conn === "connected", 30), { url })) return;
  await caption("waiting for the staggered takeoffs");
  const mission = await until((s) => IDS.every((i) => card(s, i).phase === "MISSION" && card(s, i).freshness === "fresh"), MISSION_WAIT_S, 500);
  if (!check("all_three_in_MISSION", mission, { cards: (mission ?? (await snap())).cards })) { await still("failed"); return; }
  let moving = false; const end = Date.now() + 180000;
  while (!moving && Date.now() < end) {
    const a = await snap(); await sleep(4000); const b = await snap();
    moving = IDS.every((i) => dist(pos(a, i), pos(b, i)) > 3 && pos(b, i).z >= BAND[i][0] && pos(b, i).z <= BAND[i][1]);
  }
  if (!check("all_patrolling_in_band", moving)) return;

  startRecording();
  await caption("1/5 AUTONOMY: leader orbits at 35 m, two scouts patrol at 15 m");
  let s = await snap(); mark("patrol_start", s);
  await sleep(15000); await still("1_autonomous_patrol"); await sleep(15000);
  const p1 = await snap();
  check("patrol_all_moved", IDS.every((i) => dist(pos(s, i), pos(p1, i)) > 5), { from: IDS.map((i) => pos(s, i)), to: IDS.map((i) => pos(p1, i)) });
  check("patrol_mode_autonomy", modeIs(p1, "AUTONOMY", "AUTONOMY"), p1.mode);

  await caption("2/5 operator presses M: MANUAL LEADER (no key held, so the leader HOLDS; scouts stay autonomous)");
  mark("toggle_manual", p1); await tap("KeyM");
  s = await until((x) => modeIs(x, "MANUAL LEADER", "HOLD"), 15);
  if (!check("M_shows_MANUAL_LEADER_HOLD", s, { mode: (await snap()).mode, ack: (await snap()).ack })) return;
  await sleep(4000); await still("2_manual_leader_hold");

  await caption("3/5 holding W: leader flies forward (deadman: it moves only while the key is held)");
  const m0 = await snap(); mark("forward", m0);
  const fwd = await hold("KeyW", 8, () => false);
  check("W_shows_active_MANUAL_LEADER", modeIs(fwd.s, "MANUAL LEADER", "MANUAL LEADER"), { mode: fwd.s.mode, stream: fwd.s.stream });
  await caption("3/5 key released: no more requests, the arbiter times out to HOLD");
  const released = await until((x) => modeIs(x, "MANUAL LEADER", "HOLD"), 5);
  check("release_falls_back_to_HOLD", released, { mode: (await snap()).mode });
  await sleep(3000);
  await caption("3/5 holding Q (turn left), then W");
  await hold("KeyQ", 3); await sleep(1000); await hold("KeyW", 6);
  await sleep(2000);
  const m1 = await snap(); mark("after_horizontal", m1);
  check("leader_moved_under_manual_input", dist(pos(m0, "uav_1"), pos(m1, "uav_1")) > 8, { from: pos(m0, "uav_1"), to: pos(m1, "uav_1") });

  await caption("3/5 holding R (climb): the safety gate CLAMPS at the 40 m leader band (see Safety events)");
  const climb = await hold("KeyR", 25, (x) => x.events.some((e) => e.rule === "REQ-SAF-1" && e.action === "CLAMP" && e.vehicle === "uav_1"));
  if (climb.hit) { await key("rawKeyDown", "KeyR"); await sleep(2500); await still("3_manual_gate_clamp"); await key("keyUp", "KeyR"); }
  check("gate_clamp_shown", climb.hit, { leader_z: pos(climb.s, "uav_1").z, event: climb.s.events.find((e) => e.rule === "REQ-SAF-1")?.text });
  mark("clamp", await snap()); await sleep(2000);
  await caption("3/5 holding F: descend back toward the middle of the band");
  await hold("KeyF", 15, (x) => pos(x, "uav_1").z <= 35.5);
  await sleep(1500);

  await caption("4/5 H = HOLD (latched), then G = release HOLD");
  await tap("KeyH"); await sleep(600); s = await snap();
  check("H_acknowledged_HOLD", /^HOLD acknowledged/.test(s.ack) && s.mode.active === "HOLD", { ack: s.ack, mode: s.mode });
  await sleep(2500); await tap("KeyG"); await sleep(1200); s = await snap();
  check("G_release_acknowledged", /^RELEASE HOLD acknowledged/.test(s.ack), { ack: s.ack });
  await sleep(1500);
  const m2 = await snap(); mark("manual_end", m2);
  check("scouts_autonomous_and_moving_during_manual", ["uav_2", "uav_3"].every((i) => card(m2, i).source === "AUTONOMY" && card(m2, i).phase === "MISSION" && dist(pos(m0, i), pos(m2, i)) > 1),
    { sources: IDS.map((i) => card(m2, i).source), moved: ["uav_2", "uav_3"].map((i) => dist(pos(m0, i), pos(m2, i))) });

  await caption("5/5 operator presses M again: back to AUTONOMY, the leader rejoins its orbit");
  await tap("KeyM");
  s = await until((x) => modeIs(x, "AUTONOMY", "AUTONOMY"), 20);
  if (!check("M_returns_to_AUTONOMY", s, { mode: (await snap()).mode })) return;
  mark("toggle_autonomy", s);
  await sleep(15000); await still("4_autonomy_resumed"); const a0 = await snap(); await sleep(15000); const a1 = await snap();
  mark("end", a1);
  check("leader_patrols_again", modeIs(a1, "AUTONOMY", "AUTONOMY") && dist(pos(a0, "uav_1"), pos(a1, "uav_1")) > 3, { from: pos(a0, "uav_1"), to: pos(a1, "uav_1") });
  await stopRecording();
}

try { await demo(); } catch (e) { check("exception", false, { error: String(e.message ?? e) }); }
try { if (recording) await stopRecording(); } catch (e) { check("recording_stop", false, { error: String(e.message ?? e) }); }
const outbound = sentFrames.map((t) => JSON.parse(t)).filter((f) => f.op !== "subscribe");
check("hud_sent_only_subscribe_and_operator_request", outbound.length > 0 && outbound.every((f) => (f.op === "advertise" || f.op === "publish") && f.topic === "/operator/request"),
  { total: sentFrames.length, non_subscribe: outbound.length, topics: [...new Set(outbound.map((f) => f.topic))], types: outbound.filter((f) => f.op === "publish").reduce((m, f) => ({ ...m, [f.msg.type]: (m[f.msg.type] ?? 0) + 1 }), {}) });
check("no_page_errors", pageErrors.length === 0, { errors: pageErrors.slice(0, 3) });
writeFileSync(join(out, "logs", "record_marks.json"), JSON.stringify({ speedup: SPEEDUP, frames: frames.length, marks }, null, 1));
console.log(failures ? `RECORD_FAIL ${failures}` : `RECORD_OK frames=${frames.length}`);
chrome.kill(); await sleep(500); rmSync(prof, { recursive: true, force: true });
process.exit(failures ? 1 : 0);
