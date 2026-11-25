// WP-06L live acceptance: headless Chromium (CDP) on the HUD served by the sim container, against a running 3-vehicle patrol.
// Usage: node tests/live.mjs <hud-url> <ws-url> <outdir> <chromium-bin> <scripts/sim>
// Order: AC1 (live render), AC3 (takeover + safety event), AC4 (publish guard, live), AC2 (stale/unknown; destructive, last).
// Prints "CHECK <ac> <name> OK|FAIL <json>" and "<AC>_OK|<AC>_FAIL". Thresholds are [ENG]. Simulation only.
import { mkdtempSync, rmSync, writeFileSync } from "node:fs";
import { spawn } from "node:child_process";
import { tmpdir } from "node:os";
import { join } from "node:path";

const [url, wsUrl, out, bin, sim] = process.argv.slice(2);
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const IDS = ["uav_1", "uav_2", "uav_3"];
const BAND = { uav_1: [30, 40], uav_2: [10, 20], uav_3: [10, 20] };
const REQUEST = "/operator/request";
const MISSION_WAIT_S = 480, MOVE_WINDOW_S = 12, MIN_FPS = 30, MIN_UPDATE_HZ = 3, MIN_PATH_M = 5;

const results = {}, evidence = {};
function check(ac, name, pass, detail = {}) {
  (results[ac] ??= []).push(!!pass);
  (evidence[ac] ??= {})[name] = { ok: !!pass, ...detail };
  console.log(`CHECK ${ac} ${name} ${pass ? "OK" : "FAIL"} ${JSON.stringify(detail)}`);
  return !!pass;
}

// ---- container commands ------------------------------------------------------------------------------------------------------
function sh(cmd, timeoutS = 180) {
  return new Promise((resolve) => {
    const p = spawn(sim, ["exec", cmd], { stdio: ["ignore", "pipe", "pipe"] });
    let text = ""; p.stdout.on("data", (d) => (text += d)); p.stderr.on("data", (d) => (text += d));
    const t = setTimeout(() => p.kill("SIGKILL"), timeoutS * 1000);
    p.on("close", (code) => { clearTimeout(t); resolve({ code, text }); });
  });
}
async function operator(args, timeoutS = 180) {
  const r = await sh(`PYTHONUNBUFFERED=1 timeout ${timeoutS} python3 -B /opt/swarm_repo/src/swarm_dashboard/tests/live_operator.py ${args}`, timeoutS + 10);
  const line = r.text.split("\n").find((l) => l.startsWith("JSON "));
  if (!line) throw new Error(`operator ${args} failed (rc=${r.code}): ${r.text.slice(-600)}`);
  return JSON.parse(line.slice(5));
}

// ---- Chromium over CDP -------------------------------------------------------------------------------------------------------
const prof = mkdtempSync(join(tmpdir(), "wp06l-chromium-"));
const chrome = spawn(bin, ["--headless=new", "--no-sandbox", "--disable-gpu", "--disable-extensions", "--disable-background-networking", "--no-first-run",
  `--user-data-dir=${prof}`, "--remote-debugging-port=0", "--window-size=1500,1050", "about:blank"], { stdio: ["ignore", "ignore", "pipe"] });
const browserWs = await new Promise((res, rej) => {
  let err = ""; chrome.stderr.on("data", (d) => { err += d; const m = err.match(/DevTools listening on (ws:\/\/\S+)/); if (m) res(m[1]); });
  chrome.on("exit", () => rej(new Error("chromium exited: " + err.slice(-500))));
  setTimeout(() => rej(new Error("no DevTools endpoint")), 30000);
});
const dbg = new URL(browserWs).port;
const sentFrames = [], pageErrors = [];
let cdp, nextId = 0; const pending = new Map();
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
async function openPage(address) {
  const tab = await (await fetch(`http://127.0.0.1:${dbg}/json/new?about:blank`, { method: "PUT" })).json();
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
  await call("Page.navigate", { url: address });
}
async function shot(name) { const r = await call("Page.captureScreenshot", { format: "png" }); writeFileSync(join(out, name), Buffer.from(r.data, "base64")); return name; }
const SNAP = `(() => ({
  conn: document.getElementById('conn')?.dataset.state ?? null,
  mode: (() => { const m = document.querySelector('#mode .mode'); return m ? { requested: m.dataset.requested, active: m.dataset.active } : null; })(),
  cards: Object.fromEntries([...document.querySelectorAll('#cards article')].map((a) => [a.dataset.id, { ...a.dataset, cls: a.className,
    badge: a.querySelector('.badge')?.textContent, fields: Object.fromEntries([...a.querySelectorAll('dt')].map((t) => [t.textContent, t.nextElementSibling.textContent])) }])),
  events: [...document.querySelectorAll('#events li')].map((l) => ({ rule: l.dataset.rule, action: l.dataset.action, vehicle: l.dataset.vehicle, text: l.textContent }))
}))()`;
const snap = () => js(SNAP);
async function until(pred, timeoutS, periodMs = 100) {
  const end = Date.now() + timeoutS * 1000;
  for (;;) { const s = await snap(); if (pred(s)) return s; if (Date.now() > end) return null; await sleep(periodMs); }
}
const card = (s, id) => s.cards[id] ?? {};
const allMission = (s) => IDS.every((i) => card(s, i).phase === "MISSION" && card(s, i).freshness === "fresh");
const modeIs = (s, r, a) => s.mode?.requested === r && (a === undefined || s.mode.active === a);
const pathLen = (samples, id) => samples.reduce((acc, s, k) => k ? acc + Math.hypot(card(s, id).x - card(samples[k - 1], id).x, card(s, id).y - card(samples[k - 1], id).y) : 0, 0);

async function ac1() {
  await openPage(`${url}?testhooks=1`);
  const connected = await until((s) => s.conn === "connected", 30);
  if (!check("AC1", "hud_connects_over_rosbridge", connected, { ws: wsUrl, header: await js("document.getElementById('conn')?.textContent") })) return false;
  const first = await until(allMission, MISSION_WAIT_S, 500);
  if (!check("AC1", "three_vehicles_fresh_in_MISSION", first, { cards: (first ?? (await snap())).cards })) { await shot("ac1_failed.png"); return false; }
  // wait until every vehicle is actually patrolling (the takeoffs are staggered)
  let moving = false; const end = Date.now() + 180000;
  while (!moving && Date.now() < end) { const a = await snap(); await sleep(4000); const b = await snap(); moving = IDS.every((i) => pathLen([a, b], i) > 3 && b.cards[i].z >= BAND[i][0] && b.cards[i].z <= BAND[i][1]); }
  check("AC1", "all_vehicles_patrolling_in_band", moving);

  await shot("ac1_live_t0.png");
  const t0 = await snap(), wall0 = Date.now(), samples = [t0];
  const rosSide = operator(`snapshot ${MOVE_WINDOW_S - 4}`, 90);
  while (Date.now() - wall0 < MOVE_WINDOW_S * 1000) { await sleep(150); samples.push(await snap()); }
  const t1 = samples[samples.length - 1], secs = (Date.now() - wall0) / 1000;
  await shot("ac1_live_t1.png");
  writeFileSync(join(out, "ac1_dom.html"), await js("document.documentElement.outerHTML"));
  writeFileSync(join(out, "ac1_samples.json"), JSON.stringify(samples.map((s) => IDS.map((i) => { const c = card(s, i); return [i, +c.seq, +c.x, +c.y, +c.z, c.phase, c.freshness]; }))));
  const ros = await rosSide;
  for (const id of IDS) {
    const a = card(t0, id), b = card(t1, id), role = id === "uav_1" ? "LEADER" : "SCOUT";
    const zs = samples.map((s) => +card(s, id).z), hz = (b.updates - a.updates) / secs;
    check("AC1", `card_live_${id}`, samples.every((s) => card(s, id).phase === "MISSION" && card(s, id).role === role && card(s, id).freshness === "fresh")
      && Math.min(...zs) >= BAND[id][0] && Math.max(...zs) <= BAND[id][1] && hz >= MIN_UPDATE_HZ && pathLen(samples, id) >= MIN_PATH_M,
      { role: b.role, phase: b.phase, from: [+a.x, +a.y, +a.z], to: [+b.x, +b.y, +b.z], path_m: +pathLen(samples, id).toFixed(1), alt_range: [Math.min(...zs), Math.max(...zs)], status_updates_hz: +hz.toFixed(2), samples: samples.length });
    check("AC1", `card_fields_${id}`, ["phase", "alt AGL", "energy", "loc", "link", "link-loss", "task", "term", "source", "health"].every((f) => b.fields?.[f]), { fields: b.fields });
    // what the HUD shows is what the vehicle published: same sequence number => same position
    let matched = 0, worst = 0;
    for (const s of samples) { const c = card(s, id), r = ros[id]?.[c.seq]; if (!r) continue; matched++; worst = Math.max(worst, Math.abs(r[0] - c.x), Math.abs(r[1] - c.y), Math.abs(r[2] - c.z)); }
    check("AC1", `hud_matches_ros_${id}`, matched >= 5 && worst <= 0.001, { matched_samples: matched, worst_abs_diff_m: worst });
  }
  const fps = await js("new Promise((res) => { let n = 0; const t0 = performance.now(); const f = (t) => { n++; if (t - t0 < 5000) requestAnimationFrame(f); else res(n * 1000 / (t - t0)); }; requestAnimationFrame(f); })");
  check("AC1", "render_rate_at_least_skeleton_bar", fps >= MIN_FPS, { fps: +fps.toFixed(1), min: MIN_FPS, note: "headless Chromium, software rendering; rAF is capped near 60" });
  check("AC1", "mode_indicator_autonomy", modeIs(t1, "AUTONOMY", "AUTONOMY"), { mode: t1.mode });
  check("AC1", "no_page_errors", pageErrors.length === 0, { errors: pageErrors.slice(0, 3) });
  return true;
}

async function ac3() {
  await js(`(() => { window.__modes = []; const log = () => { const m = document.querySelector('#mode .mode'); const v = m.dataset.requested + '|' + m.dataset.active;
    if (window.__modes.at(-1)?.[1] !== v) window.__modes.push([Math.round(performance.now()), v]); }; log(); new MutationObserver(log).observe(document.getElementById('mode'), { childList: true, subtree: true }); })()`);
  const before = await snap();
  check("AC3", "starts_in_AUTONOMY_without_clamp_event", modeIs(before, "AUTONOMY", "AUTONOMY") && !before.events.some((e) => e.rule === "REQ-SAF-1"), { mode: before.mode, events: before.events.length });
  await shot("ac3_1_autonomy.png");
  const ack1 = await operator("toggle");
  const manual = await until((s) => modeIs(s, "MANUAL LEADER", "HOLD"), 15);
  check("AC3", "toggle_shows_MANUAL_LEADER_active_HOLD", ack1.accepted && manual, { ack: ack1.reason, mode: manual?.mode });
  await shot("ac3_2_manual_hold.png");
  const streaming = operator("stream 10 1.5 0", 90);      // climb: the gate clamps at the mission-phase leader band
  const active = await until((s) => modeIs(s, "MANUAL LEADER", "MANUAL LEADER"), 30);
  check("AC3", "deadman_stream_shows_active_MANUAL_LEADER", active, { mode: active?.mode });
  const clamp = await until((s) => s.events.some((e) => e.rule === "REQ-SAF-1" && e.action === "CLAMP" && e.vehicle === "uav_1"), 40);
  check("AC3", "safety_clamp_event_in_feed", clamp, { event: clamp?.events.find((e) => e.rule === "REQ-SAF-1"), leader_z: clamp && +card(clamp, "uav_1").z });
  await shot("ac3_3_manual_active_clamp.png");
  writeFileSync(join(out, "ac3_dom_manual.html"), await js("document.documentElement.outerHTML"));
  const sent = await streaming;
  const during = await snap();
  check("AC3", "scouts_still_autonomous_during_manual", ["uav_2", "uav_3"].every((i) => card(during, i).phase === "MISSION" && card(during, i).fields.source === "AUTONOMY"),
    { sources: IDS.map((i) => card(during, i).fields?.source), stream: sent });
  const ack2 = await operator("toggle");
  const back = await until((s) => modeIs(s, "AUTONOMY", "AUTONOMY"), 20);
  check("AC3", "toggle_back_shows_AUTONOMY", ack2.accepted && back, { ack: ack2.reason, mode: back?.mode });
  await sleep(1500);
  await shot("ac3_4_autonomy_again.png");
  const history = await js("window.__modes");
  const seq = history.map((h) => h[1]);
  const i = seq.indexOf("MANUAL LEADER|MANUAL LEADER");
  check("AC3", "mode_history_AUTONOMY_MANUAL_AUTONOMY", seq[0] === "AUTONOMY|AUTONOMY" && i > 0 && seq.slice(i).includes("AUTONOMY|AUTONOMY"), { history });
}

async function ac4() {
  const topics = ["/uav_1/cmd/manual_leader", "/uav_1/cmd/mode", "/uav_1/cmd/setpoint_gated", "/uav_2/adapter/command", "/uav_1/fmu/in/vehicle_command", "/operator/ack", "/operator/request/"];
  const nBefore = sentFrames.length;
  const probes = [];
  for (const t of topics) for (const kind of ["publish", "advertise", "gateway"]) probes.push([kind, t, await js(`window.__hud.probe(${JSON.stringify(kind)}, ${JSON.stringify(t)})`)]);
  await sleep(500);
  check("AC4", "live_transport_throws_on_every_other_topic", probes.every((p) => p[2].startsWith("PublishBlocked:")), { probes: probes.length, sample: probes.slice(0, 3) });
  check("AC4", "refused_probes_sent_nothing", sentFrames.length === nBefore, { frames_during_probes: sentFrames.length - nBefore });

  // positive control: the HUD's one allowed publish, through the real button
  const listening = operator("listen 8", 60);
  await sleep(4000);
  await js("document.getElementById('hold').click()");
  let ack = ""; for (let i = 0; i < 40 && !/acknowledged|rejected|NO ACK|not sent/.test(ack); i++) { await sleep(100); ack = await js("document.getElementById('ack').textContent"); }
  const held = await until((s) => s.mode?.active === "HOLD", 10);
  const heard = await listening;
  check("AC4", "allowed_request_is_published_and_acked", /^HOLD acknowledged/.test(ack) && held && heard.requests.filter((r) => r.type === 2).length === 1, { ack, ros_requests: heard.requests, mode: held?.mode });
  await shot("ac4_hold_ack.png");

  const frames = sentFrames.map((t) => JSON.parse(t));
  const outbound = frames.filter((f) => f.op !== "subscribe");
  check("AC4", "every_frame_the_hud_sent_is_subscribe_or_operator_request", frames.length >= 11 && outbound.length >= 2 && outbound.every((f) => (f.op === "advertise" || f.op === "publish") && f.topic === REQUEST),
    { total: frames.length, ops: frames.reduce((m, f) => ({ ...m, [f.op]: (m[f.op] ?? 0) + 1 }), {}), non_subscribe: outbound.map((f) => `${f.op} ${f.topic}`) });
  writeFileSync(join(out, "ac4_sent_frames.jsonl"), sentFrames.join("\n") + "\n");

  // restore the patrol (a toggle lifts the latched hold)
  await operator("toggle"); await operator("toggle");
  check("AC4", "patrol_restored_after_hold", await until((s) => modeIs(s, "AUTONOMY", "AUTONOMY"), 20));

  // defence in depth: a client that bypasses the HUD code is refused by the bridge's allow-list
  const raw = new WebSocket(wsUrl); await new Promise((r, j) => { raw.addEventListener("open", r); raw.addEventListener("error", j); });
  const replies = []; raw.addEventListener("message", (m) => replies.push(String(m.data).slice(0, 200)));
  for (const t of ["/uav_1/cmd/mode", "/uav_1/cmd/manual_leader"]) {
    const type = t.endsWith("mode") ? "std_msgs/msg/String" : "swarm_interfaces/msg/Setpoint";
    raw.send(JSON.stringify({ op: "advertise", topic: t, type })); raw.send(JSON.stringify({ op: "publish", topic: t, msg: {} }));
  }
  raw.send(JSON.stringify({ op: "call_service", service: "/uav_1/safety_gate/set_parameters", id: "probe" }));
  raw.send(JSON.stringify({ op: "subscribe", topic: "/uav_1/fmu/out/vehicle_status_v1", type: "px4_msgs/msg/VehicleStatus" }));
  const graph = await operator("bridge");
  raw.close();
  const allowedPub = [REQUEST, "/client_count", "/connected_clients", "/parameter_events", "/rosout"];
  check("AC4", "bridge_publishes_only_operator_request", graph.publishes.includes(REQUEST) && graph.publishes.every((t) => allowedPub.includes(t)), { publishes: graph.publishes });
  check("AC4", "bridge_subscribes_only_hud_topics", graph.subscribes.every((t) => t === "/operator/ack" || t === "/parameter_events" || t === "/clock" || /^\/uav_[123]\/(agent\/status|safety\/events|cmd\/active_source)$/.test(t)),
    { subscribes: graph.subscribes, raw_client_replies: replies.slice(0, 6) });
}

async function ac2() {
  const before = await until(allMission, 30);
  check("AC2", "all_fresh_before_fault", before, {});
  const t0 = Date.now();
  const kill = await sh(`pkill -9 -f 'lib/swarm_agent/phase_relay .*__ns:=/uav_3( |$)' && echo KILLED`, 30);
  const others = (s) => ["uav_1", "uav_2"].every((i) => card(s, i).freshness === "fresh");
  const stale = await until((s) => card(s, "uav_3").freshness === "stale", 30, 50);
  if (stale) await shot("ac2_1_stale.png");
  check("AC2", "uav_3_badge_STALE_after_feed_killed", kill.text.includes("KILLED") && stale && /^STALE \d/.test(card(stale, "uav_3").badge) && others(stale),
    { badge: stale && card(stale, "uav_3").badge, after_wall_s: (Date.now() - t0) / 1000, others: stale && ["uav_1", "uav_2"].map((i) => card(stale, i).badge) });
  const unknown = await until((s) => card(s, "uav_3").freshness === "unknown", 40, 100);
  check("AC2", "uav_3_badge_UNKNOWN_greyed_values_hidden", unknown && card(unknown, "uav_3").badge === "UNKNOWN" && card(unknown, "uav_3").cls === "card unknown"
    && card(unknown, "uav_3").phase === "" && card(unknown, "uav_3").fields.phase === "—" && card(unknown, "uav_3").fields["alt AGL"] === "—" && others(unknown),
    { card: unknown && card(unknown, "uav_3").fields, after_wall_s: (Date.now() - t0) / 1000 });
  await sleep(500);
  await shot("ac2_2_unknown.png");
  writeFileSync(join(out, "ac2_dom.html"), await js("document.documentElement.outerHTML"));
  const ev = await snap();
  check("AC2", "others_keep_updating", others(ev) && ev.mode.requested === "AUTONOMY", { uav_3_events_in_feed: ev.events.filter((e) => e.vehicle === "uav_3").slice(0, 3) });
  // loss of the bridge itself: nothing may keep looking fresh
  await sh(`pkill -INT -f 'hud\\.launch\\.py'; sleep 2; pkill -9 -f rosbridge_websocket; true`, 30);
  const dead = await until((s) => s.conn === "disconnected" || s.conn === "connecting" ? IDS.every((i) => card(s, i).freshness === "unknown") && modeIs(s, "UNKNOWN", "UNKNOWN") : false, 40, 200);
  check("AC2", "bridge_lost_everything_UNKNOWN", dead, { conn: dead?.conn, mode: dead?.mode });
  await shot("ac2_3_bridge_lost.png");
}

let ran = [];
try {
  if (await ac1()) for (const [name, fn] of [["AC3", ac3], ["AC4", ac4], ["AC2", ac2]]) {
    try { await fn(); } catch (e) { check(name, "exception", false, { error: String(e.message ?? e) }); }
  }
} catch (e) { check("AC1", "exception", false, { error: String(e.message ?? e) }); }
for (const ac of ["AC1", "AC2", "AC3", "AC4"]) console.log(`${ac}_${results[ac]?.length && results[ac].every(Boolean) ? "OK" : "FAIL"}`);
writeFileSync(join(out, "live_evidence.json"), JSON.stringify(evidence, null, 1));
chrome.kill(); await sleep(500); rmSync(prof, { recursive: true, force: true });
process.exit(Object.keys(results).length === 4 && Object.values(results).every((r) => r.every(Boolean)) ? 0 : 1);
