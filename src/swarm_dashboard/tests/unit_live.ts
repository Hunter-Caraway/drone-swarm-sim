// WP-06L unit evidence: runtime publish guard (AC4), live view model, stale/unknown on a dead feed (AC2), mode + events (AC3).
import { resolveConfig, DEFAULT_VEHICLES } from "../src/config";
import { GATEWAY_REQUEST_TOPIC, OperatorGateway } from "../src/gateway";
import { MAX_EVENTS, REPEAT_GAP_S } from "../src/events";
import { LiveSource, toDrone } from "../src/live";
import { modeHtml } from "../src/mode";
import { checkOutbound, REQUEST_MSG_TYPE, RosbridgeClient, Socket } from "../src/rosbridge";
import { eventsHtml, renderCards } from "../src/render";
import { badgeFor, s2t } from "../src/staleness";

let fails = 0;
const check = (name: string, cond: boolean) => { console.log(`${cond ? "ok" : "FAIL"}: ${name}`); if (!cond) fails++; };
const blocked = (fn: () => void) => { try { fn(); return false; } catch (e) { return (e as Error).name === "PublishBlocked"; } };

class FakeSocket implements Socket {
  readyState = 1; sent: string[] = [];
  onopen: Socket["onopen"] = null; onclose: Socket["onclose"] = null; onerror: Socket["onerror"] = null; onmessage: Socket["onmessage"] = null;
  send(d: string) { this.sent.push(d); }
  close() { this.onclose?.(); }
  deliver(topic: string, msg: object) { this.onmessage?.({ data: JSON.stringify({ op: "publish", topic, msg }) }); }
}

// ---- AC4: runtime guard -----------------------------------------------------------------------------------------------------
const bad = ["/uav_1/cmd/manual_leader", "/uav_1/cmd/mode", "/uav_1/cmd/setpoint_gated", "/uav_2/adapter/command", "/uav_1/fmu/in/vehicle_command",
  "/operator/ack", "/operator/request/", "operator/request", "//operator/request", "/OPERATOR/request", "/operator/request ", "/operator/*", ""];
{
  const sock = new FakeSocket();
  const c = new RosbridgeClient("ws://fake", () => sock);
  check("guard: forbidden publish throws even before connect", blocked(() => c.publish("/uav_1/cmd/mode", {})));
  c.connect(); sock.onopen!();
  const base = sock.sent.length;
  check("connect: advertises only the request topic", sock.sent.map((s) => JSON.parse(s)).filter((f) => f.op === "advertise").every((f) => f.topic === GATEWAY_REQUEST_TOPIC && f.type === REQUEST_MSG_TYPE) && base === 1);
  for (const t of bad) {
    check(`guard: publish refused for ${JSON.stringify(t)}`, blocked(() => c.publish(t, { data: "x" })));
    check(`guard: advertise refused for ${JSON.stringify(t)}`, blocked(() => c.advertise(t, REQUEST_MSG_TYPE)));
    check(`guard: gateway transport send refused for ${JSON.stringify(t)}`, blocked(() => c.send(t, { seq: 1, type: 2 })));
  }
  check("guard: wrong type on the request topic refused", blocked(() => c.advertise(GATEWAY_REQUEST_TOPIC, "std_msgs/msg/String")));
  let reads = 0;
  const shifty = { toString: () => (reads++ ? "/uav_1/cmd/mode" : GATEWAY_REQUEST_TOPIC), toJSON: () => "/uav_1/cmd/mode" };
  check("guard: validates the serialized frame (object topic with toJSON refused)", blocked(() => c.publish(shifty as unknown as string, {})));
  for (const op of ["call_service", "advertise_service", "service_response", "send_action_goal", "advertise_action", "fragment", "png", "set_level", "unadvertise", undefined]) {
    check(`guard: rosbridge op ${op} refused`, blocked(() => checkOutbound(JSON.stringify({ op, topic: GATEWAY_REQUEST_TOPIC, service: "/rosapi/set_param" }))));
  }
  check("guard: nothing was written to the socket by any refused call", sock.sent.length === base);
  const gw = new OperatorGateway(c, 1000);
  void gw.request({ type: 2 });
  const f = JSON.parse(sock.sent[sock.sent.length - 1]);
  check("gateway: OperatorRequest on /operator/request is sent, seq based", sock.sent.length === base + 1 && f.op === "publish" && f.topic === GATEWAY_REQUEST_TOPIC && f.msg.seq === 1001 && f.msg.type === 2);
  sock.onclose!(); c.close();
  let threw = false; try { void gw.request({ type: 2 }); } catch { threw = true; }
  check("disconnected: a request fails now and is not queued", threw && sock.sent.length === base + 1);
}

// ---- live source ------------------------------------------------------------------------------------------------------------
let wall = 0;
const sock = new FakeSocket();
const client = new RosbridgeClient("ws://fake", () => sock);
const live = new LiveSource(DEFAULT_VEHICLES, client, () => wall);
client.connect(); sock.onopen!();
const subs = sock.sent.map((s) => JSON.parse(s)).filter((f) => f.op === "subscribe").map((f) => f.topic).sort();
check("subscribes agent/status, safety/events, cmd/active_source per vehicle and never the adapter status",
  subs.length === 9 && [1, 2, 3].every((n) => ["agent/status", "safety/events", "cmd/active_source"].every((s) => subs.includes(`/uav_${n}/${s}`))) && !subs.includes("/uav_1/status"));
check("before data: 3 configured cards, all UNKNOWN", live.state().drones.length === 3 && live.state().drones.every((d) => badgeFor(d.meta, live.now()).freshness === "unknown"));
check("before data: mode UNKNOWN", live.mode().requested === "UNKNOWN" && live.mode().active === "UNKNOWN");

const status = (n: number, t: number, over: object = {}) => ({
  meta: { schema_version: 1, vehicle_id: `uav_${n}`, mission_id: "", frame_id: "map", measurement_time: s2t(t), publication_time: s2t(t), sequence: Math.round(t * 5), valid_until: s2t(t + 1), provenance: ["px4_ekf2", "phase_relay"], quality: 0, quality_reasons: [], authority_term: 0 },
  role: n === 1 ? 0 : 1, phase: 1, pose: { position: { x: n * 10, y: -n, z: n === 1 ? 35 : 15 }, orientation: { x: 0, y: 0, z: Math.SQRT1_2, w: Math.SQRT1_2 } },
  alt_agl_m: n === 1 ? 35 : 15, energy_fraction: 0, loc_state: 0, loc_reasons: "", links: [], link_loss_state: 0, control_mode: 0, health: 0, health_flags: ["armed"], ...over,
});
const feed = (t: number, ids: number[], mode = 0, src = "AUTONOMY") => {
  for (const n of ids) { sock.deliver(`/uav_${n}/agent/status`, status(n, t, n === 1 ? { control_mode: mode } : {})); sock.deliver(`/uav_${n}/cmd/active_source`, { data: n === 1 ? src : "AUTONOMY" }); }
};
feed(100, [1, 2, 3]);
const d1 = live.state().drones[0];
check("view model: yaw from quaternion, position, phase MISSION, leader role", Math.abs(d1.pose!.yaw - Math.PI / 2) < 1e-6 && d1.pose!.position.x === 10 && d1.phase === 1 && d1.role === 0 && live.state().leader_id === "uav_1");
check("view model: message defaults shown as not reported (energy, loc, link-loss)", d1.energy_fraction === null && d1.loc_state === null && d1.link_loss_state === null);
const dec = toDrone("uav_2", status(2, 100, { loc_state: 1, loc_reasons: btoa(String.fromCharCode(1, 5)), pose: { position: { x: null, y: 0, z: 0 } }, health_flags: ["no_position_estimate"] }));
check("view model: base64 uint8[] decoded; NaN/no estimate => no position", dec.loc_reasons.join() === "1,5" && dec.loc_state === 1 && dec.pose === null && dec.alt_agl_m === null);
const el = { innerHTML: "" } as unknown as HTMLElement;
const render = () => { renderCards(el, live.state(), live.now(), (id) => live.info(id)); return el.innerHTML; };
check("cards: 3 fresh live cards with MISSION and roles", (render().match(/data-freshness="fresh"/g) ?? []).length === 3 && (el.innerHTML.match(/data-phase="MISSION"/g) ?? []).length === 3 && (el.innerHTML.match(/data-role="SCOUT"/g) ?? []).length === 2);
check("cards: no invented values", !/NOMINAL|EXPLORE|>0%</.test(el.innerHTML) && /not reported/.test(el.innerHTML));

// ---- AC2: uav_3 feed stops while the others continue ------------------------------------------------------------------------
for (let t = 100.2; t < 102.01; t += 0.2) { wall = (t - 100) * 1000; feed(t, [1, 2]); }
const fresh = () => live.state().drones.map((d) => badgeFor(d.meta, live.now()).freshness).join(",");
check("dead feed: uav_3 STALE, others fresh", fresh() === "fresh,fresh,stale" && /data-badge="stale"/.test(render()));
for (let t = 102.2; t < 106.01; t += 0.2) { wall = (t - 100) * 1000; feed(t, [1, 2]); }
check("dead feed: uav_3 UNKNOWN, greyed, values hidden", fresh() === "fresh,fresh,unknown" && /class="card unknown" data-id="uav_3"[^>]*data-phase=""/.test(render()));
wall += 20000;
check("all feeds stop: everything ages to UNKNOWN (no frozen clock) and mode is UNKNOWN", fresh() === "unknown,unknown,unknown" && live.mode().requested === "UNKNOWN" && live.mode().active === "UNKNOWN");
feed(3, [1, 2, 3]);
check("sim restart (clock back): estimate resets", fresh() === "fresh,fresh,fresh" && Math.abs(live.now() - 3) < 0.01);

// ---- AC3: mode flip + event feed ---------------------------------------------------------------------------------------------
const mode = () => `${live.mode().requested}|${live.mode().active}`;
check("mode: AUTONOMY", mode() === "AUTONOMY|AUTONOMY");
feed(3.2, [1], 1, "HOLD");
check("mode: MANUAL LEADER requested, active HOLD", mode() === "MANUAL LEADER|HOLD");
feed(3.4, [1], 1, "MANUAL_LEADER");
check("mode: MANUAL LEADER active", mode() === "MANUAL LEADER|MANUAL LEADER" && /class="mode manual-leader"/.test(modeHtml(live.mode())));
feed(3.6, [1], 0, "AUTONOMY");
check("mode: back to AUTONOMY", mode() === "AUTONOMY|AUTONOMY");
sock.deliver("/uav_1/safety/events", { meta: status(1, 3.7).meta, rule_id: "REQ-SAF-1", action: 1, detail: "<b>clamp</b>" });
const html = eventsHtml(live.safetyEvents());
check("events: rule_id + action rendered, detail escaped", /data-rule="REQ-SAF-1" data-action="CLAMP" data-vehicle="uav_1"/.test(html) && html.includes("&lt;b&gt;clamp"));
for (let i = 0; i < MAX_EVENTS + 20; i++) sock.deliver("/uav_2/safety/events", { meta: status(2, 4).meta, rule_id: `R${i}`, action: 0, detail: "" });
check("events: newest first, capped", live.safetyEvents().length === MAX_EVENTS && live.safetyEvents()[0].rule_id === `R${MAX_EVENTS + 19}`);
const ev = (n: number, t: number, rule: string, action = 2) => sock.deliver(`/uav_${n}/safety/events`, { meta: status(n, t).meta, rule_id: rule, action, detail: `at ${t}` });
ev(1, 200, "REQ-SAF-1", 1);
for (let t = 201; t <= 360; t++) { ev(2, t, "REQ-SAF-10"); ev(3, t + 0.2, "REQ-SAF-10"); }
const top = live.safetyEvents().slice(0, 3);
check("events: persisting condition folds into one counted row per vehicle", top[0].meta.vehicle_id === "uav_3" && top[0].count === 160 && top[1].count === 160 && top[0].detail === "at 360.2");
check("events: repeats do not push another event out", top[2].rule_id === "REQ-SAF-1" && top[2].count === 1);
ev(2, 361, "REQ-SAF-10", 3); ev(2, 361 + REPEAT_GAP_S + 1, "REQ-SAF-10", 3);
check("events: other action, or a repeat after a gap, is a new row", live.safetyEvents()[0].count === 1 && live.safetyEvents()[1].count === 1 && live.safetyEvents()[1].action === 3);
check("events: header counts received and rows", eventsHtml(live.safetyEvents()).includes(`${live.safetyEvents().reduce((n, e) => n + e.count!, 0)} received, ${live.safetyEvents().length} rows`));
client.close();

// ---- config -------------------------------------------------------------------------------------------------------------------
check("config: no config.json and no params => mock", resolveConfig("", "h", null).mode === "mock" && resolveConfig("?n=12&perf=4", "h", null).mode === "mock");
const served = resolveConfig("", "box", { ws_port: 9091, vehicles: DEFAULT_VEHICLES });
check("config: served config.json => live on its ws port", served.mode === "live" && served.wsUrl === "ws://box:9091");
check("config: ?ws / ?vehicles / ?mode override", resolveConfig("?ws=ws://x:1&vehicles=uav_1,uav_9", "h", null).vehicles[1].namespace === "/uav_9" && resolveConfig("?mode=mock", "h", { ws_port: 1 }).mode === "mock");

console.log(`RESULT: ${fails === 0 ? "PASS" : "FAIL"}`);
(globalThis as unknown as { process: { exit(c: number): void } }).process.exit(fails === 0 ? 0 : 1);
