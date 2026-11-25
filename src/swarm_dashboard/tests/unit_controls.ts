// P0 demo AC1 unit evidence: key -> OperatorRequest mapping, deadman, focus loss, and the DOM wiring through the real guarded
// rosbridge transport (only /operator/request leaves). Prints "ok:"/"FAIL:" lines.
import { startControls } from "../src/controls";
import { GATEWAY_REQUEST_TOPIC, OperatorGateway } from "../src/gateway";
import { commandRequests, COMMAND_KEYS, Deadman, MOTION_KEYS, QUIET_MS, SEND_PERIOD_MS, SPEEDS, velocityFor } from "../src/keyboard";
import { RosbridgeClient, Socket } from "../src/rosbridge";
import { REQ_TYPE } from "../src/types";

let fails = 0;
const check = (name: string, cond: boolean) => { console.log(`${cond ? "ok" : "FAIL"}: ${name}`); if (!cond) fails++; };
const near = (a: number | undefined, b: number) => Math.abs((a ?? NaN) - b) < 1e-9;
const vel = (codes: string[]) => velocityFor(codes);
const is = (codes: string[], x: number, y: number, yaw: number, climb: number) => {
  const v = vel(codes);
  return !!v && v.type === REQ_TYPE.MANUAL_VELOCITY && near(v.velocity?.x, x) && near(v.velocity?.y, y) && v.velocity?.z === 0 && near(v.yaw_rate, yaw) && near(v.climb_rate, climb)
    && v.drone_id === undefined;
};
const H = SPEEDS.horizontalMps, C = SPEEDS.climbMps, Y = SPEEDS.yawRps;

// ---- mapping ----------------------------------------------------------------------------------------------------------------
check("speeds are inside the gateway limits (3 m/s, 1.5 m/s, 1 rad/s)", H <= 3 && C <= 1.5 && Y <= 1);
for (const [keys, e] of [[["KeyW", "ArrowUp"], [H, 0, 0, 0]], [["KeyS", "ArrowDown"], [-H, 0, 0, 0]], [["KeyA", "ArrowLeft"], [0, H, 0, 0]], [["KeyD", "ArrowRight"], [0, -H, 0, 0]],
  [["KeyQ"], [0, 0, Y, 0]], [["KeyE"], [0, 0, -Y, 0]], [["KeyR"], [0, 0, 0, C]], [["KeyF"], [0, 0, 0, -C]]] as [string[], number[]][]) {
  for (const k of keys) check(`map: ${k} -> fwd ${e[0]} left ${e[1]} yaw ${e[2]} climb ${e[3]}`, is([k], e[0], e[1], e[2], e[3]));
}
check("map: exactly the documented motion keys", Object.keys(MOTION_KEYS).sort().join() === "ArrowDown,ArrowLeft,ArrowRight,ArrowUp,KeyA,KeyD,KeyE,KeyF,KeyQ,KeyR,KeyS,KeyW");
check("map: command keys M toggle, H and Space hold, G release", JSON.stringify(COMMAND_KEYS) === JSON.stringify({ KeyM: "toggle", KeyH: "hold", Space: "hold", KeyG: "release" }));
check("map: diagonal keeps the speed", is(["KeyW", "KeyD"], H / Math.SQRT2, -H / Math.SQRT2, 0, 0));
check("map: combined horizontal + yaw + climb", is(["KeyW", "KeyQ", "KeyR"], H, 0, Y, C));
check("map: W + ArrowUp is not double speed", is(["KeyW", "ArrowUp"], H, 0, 0, 0));
check("map: opposite keys cancel -> nothing", vel(["KeyW", "KeyS"]) === null && vel(["KeyR", "KeyF"]) === null);
check("map: no key / unrelated key -> nothing", vel([]) === null && vel(["KeyZ", "KeyM", "Space"]) === null);

// ---- commands ---------------------------------------------------------------------------------------------------------------
const types = (c: ReturnType<typeof commandRequests>) => c.map((p) => p.type).join();
check("cmd: toggle -> one TOGGLE_MODE", types(commandRequests("toggle", "AUTONOMY")) === "0");
check("cmd: hold -> one HOLD, also with mode unknown", types(commandRequests("hold", "UNKNOWN")) === "2");
const rel = commandRequests("release", "MANUAL LEADER");
check("cmd: release in MANUAL LEADER -> one zero velocity", types(rel) === "1" && rel[0].velocity!.x === 0 && rel[0].velocity!.y === 0 && rel[0].climb_rate === 0 && rel[0].yaw_rate === 0);
check("cmd: release in AUTONOMY -> toggle round trip", types(commandRequests("release", "AUTONOMY")) === "0,0");
check("cmd: release with mode unknown -> nothing", commandRequests("release", "UNKNOWN").length === 0);

// ---- deadman ----------------------------------------------------------------------------------------------------------------
{
  const d = new Deadman();
  check("deadman: idle sends nothing", d.tick(0) === null);
  check("deadman: motion key handled", d.keyDown({ code: "KeyW" }) === true);
  check("deadman: held key sends on every tick", !!d.tick(10) && !!d.tick(60) && !!d.tick(10_000));
  d.keyUp({ code: "KeyW" });
  check("deadman: keyup stops", d.tick(10_050) === null && d.keys().length === 0);
  d.keyDown({ code: "KeyW" }); d.keyDown({ code: "KeyR" }); d.keyUp({ code: "KeyR" });
  check("deadman: releasing one key keeps the other", near(d.tick(11_000)?.velocity?.x, H) && d.tick(11_001)?.climb_rate === 0);
  d.releaseAll();
  check("deadman: focus loss stops", d.tick(11_100) === null);
  d.keyDown({ code: "KeyW", repeat: true });
  check("deadman: auto-repeat after focus loss does not revive the press", d.tick(11_200) === null);
  d.keyDown({ code: "KeyW" }); d.keyDown({ code: "KeyL", ctrlKey: true });
  check("deadman: a Ctrl / Meta / Alt shortcut releases everything", d.tick(11_300) === null);
  check("deadman: modified motion key does not move", d.keyDown({ code: "KeyW", metaKey: true }) === false && d.tick(11_400) === null);
  check("deadman: unrelated key not handled", d.keyDown({ code: "Tab" }) === false);
  d.keyDown({ code: "KeyW" }); d.tick(20_000); d.interrupt();
  check("deadman: HOLD / toggle ends the press", d.tick(20_001) === null && d.keys().length === 0);
  d.keyDown({ code: "KeyW" });
  check("deadman: a quick re-press waits out the quiet period", d.tick(20_000 + QUIET_MS - 1) === null && !!d.tick(20_000 + QUIET_MS));
}

// ---- wiring through the real transport -------------------------------------------------------------------------------------
class FakeSocket implements Socket {
  readyState = 1; sent: string[] = [];
  onopen: Socket["onopen"] = null; onclose: Socket["onclose"] = null; onerror: Socket["onerror"] = null; onmessage: Socket["onmessage"] = null;
  send(d: string) { this.sent.push(d); }
  close() { this.onclose?.(); }
}
class Emitter {
  hidden = false; private fns = new Map<string, ((e: any) => void)[]>();
  addEventListener(t: string, f: (e: any) => void) { this.fns.set(t, [...(this.fns.get(t) ?? []), f]); }
  fire(t: string, e: any = {}) { let prevented = false; for (const f of this.fns.get(t) ?? []) f({ preventDefault: () => { prevented = true; }, ...e }); return prevented; }
}
class Button extends Emitter { blurred = 0; blur() { this.blurred++; } }

const sock = new FakeSocket();
const client = new RosbridgeClient("ws://fake", () => sock, 1e9);
client.connect(); sock.onopen!();
const gateway = new OperatorGateway(client, 5000);
const win = new Emitter(), doc = new Emitter();
const el = { toggle: new Button(), hold: new Button(), release: new Button(), ack: { textContent: "" }, stream: { textContent: "", dataset: {} as Record<string, string> } };
let clock = 0, mode: "AUTONOMY" | "MANUAL LEADER" | "UNKNOWN" = "MANUAL LEADER";
const timers: { at: number; fn: () => void }[] = [];
let ticker = () => {};
startControls({ gateway, mode: () => mode, el: el as any, win, doc, now: () => clock,
  every: (fn, ms) => { check("wiring: 20 Hz send timer", ms === SEND_PERIOD_MS); ticker = fn; }, later: (fn, ms) => timers.push({ at: clock + ms, fn }) });
const advance = (ms: number) => { for (const end = clock + ms; clock < end;) { clock += SEND_PERIOD_MS; for (const t of timers.splice(0)) (t.at <= clock ? t.fn() : timers.push(t)); ticker(); } };
let seen = sock.sent.length;
const frames = () => { const f = sock.sent.slice(seen).map((s) => JSON.parse(s)); seen = sock.sent.length; return f; };

advance(500);
check("wiring: nothing is sent without a key", frames().length === 0 && el.stream.dataset.state === "idle");
check("wiring: handled key suppresses the browser default", win.fire("keydown", { code: "ArrowUp" }) === true);
advance(500);
let f = frames();
check("wiring: held arrow sends 20 Hz MANUAL_VELOCITY on the request topic only", f.length === 10 && f.every((x) => x.op === "publish" && x.topic === GATEWAY_REQUEST_TOPIC && x.msg.type === 1 && x.msg.velocity.x === H)
  && new Set(f.map((x) => x.msg.seq)).size === 10 && el.stream.dataset.state === "active");
gateway.onAck({ seq: f[9].msg.seq, accepted: false, reason: "not in MANUAL_LEADER mode" });
advance(50); frames();
check("wiring: a rejected velocity is shown", el.stream.dataset.state === "rejected" && el.stream.textContent.includes("not in MANUAL_LEADER mode"));
win.fire("keyup", { code: "ArrowUp" }); advance(500);
check("wiring: keyup stops the requests (no HOLD, no zero command: the arbiter timeout holds)", frames().length === 0 && el.stream.dataset.state === "idle");
for (const [name, ev] of [["window blur", () => win.fire("blur")], ["page hidden", () => { doc.hidden = true; doc.fire("visibilitychange"); doc.hidden = false; }], ["pagehide", () => win.fire("pagehide")]] as [string, () => void][]) {
  win.fire("keydown", { code: "KeyW" }); advance(100); frames(); ev(); win.fire("keydown", { code: "KeyW", repeat: true }); advance(300);
  check(`wiring: ${name} stops the requests`, frames().length === 0);
}
win.fire("keydown", { code: "KeyM" }); win.fire("keydown", { code: "KeyM", repeat: true });
f = frames();
check("wiring: M sends one TOGGLE_MODE (auto-repeat ignored)", f.length === 1 && f[0].msg.type === 0);
win.fire("keyup", { code: "KeyM" });
win.fire("keydown", { code: "KeyW" }); advance(100); frames(); win.fire("keydown", { code: "Space" });
f = frames(); advance(600);
check("wiring: Space sends HOLD and ends the press", f.length === 1 && f[0].msg.type === 2 && frames().length === 0);
el.hold.fire("click"); el.toggle.fire("click");
f = frames();
check("wiring: buttons send HOLD and TOGGLE_MODE and drop focus", f.map((x) => x.msg.type).join() === "2,0" && el.hold.blurred === 1 && el.toggle.blurred === 1);
advance(500); frames();
win.fire("keydown", { code: "KeyG" }); advance(100);
f = frames();
check("wiring: G in MANUAL LEADER sends one zero velocity", f.length === 1 && f[0].msg.type === 1 && f[0].msg.velocity.x === 0 && f[0].msg.climb_rate === 0);
mode = "AUTONOMY"; el.release.fire("click");
check("wiring: release button in AUTONOMY sends a toggle round trip", frames().map((x) => x.msg.type).join() === "0,0");
mode = "UNKNOWN"; el.release.fire("click");
check("wiring: release with mode unknown sends nothing and says so", frames().length === 0 && el.ack.textContent.includes("not sent"));
win.fire("keydown", { code: "KeyW", composedPath: () => [{ tagName: "SELECT" }] }); advance(200);
check("wiring: keys typed into a form field are ignored", frames().length === 0);
sock.onclose!(); win.fire("keydown", { code: "KeyW" }); advance(200);
check("wiring: bridge down -> not sent, press released, nothing queued", frames().length === 0 && el.stream.textContent.length > 0);
check("wiring: every frame the HUD ever sent is on the request topic", sock.sent.map((s) => JSON.parse(s)).every((x) => (x.op === "advertise" || x.op === "publish") && x.topic === GATEWAY_REQUEST_TOPIC));
check("gateway: history stays bounded", gateway.sent.length <= 100);
client.close();
console.log(`RESULT: ${fails === 0 ? "PASS" : "FAIL"}`);
(globalThis as unknown as { process: { exit(c: number): void } }).process.exit(fails === 0 ? 0 : 1);
