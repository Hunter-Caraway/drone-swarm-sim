import { drawCompass, drawMap, eventsHtml, renderCards, renderStubs } from "./render";
import { loadServedConfig, resolveConfig } from "./config";
import { GATEWAY_ACK_TOPIC, MockGatewayTransport, OperatorGateway } from "./gateway";
import { LiveSource } from "./live";
import { modeHtml } from "./mode";
import { probeGuard, RosbridgeClient } from "./rosbridge";
import { DataSource, MockSource } from "./source";
import { REQ_TYPE } from "./types";

const ACK_WAIT_MS = 2000;      // [ENG]
const LIVE_RANGE_M = 80;       // [ENG] map half-width in live mode (?range= overrides)

const q = new URLSearchParams(location.search);
const n = Number(q.get("n") ?? 3);
const $ = (id: string) => document.getElementById(id)!;

async function start(): Promise<void> {
  // The perf hook measures the offline renderer and never needs the served config.
  const cfg = resolveConfig(location.search, location.hostname, q.has("perf") ? null : await loadServedConfig());
  let src: DataSource, gateway: OperatorGateway, client: RosbridgeClient | null = null;
  const sel = $("vehicles") as HTMLSelectElement;
  if (cfg.mode === "live") {
    client = new RosbridgeClient(cfg.wsUrl);
    const gw = new OperatorGateway(client, Date.now());
    gateway = gw;
    client.subscribe(GATEWAY_ACK_TOPIC, "swarm_interfaces/msg/OperatorAck", (a) => gw.onAck(a), { queueLength: 50 });
    src = new LiveSource(cfg.vehicles, client);
    client.connect();
    $("vehicles-label").hidden = true;
    document.title = "Swarm HUD (live, sim)";
    // Test hook: drives the real transport so the runtime guard can be probed live. It adds no capability (the guard still applies).
    if (q.has("testhooks")) (window as any).__hud = { probe: (kind: string, topic: string) => probeGuard(client!, kind, topic) };
  } else {
    const mock = new MockSource({ vehicles: n, staleIds: n >= 3 ? ["uav_3"] : [], unknownIds: n >= 6 ? ["uav_6"] : [] });
    const transport = new MockGatewayTransport();
    gateway = new OperatorGateway(transport); transport.gw = gateway;
    src = mock;
    sel.value = n === 12 ? "12" : "3";
    sel.addEventListener("change", () => mock.setVehicles(sel.value === "12" ? 12 : 3));
  }

  const map = $("map") as HTMLCanvasElement, compass = $("compass") as HTMLCanvasElement;
  const mctx = map.getContext("2d")!, cctx = compass.getContext("2d")!;
  renderStubs($("stubs"));
  $("hold").addEventListener("click", async () => {
    const ack = $("ack");
    try {
      ack.textContent = "HOLD sent, awaiting ack";
      const reply = gateway.request({ type: REQ_TYPE.HOLD });
      const a = await Promise.race([reply, new Promise<null>((r) => setTimeout(() => r(null), ACK_WAIT_MS))]);
      ack.textContent = a ? `HOLD ${a.accepted ? "acknowledged" : "rejected"} (${a.reason})` : "HOLD sent, NO ACK";
    } catch (e) { ack.textContent = `HOLD not sent (${(e as Error).message})`; }
  });

  const range = Number(q.get("range")) || (cfg.mode === "live" ? LIVE_RANGE_M : 150);
  let frames = 0, lastPanels = -Infinity, workMs = 0, lastMode = "", lastEvents = "";
  function frame(): void {
    const w0 = performance.now();
    const st = src.state(), now = src.now();
    drawMap(mctx, map.width, map.height, st, now, { rangeM: range, boundaryStub: cfg.mode === "mock", trail: src.trail?.bind(src) });
    const lead = st.drones.find((d) => d.meta.vehicle_id === st.leader_id);
    drawCompass(cctx, compass.width, compass.height, lead?.pose?.yaw ?? 0);
    if (performance.now() - lastPanels > 100) { // panels at 10 Hz, map at display rate
      lastPanels = performance.now();
      renderCards($("cards"), st, now, src.info?.bind(src));
      const m = modeHtml(src.mode()); if (m !== lastMode) $("mode").innerHTML = lastMode = m;
      const e = eventsHtml(src.safetyEvents()); if (e !== lastEvents) $("events").innerHTML = lastEvents = e;
      const conn = $("conn");
      conn.dataset.state = client ? client.state : "mock";
      conn.textContent = client ? `LIVE (sim) · rosbridge ${client.state} · ${cfg.wsUrl}` : "MOCK DATA (offline)";
    }
    frames++; workMs += performance.now() - w0;
    requestAnimationFrame(frame);
  }
  requestAnimationFrame(frame);

  // Headless perf hook: ?perf=SECONDS writes a JSON report into #perf (read via --dump-dom).
  const perf = Number(q.get("perf") ?? 0);
  if (perf > 0) {
    const t0 = performance.now(); let last = t0; let maxMs = 0; let f0 = -1;
    const tick = (t: number) => {
      if (f0 < 0) f0 = frames; maxMs = Math.max(maxMs, t - last); last = t;
      if ((t - t0) / 1000 < perf) { requestAnimationFrame(tick); return; }
      const secs = (t - t0) / 1000;
      const rep: PerfReport = { vehicles: n, frames: frames - f0, seconds: secs, fps: (frames - f0) / secs, maxFrameMs: maxMs, meanWorkMs: workMs / Math.max(1, frames) };
      $("perf").textContent = JSON.stringify(rep);
      document.title = "perf-done";
    };
    requestAnimationFrame(tick);
  }
}
export interface PerfReport { vehicles: number; frames: number; seconds: number; fps: number; maxFrameMs: number; meanWorkMs: number }
void start();
