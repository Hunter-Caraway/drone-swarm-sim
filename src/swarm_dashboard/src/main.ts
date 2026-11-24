import { drawCompass, drawMap, renderCards, renderStubs } from "./render";
import { MockGatewayTransport, OperatorGateway } from "./gateway";
import { MockSource } from "./source";
import { REQ_TYPE } from "./types";

const q = new URLSearchParams(location.search);
const n = Number(q.get("n") ?? 3);
const src = new MockSource({ vehicles: n, staleIds: n >= 3 ? ["uav_3"] : [], unknownIds: n >= 6 ? ["uav_6"] : [] });
const transport = new MockGatewayTransport();
const gateway = new OperatorGateway(transport); transport.gw = gateway;

const $ = (id: string) => document.getElementById(id)!;
const map = $("map") as HTMLCanvasElement, compass = $("compass") as HTMLCanvasElement;
const mctx = map.getContext("2d")!, cctx = compass.getContext("2d")!;
renderStubs($("stubs"));
$("hold").addEventListener("click", async () => { const a = await gateway.request({ type: REQ_TYPE.HOLD }); $("ack").textContent = `HOLD ${a.accepted ? "acknowledged" : "rejected"} (${a.reason})`; });
const sel = $("vehicles") as HTMLSelectElement;
sel.addEventListener("change", () => src.setVehicles(sel.value === "12" ? 12 : 3));
sel.value = n === 12 ? "12" : "3";

let frames = 0; let lastCards = 0; let workMs = 0;
export interface PerfReport { vehicles: number; frames: number; seconds: number; fps: number; maxFrameMs: number; meanWorkMs: number }
function frame(): void {
  const w0 = performance.now();
  const st = src.state(), now = src.now();
  drawMap(mctx, map.width, map.height, st, now);
  const lead = st.drones.find((d) => d.meta.vehicle_id === st.leader_id);
  drawCompass(cctx, compass.width, compass.height, lead?.pose.yaw ?? 0);
  if (performance.now() - lastCards > 100) { renderCards($("cards"), st, now); lastCards = performance.now(); } // cards at 10 Hz, map at display rate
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
