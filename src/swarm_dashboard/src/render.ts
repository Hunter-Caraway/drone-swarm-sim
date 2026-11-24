import { badgeFor, Badge } from "./staleness";
import { DroneStatus, HEALTH_NAMES, LINK_NAMES, LL_NAMES, LOC_NAMES, LOC_REASON_NAMES, PHASE_NAMES, SwarmState } from "./types";
import { PANEL_STUBS } from "./panels";

const C = { bg: "#0b1217", grid: "#14242d", edge: "#2ee6d6", leader: "#ffd23f", scout: "#7fd1ff", stale: "#f0a030", unknown: "#5a6870", text: "#cfe8ee" };

export function drawMap(ctx: CanvasRenderingContext2D, w: number, h: number, st: SwarmState, now: number, rangeM = 150): void {
  ctx.fillStyle = C.bg; ctx.fillRect(0, 0, w, h);
  const cx = w / 2, cy = h / 2, k = Math.min(w, h) / 2 / rangeM; // metres -> px, north-up: +y(north) is up
  ctx.strokeStyle = C.grid; ctx.lineWidth = 1; ctx.beginPath();
  for (let m = -rangeM; m <= rangeM; m += 25) { ctx.moveTo(cx + m * k, 0); ctx.lineTo(cx + m * k, h); ctx.moveTo(0, cy - m * k); ctx.lineTo(w, cy - m * k); }
  ctx.stroke();
  ctx.strokeStyle = C.edge; ctx.setLineDash([6, 6]); ctx.beginPath(); ctx.arc(cx, cy, 100 * k, 0, Math.PI * 2); ctx.stroke(); ctx.setLineDash([]); // placeholder boundary (REQ-HUD-2 stub)
  for (const d of st.drones) {
    const b = badgeFor(d.meta, now);
    const x = cx + d.pose.position.x * k, y = cy - d.pose.position.y * k, ang = -d.pose.yaw;
    ctx.save(); ctx.translate(x, y); ctx.rotate(ang);
    ctx.globalAlpha = b.freshness === "fresh" ? 1 : b.freshness === "stale" ? 0.65 : 0.3;
    const col = b.freshness === "unknown" ? C.unknown : b.freshness === "stale" ? C.stale : d.role === 0 ? C.leader : C.scout;
    ctx.fillStyle = col; ctx.strokeStyle = col;
    if (d.role === 0) { ctx.beginPath(); ctx.moveTo(11, 0); ctx.lineTo(-8, 7); ctx.lineTo(-4, 0); ctx.lineTo(-8, -7); ctx.closePath(); ctx.fill(); } // leader chevron
    else { ctx.beginPath(); ctx.arc(0, 0, 6, 0, Math.PI * 2); ctx.stroke(); ctx.beginPath(); ctx.moveTo(8, 0); ctx.lineTo(0, 0); ctx.stroke(); } // scout ring + heading
    ctx.restore();
    ctx.fillStyle = col; ctx.font = "10px monospace"; ctx.fillText(d.meta.vehicle_id.replace("uav_", "") + (b.freshness !== "fresh" ? "?" : ""), x + 9, y - 9);
  }
  ctx.fillStyle = C.edge; ctx.font = "12px monospace"; ctx.fillText("N", cx - 4, 14); // north-up indicator
}

export function drawCompass(ctx: CanvasRenderingContext2D, w: number, h: number, headingRad: number): void {
  ctx.fillStyle = "#0e1a21"; ctx.fillRect(0, 0, w, h);
  const pxPerDeg = w / 180; const hd = ((90 - headingRad * 180 / Math.PI) % 360 + 360) % 360; // compass bearing from ENU yaw
  ctx.font = "12px monospace"; ctx.textAlign = "center"; ctx.fillStyle = C.text; ctx.strokeStyle = C.edge;
  for (let d = -90; d <= 90; d += 5) {
    const brg = ((Math.round(hd) + d) % 360 + 360) % 360; if (brg % 5) continue; const x = w / 2 + (brg - hd + (brg - hd > 180 ? -360 : brg - hd < -180 ? 360 : 0)) * pxPerDeg;
    if (x < 0 || x > w) continue; ctx.beginPath(); ctx.moveTo(x, h); ctx.lineTo(x, h - (brg % 45 === 0 ? 12 : 6)); ctx.stroke();
    const names: Record<number, string> = { 0: "N", 45: "NE", 90: "E", 135: "SE", 180: "S", 225: "SW", 270: "W", 315: "NW" };
    if (names[brg]) ctx.fillText(names[brg], x, 12);
  }
  ctx.fillStyle = C.leader; ctx.fillRect(w / 2 - 1, 0, 2, h); ctx.textAlign = "start";
}

function esc(s: string): string { return s.replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]!)); }

function cardHtml(d: DroneStatus, b: Badge, leaderId: string): string {
  const unk = b.freshness === "unknown";
  const v = (s: string) => (unk ? "—" : s);
  const links = d.links.map((l) => `<span class="lk lk${l.state}">${esc(l.peer_id.replace("uav_", ""))}:${LINK_NAMES[l.state]}</span>`).join("");
  const reasons = d.loc_reasons.map((r) => LOC_REASON_NAMES[r]).join(",");
  return `<article class="card ${b.freshness}" data-id="${esc(d.meta.vehicle_id)}" data-freshness="${b.freshness}">` +
    `<header><span class="role r${d.role}">${d.role === 0 ? "▲ LEADER" : "● SCOUT"}</span><b>${esc(d.meta.vehicle_id)}</b>` +
    `<span class="badge ${b.freshness}" data-badge="${b.freshness}" title="measurement age ${b.measAgeS?.toFixed(2) ?? "n/a"}s, publication age ${b.pubAgeS?.toFixed(2) ?? "n/a"}s">${esc(b.label)}</span></header>` +
    `<dl><dt>phase</dt><dd>${v(PHASE_NAMES[d.phase] ?? "?")}</dd><dt>alt AGL</dt><dd>${v(d.alt_agl_m.toFixed(1) + " m")}</dd>` +
    `<dt>energy</dt><dd>${v(Math.round(d.energy_fraction * 100) + "%")}</dd>` +
    `<dt>loc</dt><dd>${v(LOC_NAMES[d.loc_state] + (reasons ? " (" + reasons + ")" : ""))}</dd>` +
    `<dt>link-loss</dt><dd>${v(LL_NAMES[d.link_loss_state] ?? "?")}</dd><dt>task</dt><dd>${v(d.task ?? "—")}</dd>` +
    `<dt>term</dt><dd>${v(String(d.meta.authority_term))}${d.meta.vehicle_id === leaderId ? " (leader)" : ""}</dd><dt>health</dt><dd>${v(HEALTH_NAMES[d.health])}</dd></dl>` +
    `<div class="links">${unk ? "" : links}</div></article>`;
}

export function renderCards(el: HTMLElement, st: SwarmState, now: number): void {
  el.innerHTML = st.drones.map((d) => cardHtml(d, badgeFor(d.meta, now), st.leader_id)).join("");
}

export function renderStubs(el: HTMLElement): void {
  el.innerHTML = PANEL_STUBS.map((p) => `<section class="stub" data-panel="${p.id}"><h4>${esc(p.title)}</h4><small>${p.req} — not yet implemented</small></section>`).join("");
}
