// Mode indicator for the leader. "requested" = DroneStatus.control_mode (the mode the vehicle was asked to be in);
// "active" = the command arbiter's cmd/active_source (the source that is actually driving: AUTONOMY, MANUAL_LEADER or HOLD).
export interface ModeView {
  leaderId: string;
  requested: "AUTONOMY" | "MANUAL LEADER" | "UNKNOWN";
  active: "AUTONOMY" | "MANUAL LEADER" | "HOLD" | "UNKNOWN";
}
export const SOURCE_STALE_S = 1.5; // [ENG] cmd/active_source carries no timestamp: judged by arrival age

export function activeName(source: string | null): ModeView["active"] {
  return source === "AUTONOMY" || source === "HOLD" ? source : source === "MANUAL_LEADER" ? "MANUAL LEADER" : "UNKNOWN";
}

export function modeHtml(m: ModeView): string {
  const cls = (s: string) => s.replace(/ /g, "-").toLowerCase();
  return `<div class="mode ${cls(m.requested)}" data-requested="${m.requested}" data-active="${m.active}">` +
    `<strong>${m.requested}</strong><span>leader ${m.leaderId.replace(/[^A-Za-z0-9_]/g, "")} · requested <b>${m.requested}</b> · active source <b class="${cls(m.active)}">${m.active}</b></span></div>`;
}
