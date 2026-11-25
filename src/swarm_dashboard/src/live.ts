// Live data source: per-vehicle subscriptions over rosbridge. The HUD is the ground/operator view (not a drone node), so it reads
// each vehicle's own topics. Phase comes from agent/status (the adapter's `status` still says TAKEOFF). Shows only what drones publish.
import { ClockEstimator } from "./clock";
import type { VehicleConfig } from "./config";
import { addEvent } from "./events";
import { activeName, ModeView, SOURCE_STALE_S } from "./mode";
import type { RosbridgeClient } from "./rosbridge";
import type { DataSource, VehicleInfo } from "./source";
import { s2t, t2s } from "./staleness";
import { DroneStatus, Meta, SafetyEvent, SwarmState } from "./types";

export const VEHICLE_TOPICS = [
  { suffix: "agent/status", type: "swarm_interfaces/msg/DroneStatus", throttleMs: 100, queueLength: 1 },   // [ENG] <= 10 Hz (REQ-HUD-10)
  { suffix: "safety/events", type: "swarm_interfaces/msg/SafetyEvent", throttleMs: 0, queueLength: 50 },   // never downsampled
  { suffix: "cmd/active_source", type: "std_msgs/msg/String", throttleMs: 200, queueLength: 1 },           // [ENG] <= 5 Hz
] as const;
export const TRAIL_S = 45;       // [ENG] map trail length (sim s)

/** rosbridge sends uint8[] as base64 text. */
export function bytes(v: unknown): number[] {
  if (Array.isArray(v)) return v.map(Number);
  return typeof v === "string" ? Array.from(atob(v), (c) => c.charCodeAt(0)) : [];
}
const num = (v: unknown): number | null => (typeof v === "number" && Number.isFinite(v) ? v : null); // rosbridge sends NaN/inf as null

/** ROS DroneStatus (JSON) -> HUD view model. Fields no publisher fills are null ("not reported"), never shown as real values. */
export function toDrone(id: string, m: any): DroneStatus {
  const flags: string[] = Array.isArray(m.health_flags) ? m.health_flags.map(String) : [];
  const p = m.pose?.position, q = m.pose?.orientation;
  const x = num(p?.x), y = num(p?.y), z = num(p?.z);
  const located = !flags.includes("no_position_estimate") && x !== null && y !== null && z !== null;
  const yaw = q ? Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)) : NaN;
  const reasons = bytes(m.loc_reasons), links = Array.isArray(m.links) ? m.links : [];
  // The adapter leaves loc / link / energy at the message defaults (all zero, empty): that is "no data", not "nominal".
  const energy = num(m.energy_fraction);
  return {
    meta: { ...(m.meta as Meta), vehicle_id: id },
    role: m.role === 0 ? 0 : 1,
    phase: num(m.phase),
    pose: located ? { position: { x: x!, y: y!, z: z! }, yaw: Number.isFinite(yaw) ? yaw : 0 } : null,
    alt_agl_m: located ? num(m.alt_agl_m) : null,
    energy_fraction: energy !== null && energy > 0 ? energy : null,
    loc_state: m.loc_state === 0 && reasons.length === 0 ? null : num(m.loc_state), loc_reasons: reasons,
    links, link_loss_state: m.link_loss_state === 0 && links.length === 0 ? null : num(m.link_loss_state),
    control_mode: m.control_mode === 1 ? 1 : 0, health: m.health === 1 || m.health === 2 ? m.health : 0, health_flags: flags,
    task: null, // no task feed exists yet
  };
}

/** A configured vehicle that has never been heard from: zero measurement_time => UNKNOWN badge. */
export function silentDrone(v: VehicleConfig): DroneStatus {
  const zero = s2t(0);
  return {
    meta: { schema_version: 0, vehicle_id: v.id, mission_id: "", frame_id: "", measurement_time: zero, publication_time: zero, sequence: 0,
      valid_until: zero, provenance: [], quality: 0, quality_reasons: [], authority_term: 0 },
    role: v.initial_role === "leader" ? 0 : 1, phase: null, pose: null, alt_agl_m: null, energy_fraction: null, loc_state: null,
    loc_reasons: [], links: [], link_loss_state: null, control_mode: null, health: null, health_flags: [], task: null,
  };
}

interface Track { drone: DroneStatus; source: string | null; sourceWallMs: number; updates: number; trail: { x: number; y: number; t: number }[] }

export class LiveSource implements DataSource {
  readonly name = "live";
  private tracks = new Map<string, Track>();
  private events: SafetyEvent[] = [];
  private clock: ClockEstimator;

  constructor(private vehicles: VehicleConfig[], client: Pick<RosbridgeClient, "subscribe">, private wallMs: () => number = () => performance.now()) {
    this.clock = new ClockEstimator(wallMs);
    for (const v of vehicles) {
      const t: Track = { drone: silentDrone(v), source: null, sourceWallMs: 0, updates: 0, trail: [] };
      this.tracks.set(v.id, t);
      const handlers: Record<string, (m: any) => void> = {
        "agent/status": (m) => this.onStatus(v.id, t, m),
        "safety/events": (m) => this.onEvent(v.id, m),
        "cmd/active_source": (m) => { t.source = String(m.data); t.sourceWallMs = this.wallMs(); },
      };
      for (const s of VEHICLE_TOPICS) client.subscribe(`${v.namespace}/${s.suffix}`, s.type, handlers[s.suffix], { throttleMs: s.throttleMs, queueLength: s.queueLength });
    }
  }

  private onStatus(id: string, t: Track, m: any): void {
    if (!m?.meta) return;
    t.drone = toDrone(id, m); t.updates++;
    this.clock.observe(t2s(t.drone.meta.publication_time));
    const when = t2s(t.drone.meta.measurement_time), p = t.drone.pose?.position;
    if (p) {
      const last = t.trail[t.trail.length - 1];
      if (!last || Math.hypot(p.x - last.x, p.y - last.y) > 0.5) t.trail.push({ x: p.x, y: p.y, t: when });
      while (t.trail.length && when - t.trail[0].t > TRAIL_S) t.trail.shift();
    }
  }
  private onEvent(id: string, m: any): void {
    if (!m?.meta) return;
    this.clock.observe(t2s(m.meta.publication_time));
    this.events = addEvent(this.events, { meta: { ...m.meta, vehicle_id: id }, rule_id: String(m.rule_id), action: m.action, detail: String(m.detail) });
  }

  now(): number { return this.clock.now(); }
  private leaderId(): string {
    const heard = [...this.tracks].find(([, t]) => t.updates > 0 && t.drone.role === 0);
    return heard?.[0] ?? this.vehicles.find((v) => v.initial_role === "leader")?.id ?? "";
  }
  state(): SwarmState {
    const drones = this.vehicles.map((v) => this.tracks.get(v.id)!.drone);
    const now = this.now(), lead = this.leaderId();
    const term = this.tracks.get(lead)?.drone.meta.authority_term ?? 0;
    return { meta: { ...silentDrone(this.vehicles[0]).meta, vehicle_id: "hud", measurement_time: s2t(now) }, leader_id: lead, term,
      lease_expiry: s2t(0), membership: this.vehicles.map((v) => v.id), drones };
  }
  safetyEvents(): SafetyEvent[] { return this.events; }
  private sourceOf(id: string): string | null {
    const t = this.tracks.get(id);
    return t && t.source !== null && (this.wallMs() - t.sourceWallMs) / 1000 <= SOURCE_STALE_S ? t.source : null;
  }
  mode(): ModeView {
    const id = this.leaderId(), d = this.tracks.get(id)?.drone;
    const fresh = !!d && d.control_mode !== null && this.now() - t2s(d.meta.measurement_time) <= SOURCE_STALE_S;
    return { leaderId: id, requested: !fresh ? "UNKNOWN" : d!.control_mode === 1 ? "MANUAL LEADER" : "AUTONOMY", active: activeName(this.sourceOf(id)) };
  }
  info(id: string): VehicleInfo { return { activeSource: this.sourceOf(id), updates: this.tracks.get(id)?.updates ?? 0 }; }
  trail(id: string) { return this.tracks.get(id)?.trail ?? []; }
}
