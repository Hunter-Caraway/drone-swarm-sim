// Deterministic MOCK source shaped like the frozen SwarmState/DroneStatus/Meta msgs.
// Includes deliberately stale and unknown vehicles so AC2 has something to render.
import { DroneStatus, LinkState, Meta, SwarmState, SafetyEvent } from "./types";
import { s2t } from "./staleness";

export interface MockOptions { vehicles: number; staleIds?: string[]; unknownIds?: string[] }

function meta(id: string, meas: number, pub: number, seq: number, term: number): Meta {
  return {
    schema_version: 1, vehicle_id: id, mission_id: "mock_mission", frame_id: "map",
    measurement_time: s2t(meas), publication_time: s2t(pub), sequence: seq, valid_until: s2t(meas + 3),
    provenance: [id], quality: 0.9, quality_reasons: [], authority_term: term,
  };
}

const TASKS = ["FRONTIER", "STRUCTURE_PERIMETER", "ENVELOPE_VERIFY", "REOBSERVE", "HOLD", "RENDEZVOUS", "ESCORT_LEADER"];

/** Pure function of (opts, t): same inputs always give the same state. */
export function mockState(opts: MockOptions, tNow: number): SwarmState {
  const n = opts.vehicles;
  const stale = new Set(opts.staleIds ?? []);
  const unknown = new Set(opts.unknownIds ?? []);
  const drones: DroneStatus[] = [];
  const ids: string[] = [];
  for (let i = 1; i <= n; i++) ids.push(`uav_${i}`);
  for (let i = 0; i < n; i++) {
    const id = ids[i];
    const leader = i === 0;
    const a = tNow * (leader ? 0.05 : 0.08 + 0.004 * i) + i * 2.399963;
    const rad = leader ? 25 : 60 + 12 * (i % 5);
    const x = Math.cos(a) * rad, y = Math.sin(a) * rad * 0.8;
    const yaw = a + Math.PI / 2;
    let age = 0.15 + 0.05 * (i % 3);
    if (stale.has(id)) age = 2.6;
    if (unknown.has(id)) age = 9.0;
    const links: LinkState[] = ids.filter((p) => p !== id).slice(0, 4).map((p, k) => ({
      peer_id: p, state: (k === 3 && i % 4 === 3 ? 1 : 0) as 0 | 1, ratio: k === 3 && i % 4 === 3 ? 0.6 : 0.98,
    }));
    const degraded = i % 5 === 4;
    drones.push({
      meta: meta(id, tNow - age, tNow - age + 0.05, Math.floor(tNow * 10), 7),
      role: leader ? 0 : 1, phase: 1, pose: { position: { x, y, z: leader ? 35 : 12 + (i % 4) * 2 }, yaw },
      alt_agl_m: leader ? 35 : 12 + (i % 4) * 2, energy_fraction: Math.max(0.12, 0.95 - 0.006 * i - tNow * 0.0005),
      loc_state: degraded ? 1 : 0, loc_reasons: degraded ? [1, 5] : [], links,
      link_loss_state: i % 6 === 5 ? 1 : 0, control_mode: 0, health: degraded ? 1 : 0, health_flags: [],
      task: leader ? null : TASKS[i % TASKS.length],
    });
  }
  return { meta: meta("swarm", tNow - 0.1, tNow, Math.floor(tNow * 10), 7), leader_id: "uav_1", term: 7,
    lease_expiry: s2t(tNow + 2.5), membership: ids, drones };
}

export function mockSafetyEvents(tNow: number): SafetyEvent[] {
  return tNow % 20 < 1 ? [{ meta: meta("uav_2", tNow, tNow, 1, 7), rule_id: "REQ-SAF-3", action: 1, detail: "mock CLAMP (ceiling)" }] : [];
}
