// Mirrors of the FROZEN swarm_interfaces msgs (docs/01 §10). Mock-data shapes only; never edit the msgs.
export interface Time { sec: number; nanosec: number }
export interface Meta {
  schema_version: number; vehicle_id: string; mission_id: string; frame_id: string;
  measurement_time: Time; publication_time: Time; sequence: number; valid_until: Time;
  provenance: string[]; quality: number; quality_reasons: string[]; authority_term: number;
}
export interface Pose { position: { x: number; y: number; z: number }; yaw: number } // yaw rad, ENU (0 = +x/east)
export interface LinkState { peer_id: string; state: 0 | 1 | 2; ratio: number } // UP, SUSPECT, LOST
export const ROLE = { LEADER: 0, SCOUT: 1 } as const;
export const PHASE_NAMES = ["TAKEOFF", "MISSION", "ROLE_TRANSITION", "RECOVERY", "LANDING"];
export const LOC_NAMES = ["NOMINAL", "DEGRADED", "UNRELIABLE", "RECOVERING"];
export const LOC_REASON_NAMES = ["GNSS_ABSENT", "GNSS_NOISY", "GNSS_INCONSISTENT", "ODOM_STALE", "ESTIMATOR_RESET", "COVARIANCE_HIGH"];
export const LINK_NAMES = ["UP", "SUSPECT", "LOST"];
export const LL_NAMES = ["EXPLORE", "LINK_SUSPECT", "L1_LOCAL_MAP_RECONNECT", "L2_RENDEZVOUS", "L3_RETURN_TO_VERIFIED_SAFE_AREA", "RECOVERED_ESCORT", "CONTINGENCY_FAILED"];
export const CONTROL_NAMES = ["AUTO", "MANUAL_LEADER"];
export const HEALTH_NAMES = ["OK", "DEGRADED", "CRITICAL"];
export interface DroneStatus {
  meta: Meta;
  // null = the publisher did not report it (or nothing was received yet); the HUD never invents a value.
  role: 0 | 1; phase: number | null; pose: Pose | null; alt_agl_m: number | null; energy_fraction: number | null;
  loc_state: number | null; loc_reasons: number[]; links: LinkState[]; link_loss_state: number | null;
  control_mode: 0 | 1 | null; health: 0 | 1 | 2 | null; health_flags: string[];
  // View-model extras the HUD needs for REQ-HUD-5 (task from TaskAssignment, term from meta.authority_term).
  task: string | null;
}
export interface SwarmState {
  meta: Meta; leader_id: string; term: number; lease_expiry: Time; membership: string[]; drones: DroneStatus[];
}
export const SAFETY_ACTION_NAMES = ["REJECT", "CLAMP", "HOLD", "HOLD_FAILED"];
// count = HUD view-model extra: how many near-identical events this row stands for.
export interface SafetyEvent { meta: Meta; rule_id: string; action: 0 | 1 | 2 | 3; detail: string; count?: number }
export interface MapDelta { meta: Meta; base_version: number; layer: number; encoding: string; cells: number[] }

// OperatorRequest — the ONLY message the HUD emits (REQ-HUD-10).
export const REQ_TYPE = { TOGGLE_MODE: 0, MANUAL_VELOCITY: 1, HOLD: 2, RELEASE_DRONE: 3, SET_INTENT: 4, APPOINT_LEADER: 5 } as const;
export interface OperatorRequest { seq: number; type: number; drone_id?: string; velocity?: { x: number; y: number; z: number }; yaw_rate?: number; climb_rate?: number }
export interface OperatorAck { seq: number; accepted: boolean; reason: string }
