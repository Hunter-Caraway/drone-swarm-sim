// Data sources. Subscribe-only. "mock" is the offline skeleton; "live" (live.ts) reads the swarm over rosbridge (ADR-4 default).
import { SafetyEvent, SwarmState } from "./types";
import { mockSafetyEvents, mockState, MockOptions } from "./mock";
import { activeName, ModeView } from "./mode";

export interface VehicleInfo { activeSource: string | null; updates: number }
export interface DataSource {
  readonly name: string;
  now(): number;                       // sim-clock estimate (s)
  state(): SwarmState;
  safetyEvents(): SafetyEvent[];       // newest first
  mode(): ModeView;
  info?(id: string): VehicleInfo;
  trail?(id: string): readonly { x: number; y: number }[];
  setVehicles?(n: number): void;
}

export class MockSource implements DataSource {
  readonly name = "mock";
  private t0 = performance.now();
  private events: SafetyEvent[] = [];
  private lastEvent = 0;
  constructor(private opts: MockOptions) {}
  now(): number { return 1000 + (performance.now() - this.t0) / 1000; }
  state(): SwarmState { return mockState(this.opts, this.now()); }
  safetyEvents(): SafetyEvent[] {
    const now = this.now(), fresh = mockSafetyEvents(now);
    if (fresh.length && now - this.lastEvent > 5) { this.lastEvent = now; this.events = [...fresh, ...this.events].slice(0, 20); }
    return this.events;
  }
  mode(): ModeView {
    const st = this.state(), lead = st.drones.find((d) => d.meta.vehicle_id === st.leader_id);
    const requested = lead?.control_mode === 1 ? "MANUAL LEADER" : "AUTONOMY";
    return { leaderId: st.leader_id, requested, active: activeName(lead?.control_mode === 1 ? "MANUAL_LEADER" : "AUTONOMY") };
  }
  setVehicles(n: number): void { this.opts = { ...this.opts, vehicles: n }; }
}
