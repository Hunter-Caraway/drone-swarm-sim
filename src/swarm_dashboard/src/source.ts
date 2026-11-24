// Data sources. Subscribe-only. Default transport is rosbridge (ADR-4 undecided); the skeleton runs off the mock.
import { SafetyEvent, SwarmState } from "./types";
import { mockSafetyEvents, mockState, MockOptions } from "./mock";

export interface DataSource {
  readonly name: string;
  now(): number;                       // sim-clock estimate (s)
  state(): SwarmState;
  safetyEvents(): SafetyEvent[];
  setVehicles?(n: number): void;
}

export class MockSource implements DataSource {
  readonly name = "mock";
  private t0 = performance.now();
  constructor(private opts: MockOptions) {}
  now(): number { return 1000 + (performance.now() - this.t0) / 1000; }
  state(): SwarmState { return mockState(this.opts, this.now()); }
  safetyEvents(): SafetyEvent[] { return mockSafetyEvents(this.now()); }
  setVehicles(n: number): void { this.opts = { ...this.opts, vehicles: n }; }
}

/** Placeholder for the default rosbridge path (subscribe-only; topics /swarm/state, /swarm/safety_events, /swarm/map_delta). */
export const ROSBRIDGE_SUBSCRIPTIONS = ["/swarm/state", "/swarm/safety_events", "/swarm/map_delta"] as const;
