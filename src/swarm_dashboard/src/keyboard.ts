// Keyboard flying controls (D-P0-3): key state -> OperatorRequest payloads. Pure logic, no DOM and no I/O (controls.ts wires it).
//
// Deadman: MANUAL_VELOCITY is produced only while a motion key is physically held. Release, focus loss, a hidden page or a stalled
// page simply stop the requests; the gateway never repeats a command, so the arbiter's own timeout selects HOLD (REQ-PAD-4 intent).
// Fresh press: HOLD, mode toggle, hold release and focus loss forget all held keys, so a key must be released and pressed again
// (matches the gateway's REQ-PAD-3 rule). Auto-repeat never starts or revives a press. All numbers are [ENG].
import { REQ_TYPE, OperatorRequest } from "./types";

export type Payload = Omit<OperatorRequest, "seq">;
export type Command = "toggle" | "hold" | "release";
export type Axis = "fwd" | "left" | "yaw" | "climb";

export const SPEEDS = { horizontalMps: 2.0, climbMps: 1.0, yawRps: 0.5 }; // [ENG] inside the gateway limits 3 / 1.5 / 1
export const SEND_PERIOD_MS = 50;  // [ENG] 20 Hz, well inside the gateway's 0.5 s deadman
export const QUIET_MS = 400;       // [ENG] silence before a new press after toggle / hold; > the gateway's 0.25 s rearm gap

// KeyboardEvent.code (physical position, independent of layout).
export const MOTION_KEYS: Record<string, readonly [Axis, 1 | -1]> = {
  KeyW: ["fwd", 1], ArrowUp: ["fwd", 1], KeyS: ["fwd", -1], ArrowDown: ["fwd", -1],
  KeyA: ["left", 1], ArrowLeft: ["left", 1], KeyD: ["left", -1], ArrowRight: ["left", -1],
  KeyQ: ["yaw", 1], KeyE: ["yaw", -1],
  KeyR: ["climb", 1], KeyF: ["climb", -1],
};
export const COMMAND_KEYS: Record<string, Command> = { KeyM: "toggle", KeyH: "hold", Space: "hold", KeyG: "release" };

export interface KeyInput { code: string; repeat?: boolean; ctrlKey?: boolean; metaKey?: boolean; altKey?: boolean }

/** Velocity request for the held keys, or null when nothing should move (no key, or opposite keys cancel out). */
export function velocityFor(codes: Iterable<string>): Payload | null {
  const a: Record<Axis, number> = { fwd: 0, left: 0, yaw: 0, climb: 0 };
  const seen = new Set<string>();
  for (const c of codes) {
    const m = MOTION_KEYS[c];
    if (!m || seen.has(m.join())) continue; // W and ArrowUp together are one press, not double speed
    seen.add(m.join()); a[m[0]] += m[1];
  }
  if (!a.fwd && !a.left && !a.yaw && !a.climb) return null;
  const norm = Math.max(1, Math.hypot(a.fwd, a.left)); // diagonal flies at the same speed as straight
  return {
    type: REQ_TYPE.MANUAL_VELOCITY,
    velocity: { x: (a.fwd / norm) * SPEEDS.horizontalMps, y: (a.left / norm) * SPEEDS.horizontalMps, z: 0 },
    yaw_rate: a.yaw * SPEEDS.yawRps, climb_rate: a.climb * SPEEDS.climbMps,
  };
}

/**
 * Requests for an operator command. "release" lifts a latched HOLD with the frozen request types only: in MANUAL LEADER one
 * zero-velocity fresh press (the gateway lifts its hold; the vehicle stays put and returns to HOLD by timeout); in AUTONOMY a
 * toggle round trip, which ends in AUTONOMY with the hold lifted. With the mode unknown nothing is sent.
 */
export function commandRequests(cmd: Command, mode: "AUTONOMY" | "MANUAL LEADER" | "UNKNOWN"): Payload[] {
  if (cmd === "toggle") return [{ type: REQ_TYPE.TOGGLE_MODE }];
  if (cmd === "hold") return [{ type: REQ_TYPE.HOLD }];
  if (mode === "MANUAL LEADER") return [{ type: REQ_TYPE.MANUAL_VELOCITY, velocity: { x: 0, y: 0, z: 0 }, yaw_rate: 0, climb_rate: 0 }];
  if (mode === "AUTONOMY") return [{ type: REQ_TYPE.TOGGLE_MODE }, { type: REQ_TYPE.TOGGLE_MODE }];
  return [];
}

export class Deadman {
  private held = new Set<string>();
  private lastVelocityMs = -Infinity;
  private quietUntilMs = -Infinity;

  /** Returns true if the key is one of ours (the caller then suppresses the browser's default action). */
  keyDown(e: KeyInput): boolean {
    if (e.ctrlKey || e.metaKey || e.altKey) { this.releaseAll(); return false; } // shortcuts can swallow the matching keyup
    if (!(e.code in MOTION_KEYS)) return e.code in COMMAND_KEYS;
    if (!e.repeat) this.held.add(e.code);
    return true;
  }
  keyUp(e: KeyInput): boolean { this.held.delete(e.code); return e.code in MOTION_KEYS || e.code in COMMAND_KEYS; }
  /** Focus loss, hidden page, lost connection. */
  releaseAll(): void { this.held.clear(); }
  /** Call before sending toggle / HOLD / release: ends the press and delays the next one past the gateway's rearm gap. */
  interrupt(): void { this.held.clear(); this.quietUntilMs = this.lastVelocityMs + QUIET_MS; }
  /** A velocity request left outside tick() (the zero-velocity hold release). */
  noteVelocity(nowMs: number): void { this.lastVelocityMs = nowMs; }
  /** Earliest time at which a velocity request counts as a fresh press at the gateway. */
  freshAtMs(): number { return this.quietUntilMs; }
  keys(): string[] { return [...this.held]; }
  /** The request to send now, or null. Call every SEND_PERIOD_MS. */
  tick(nowMs: number): Payload | null {
    if (nowMs < this.quietUntilMs) return null;
    const v = velocityFor(this.held);
    if (v) this.lastVelocityMs = nowMs;
    return v;
  }
}
