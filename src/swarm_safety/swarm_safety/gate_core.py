"""Stateful safety-gate step shared by the ROS node and the tests: inputs -> verdict (REQ-SAF-9/10/12)."""
from __future__ import annotations

from dataclasses import dataclass, replace
from typing import Optional

from .rules import (ACT_REJECT, LOC_UNRELIABLE, Config, Decision, Event, VehicleCtx, Verdict, evaluate,
                    hold_decision)


@dataclass
class GateInputs:
    now: float
    source: Optional[str]              # arbiter heartbeat value (AUTONOMY/MANUAL_LEADER/HOLD) or None if never seen
    source_time: float                 # time of last arbiter heartbeat
    sp: Optional[tuple]                # latest arbitrated setpoint
    sp_time: float
    ctx: Optional[VehicleCtx]          # None if no pose yet
    ctx_time: float                    # data time of the OLDEST of DroneStatus / LocalizationState (meta-based in the node)
    sp_error: Optional[str] = None     # set when the setpoint cannot be envelope-checked (unsupported type / frame)


def gate_step(cfg: Config, i: GateInputs) -> Decision:
    # REQ-SAF-10: arbiter failure => HOLD
    if i.source is None or i.now - i.source_time > cfg.cmd_timeout_s:
        return hold_decision(cfg, _fresh(cfg, i), "REQ-SAF-10", "arbiter heartbeat timeout")
    ctx = _fresh(cfg, i)
    if ctx is None:
        return hold_decision(cfg, None, "REQ-SAF-10", "own pose/localization timeout")
    if i.source == "HOLD":
        return hold_decision(cfg, ctx, "REQ-SAF-10", "HOLD requested (supervisor or no fresh source)")
    if i.sp is None or i.now - i.sp_time > cfg.cmd_timeout_s:
        return hold_decision(cfg, ctx, "REQ-SAF-10", "setpoint input timeout")
    if i.sp_error and ctx.loc_state != LOC_UNRELIABLE:
        d = Decision(Verdict.REJECT, None, [Event("REQ-SAF-9", ACT_REJECT, i.sp_error)])
    else:
        d = evaluate(cfg, ctx, i.sp)
    if d.verdict is Verdict.REJECT:
        # a rejected setpoint never leaves the previous command running: hold at current pose
        h = hold_decision(cfg, ctx, "REQ-SAF-9", "setpoint rejected; holding")
        return Decision(Verdict.REJECT if h.verdict is Verdict.HOLD else h.verdict, h.setpoint, d.events + h.events)
    return d


def _fresh(cfg: Config, i: GateInputs) -> Optional[VehicleCtx]:
    if i.ctx is None or i.now - i.ctx_time > cfg.status_timeout_s:
        return None
    return i.ctx


class HoldLatch:
    """Keeps a HOLD stationary. Without it "current pose" is re-sampled every tick, so the hold point drifts with the vehicle.
    The pose at HOLD entry (also after a REJECT) is reused until a setpoint passes or the HOLD fails."""

    def __init__(self):
        self.point = None

    def clear(self):
        self.point = None

    def apply(self, d: Decision) -> Decision:
        if d.verdict not in (Verdict.HOLD, Verdict.REJECT) or d.setpoint is None:
            self.point = None
            return d
        if self.point is None:
            self.point = d.setpoint
        return replace(d, setpoint=self.point)


class TakeoffYield:
    """While the adapter executes a directed TAKEOFF it owns the position goal; a gated setpoint would overwrite it (the adapter
    accepts setpoints as soon as it is armed in Offboard). The gate therefore publishes no setpoint between the adapter's
    RECEIVED and COMPLETED/FAILED acks for that command_id. `max_s` bounds the yield if the final ack is lost."""

    def __init__(self, max_s: float = 90.0):          # [ENG] > adapter ARM_TIMEOUT_S + CLIMB_EXTRA_S (72 s)
        self.max_s = max_s
        self.command_id = None
        self.until = 0.0

    def on_ack(self, command_id: str, begun: bool, ended: bool, now: float) -> None:
        if begun and command_id != self.command_id:
            self.command_id, self.until = command_id, now + self.max_s
        elif ended and command_id == self.command_id:
            self.command_id = None

    def active(self, now: float) -> bool:
        return self.command_id is not None and now <= self.until
