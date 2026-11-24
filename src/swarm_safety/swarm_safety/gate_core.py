"""Stateful safety-gate step shared by the ROS node and the tests: inputs -> verdict (REQ-SAF-9/10/12)."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

from .rules import (Config, Decision, VehicleCtx, Verdict, evaluate, hold_decision)


@dataclass
class GateInputs:
    now: float
    source: Optional[str]              # arbiter heartbeat value (AUTONOMY/MANUAL_LEADER/HOLD) or None if never seen
    source_time: float                 # time of last arbiter heartbeat
    sp: Optional[tuple]                # latest arbitrated setpoint
    sp_time: float
    ctx: Optional[VehicleCtx]          # None if no pose yet
    ctx_time: float                    # last DroneStatus / LocalizationState time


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
