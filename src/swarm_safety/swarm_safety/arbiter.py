"""command_arbiter core: exactly ONE active setpoint source per vehicle (doc 01 §4.2, REQ-SAF-9/10).

Sources: AUTONOMY (planner), MANUAL_LEADER (operator gateway; app mode, PX4 stays Offboard), HOLD (supervisor).
Priority: supervisor HOLD > selected mode. A stale selected source yields HOLD (never "last command continues").
The arbiter does NOT enforce the envelope; everything it forwards still goes through the safety_gate, so a
manual source cannot bypass it (REQ-SAF-9).
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, Optional, Tuple

AUTONOMY, MANUAL_LEADER, HOLD = "AUTONOMY", "MANUAL_LEADER", "HOLD"
SOURCES = (AUTONOMY, MANUAL_LEADER)
Vec3 = Tuple[float, float, float]


@dataclass
class Arbiter:
    is_leader: bool = False
    timeout_s: float = 0.5                 # [ENG] REQ-SAF-10
    mode: str = AUTONOMY
    supervisor_hold: bool = False
    _last: Dict[str, Tuple[float, Vec3]] = field(default_factory=dict)
    notes: list = field(default_factory=list)

    def set_mode(self, mode: str) -> bool:
        if mode not in SOURCES:
            self.notes.append(f"unknown mode {mode!r} ignored")
            return False
        if mode == MANUAL_LEADER and not self.is_leader:
            self.notes.append("MANUAL_LEADER refused: vehicle is not the leader")
            return False
        self.mode = mode
        return True

    def push(self, source: str, now: float, sp: Vec3) -> None:
        """Record a setpoint from a source. Setpoints from non-selected sources are stored but never forwarded."""
        if source in SOURCES:
            self._last[source] = (now, sp)

    def select(self, now: float) -> Tuple[str, Optional[Vec3]]:
        """Return (active_source, setpoint). Exactly one source is active; HOLD carries no setpoint."""
        if self.supervisor_hold:
            return HOLD, None
        got = self._last.get(self.mode)
        if got is None or now - got[0] > self.timeout_s:
            return HOLD, None
        return self.mode, got[1]
