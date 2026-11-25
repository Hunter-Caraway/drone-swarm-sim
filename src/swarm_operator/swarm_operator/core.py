"""Operator gateway core (REQ-HUD-10, REQ-PAD-3/4/7): validate a typed request, decide what (if anything) to command. No ROS.

Deadman. The frozen OperatorRequest has no deadman field, so the deadman IS the MANUAL_VELOCITY stream: a sender publishes it only while
its deadman control is held. Each accepted request yields exactly one velocity command, valid for `deadman_timeout_s`. The gateway never
repeats or extends a command, so release, stall or disconnect simply stops the commands and the arbiter's own timeout selects HOLD.

Fresh press. After TOGGLE_MODE or HOLD, a velocity stream that was already running is refused until it has paused for `rearm_gap_s`
(the sender released the deadman and pressed again). An operator HOLD latches the supervisor hold until such a fresh press (in
MANUAL_LEADER) or a TOGGLE_MODE.

Times passed to `handle` are the operator-side monotonic clock (seconds). All limits are [ENG]; none is research-established.
"""
import math
from dataclasses import dataclass
from typing import Any, List, Optional, Tuple

# OperatorRequest.type values (duplicated to stay ROS-free; test_node.py checks them against the generated msg)
TOGGLE_MODE, MANUAL_VELOCITY, HOLD, RELEASE_DRONE, SET_INTENT, APPOINT_LEADER = range(6)
TYPE_NAMES = ("TOGGLE_MODE", "MANUAL_VELOCITY", "HOLD", "RELEASE_DRONE", "SET_INTENT", "APPOINT_LEADER")
AUTONOMY, MANUAL = "AUTONOMY", "MANUAL_LEADER"

DEADMAN_TIMEOUT_S = 0.5       # [ENG] REQ-PAD-4 staleness bound; also the command's valid_until
REARM_GAP_S = 0.25            # [ENG] silence that counts as "deadman released and pressed again"
MAX_HORIZONTAL_MPS = 3.0      # [ENG] manual speed limits; over-limit requests are rejected, not silently clamped
MAX_CLIMB_MPS = 1.5           # [ENG]
MAX_YAW_RATE_RPS = 1.0        # [ENG]
LIMIT_TOL = 1e-3              # [ENG] float32 round-off on a full-deflection request


@dataclass(frozen=True)
class Request:
    seq: int
    type: int
    vx: float = 0.0           # forward, m/s (heading-relative, body FLU)
    vy: float = 0.0           # left, m/s
    vz: float = 0.0           # unused: vertical motion is climb_rate
    yaw_rate: float = 0.0     # rad/s, counter-clockwise positive
    climb_rate: float = 0.0   # m/s, up positive
    drone_id: str = ""


@dataclass(frozen=True)
class Result:
    accepted: bool
    reason: str
    actions: Tuple[Tuple[str, Any], ...] = ()     # ("mode", str) | ("hold", bool) | ("velocity", (vx, vy, climb, yaw_rate))


class Gateway:
    def __init__(self, leader_id: str, deadman_timeout_s=DEADMAN_TIMEOUT_S, rearm_gap_s=REARM_GAP_S,
                 max_horizontal=MAX_HORIZONTAL_MPS, max_climb=MAX_CLIMB_MPS, max_yaw_rate=MAX_YAW_RATE_RPS):
        self.leader_id = leader_id
        self.deadman_timeout_s = deadman_timeout_s
        self.rearm_gap_s = rearm_gap_s
        self.max_horizontal, self.max_climb, self.max_yaw_rate = max_horizontal, max_climb, max_yaw_rate
        self.mode = AUTONOMY          # requested mode (the arbiter starts in AUTONOMY)
        self.held = False             # this gateway has latched the supervisor hold
        self.need_fresh = False
        self.last_velocity_rx: Optional[float] = None     # any MANUAL_VELOCITY, accepted or not
        self.last_accepted: Optional[float] = None

    def deadman_active(self, now: float) -> bool:
        return self.last_accepted is not None and now - self.last_accepted <= self.deadman_timeout_s

    def handle(self, r: Request, now: float, link_ok: bool = True) -> Result:
        gap = None
        if r.type == MANUAL_VELOCITY:
            gap = math.inf if self.last_velocity_rx is None else now - self.last_velocity_rx
            self.last_velocity_rx = now
        if r.type not in (TOGGLE_MODE, MANUAL_VELOCITY, HOLD):
            name = TYPE_NAMES[r.type] if 0 <= r.type < len(TYPE_NAMES) else str(r.type)
            return Result(False, f"unsupported request type {name}")
        if r.drone_id and r.drone_id != self.leader_id:
            return Result(False, f"manual control applies to the leader ({self.leader_id}) only, not {r.drone_id} (REQ-PAD-7)")
        if not link_ok:
            self.last_accepted = None
            return Result(False, f"command chain of {self.leader_id} is not connected")
        if r.type == TOGGLE_MODE:
            return self._toggle()
        if r.type == HOLD:
            self.held, self.need_fresh, self.last_accepted = True, True, None
            return Result(True, f"HOLD forwarded to {self.leader_id}", (("hold", True),))
        return self._velocity(r, now, gap)

    def _toggle(self) -> Result:
        self.mode = MANUAL if self.mode == AUTONOMY else AUTONOMY
        self.need_fresh, self.last_accepted = True, None
        actions: List[Tuple[str, Any]] = [("mode", self.mode)]
        if self.held:                 # only a hold this gateway latched is lifted
            self.held = False
            actions.append(("hold", False))
        return Result(True, f"requested={self.mode} forwarded to {self.leader_id}", tuple(actions))

    def _velocity(self, r: Request, now: float, gap: float) -> Result:
        error = self._invalid(r)
        if error:
            self.last_accepted = None
            return Result(False, error)
        if self.mode != MANUAL:
            return Result(False, "not in MANUAL_LEADER mode")
        if self.need_fresh and gap <= self.rearm_gap_s:
            return Result(False, "deadman must be released and pressed again after TOGGLE_MODE / HOLD (REQ-PAD-3)")
        actions: List[Tuple[str, Any]] = []
        if self.held:
            self.held = False
            actions.append(("hold", False))
        self.need_fresh, self.last_accepted = False, now
        actions.append(("velocity", (r.vx, r.vy, r.climb_rate, r.yaw_rate)))
        return Result(True, "velocity forwarded", tuple(actions))

    def _invalid(self, r: Request) -> Optional[str]:
        if not all(math.isfinite(v) for v in (r.vx, r.vy, r.vz, r.yaw_rate, r.climb_rate)):
            return "non-finite velocity payload"
        if r.vz != 0.0:
            return "velocity.z must be 0: vertical motion is climb_rate"
        if math.hypot(r.vx, r.vy) > self.max_horizontal + LIMIT_TOL:
            return f"horizontal speed {math.hypot(r.vx, r.vy):.2f} m/s exceeds {self.max_horizontal} m/s"
        if abs(r.climb_rate) > self.max_climb + LIMIT_TOL:
            return f"climb rate {r.climb_rate:.2f} m/s exceeds {self.max_climb} m/s"
        if abs(r.yaw_rate) > self.max_yaw_rate + LIMIT_TOL:
            return f"yaw rate {r.yaw_rate:.2f} rad/s exceeds {self.max_yaw_rate} rad/s"
        return None
