"""Per-vehicle supervisor state machine (PROTOTYPE, sim only). No ROS.

    WAIT -> ARMING -> TAKEOFF -> PATROL -> LANDING -> LANDED          (FAILED: gave up; nothing more is commanded)

It only asks: directed commands go to the adapter, patrol setpoints go to the command_arbiter. It never talks to PX4 (AGENTS rule 3)
and enforces no envelope; the safety_gate does that.

Mission phase: reported only from TAKEOFF onward (`phase` is None before), so a restarted agent whose arm request is refused because
the vehicle is airborne never relabels that vehicle's phase. All timings are [ENG].
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional, Tuple

from .patrol import PathFollower, PlanError, VehiclePlan, build_route, route_errors

WAIT, ARMING, TAKEOFF, PATROL, LANDING, LANDED, FAILED = "WAIT", "ARMING", "TAKEOFF", "PATROL", "LANDING", "LANDED", "FAILED"
AUTONOMY, MANUAL_LEADER = "AUTONOMY", "MANUAL_LEADER"
# VehicleCommand / VehicleCommandAck / DroneStatus values (duplicated to stay ROS-free; test_node.py checks them)
CMD_ARM, CMD_TAKEOFF, CMD_LAND = 0, 2, 3
ACK_RECEIVED, ACK_REJECTED, ACK_PX4, ACK_COMPLETED, ACK_FAILED = 0, 1, 2, 3, 4
PHASE_TAKEOFF, PHASE_MISSION, PHASE_LANDING = 0, 1, 4

ARM_ATTEMPTS = 8
ARM_RETRY_S = 5.0            # PX4 refuses arming until its preflight checks pass
ARM_ACK_TIMEOUT_S = 20.0     # > adapter ARM_TIMEOUT_S (12 s)
TAKEOFF_ATTEMPTS = 3
TAKEOFF_ACK_TIMEOUT_S = 90.0  # > adapter ARM_TIMEOUT_S + CLIMB_EXTRA_S (72 s)
LAND_ACK_TIMEOUT_S = 100.0    # > adapter LAND_TIMEOUT_S (90 s)
LAND_RETRY_S = 2.0


@dataclass(frozen=True)
class Command:
    command: int
    command_id: str
    altitude_m: float = 0.0


class Supervisor:
    def __init__(self, plan: VehiclePlan, lookahead_m: float, fence, run_id: str = "0"):
        self.plan, self.lookahead_m, self.fence, self.run_id = plan, lookahead_m, fence, run_id
        self.is_leader = plan.role == "leader"
        self.state = WAIT
        self.reason = ""
        self.mode = AUTONOMY
        self.follower: Optional[PathFollower] = None
        self.ready_since: Optional[float] = None
        self._cmd: Optional[Command] = None
        self._sent_at = 0.0
        self._retry_at = 0.0
        self._seq = 0
        self._attempts = {CMD_ARM: 0, CMD_TAKEOFF: 0}
        self._rejoin = False
        self.land_requested = False

    @property
    def phase(self) -> Optional[int]:
        return {TAKEOFF: PHASE_TAKEOFF, PATROL: PHASE_MISSION, LANDING: PHASE_LANDING, LANDED: PHASE_LANDING}.get(self.state)

    @property
    def manual(self) -> bool:
        return self.mode == MANUAL_LEADER

    def set_mode(self, mode: str):
        """Same acceptance rule as the command_arbiter: only the leader can be put in MANUAL_LEADER."""
        if mode not in (AUTONOMY, MANUAL_LEADER) or (mode == MANUAL_LEADER and not self.is_leader):
            return
        if self.mode == MANUAL_LEADER and mode == AUTONOMY:
            self._rejoin = True                 # the operator moved the vehicle: plan the way back from where it is now
        self.mode = mode

    def request_land(self):
        if self.state not in (LANDING, LANDED):
            self.land_requested = True

    def on_ack(self, command_id: str, stage: int, detail: str, now: float):
        c = self._cmd
        if c is None or command_id != c.command_id or stage not in (ACK_REJECTED, ACK_COMPLETED, ACK_FAILED):
            return
        self._cmd = None
        ok = stage == ACK_COMPLETED
        if c.command == CMD_ARM:
            if ok:
                self.state = TAKEOFF            # sent on the next tick: PX4 disarms an idle armed vehicle after COM_DISARM_PRFLT
                self._retry_at = now
            elif detail == "airborne":
                self._fail("arm refused: vehicle is already airborne")
            else:
                self._retry(CMD_ARM, ARM_ATTEMPTS, now + ARM_RETRY_S, f"arm {detail}")
        elif c.command == CMD_TAKEOFF:
            if ok:
                self.state = PATROL
                self.follower = None            # built from the pose on the next tick
            else:
                self.state = ARMING
                self._retry(CMD_TAKEOFF, TAKEOFF_ATTEMPTS, now + ARM_RETRY_S, f"takeoff {detail}")
        elif c.command == CMD_LAND:
            if ok:
                self.state = LANDED
            else:
                self._retry_at = now + LAND_RETRY_S

    def _retry(self, cmd: int, limit: int, at: float, why: str):
        self.reason = why
        if self._attempts[cmd] >= limit:
            self._fail(f"{why} (after {limit} attempts)")
        else:
            self._retry_at = at

    def _fail(self, why: str):
        self.state, self.reason, self._cmd = FAILED, why, None

    def _send(self, command: int, now: float, altitude: float = 0.0) -> Command:
        self._seq += 1
        if command in self._attempts:
            self._attempts[command] += 1
        self._cmd = Command(command, f"agent-{self.plan.vehicle_id}-{self.run_id}-{self._seq}", altitude)
        self._sent_at = now
        return self._cmd

    def tick(self, now: float, ready: bool, pose: Optional[Tuple[float, float, float]]):
        """Return (commands to send, patrol setpoint or None). `ready`: the control chain is up and the own pose is fresh.
        `pose`: fresh own position estimate, else None."""
        commands: List[Command] = []
        if self.land_requested:
            self.land_requested = False
            self.state, self._cmd, self._retry_at = LANDING, None, now
        if self.state == WAIT:
            if not ready:
                self.ready_since = None
            else:
                self.ready_since = now if self.ready_since is None else self.ready_since
                if now - self.ready_since >= self.plan.start_delay_s:
                    self.state, self._retry_at = ARMING, now
        if self.state in (ARMING, TAKEOFF):
            want = CMD_ARM if self.state == ARMING else CMD_TAKEOFF
            if self._cmd is None:
                if ready and now >= self._retry_at:
                    commands.append(self._send(want, now, self.plan.takeoff_alt_m if want == CMD_TAKEOFF else 0.0))
            elif now - self._sent_at > (ARM_ACK_TIMEOUT_S if want == CMD_ARM else TAKEOFF_ACK_TIMEOUT_S):
                self._cmd = None
                if want == CMD_ARM:
                    self._retry(CMD_ARM, ARM_ATTEMPTS, now, "arm: no final ack")
                else:
                    self._fail("takeoff: no final ack")    # the vehicle may be airborne: do not command it again blindly
        elif self.state == LANDING:
            if self._cmd is None and now >= self._retry_at:
                commands.append(self._send(CMD_LAND, now))
            elif self._cmd is not None and now - self._sent_at > LAND_ACK_TIMEOUT_S:
                self._cmd, self._retry_at = None, now
        return commands, self._patrol_setpoint(pose)

    def _patrol_setpoint(self, pose):
        if self.state != PATROL or self.manual or pose is None:
            return None
        if self.follower is None or self._rejoin:
            lead, loop = build_route(self.plan, pose, climb_first=self._rejoin)
            errors = route_errors(self.plan, lead, loop, self.fence)
            if errors:
                self._fail("; ".join(errors))
                return None
            try:
                self.follower, self._rejoin = PathFollower(lead, loop, self.lookahead_m), False
            except PlanError as e:
                self._fail(str(e))
                return None
        return self.follower.update(pose)
