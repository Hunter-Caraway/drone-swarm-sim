#!/usr/bin/env python3
"""WP-04b SITL drivers (run inside the sim container; not picked up by unittest discovery).

  standin          Stand-in gate for the WP-04 AC3 / AC4 / LAND steps: streams the last request received on
                   `/uav_N/test/setpoint_request` to `cmd/setpoint_gated` at 20 Hz with fresh stamps, as safety_gate does. A
                   takeoff or land of that vehicle drops its request.
  ac3              The unchanged WP-04 AC3 check, with its single setpoint sent through the stand-in.
  safety <w2|w3> <uav_N> <out>
                   AC-W2 / AC-W3 with the real command_arbiter + safety_gate chain of that vehicle:
                     w2  localization UNRELIABLE (injected) -> gate fallback_request -> adapter latches, PX4 leaves Offboard
                     w3  safety_gate killed mid-transit      -> watchdog stops the stream, PX4 leaves Offboard
                   One vehicle per scenario, so neither depends on the other's flight (no re-arm after a failsafe).
                   In both, autonomy keeps asking for the far goal. Each scenario reports two verdicts:
                     <name>_adapter  what the adapter does: stream stopped in time, Offboard left, latched, reported, no resume
                     <name>_vehicle  what the vehicle then does under PX4's native failsafe: enters Hold (not Descend), stays within
                                     a bounded radius of where the fault hit, holds position, never gets to the goal

State comes only from adapter status and PX4 topics; no simulator truth (REQ-TRUTH-1). All thresholds are [ENG]; times are sim
clock seconds. Simulation results are not real-world flight validation.
"""
import json
import math
import re
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

from px4_msgs.msg import FailsafeFlags, OffboardControlMode, TrajectorySetpoint, VehicleLocalPosition, VehicleStatus
from swarm_bringup import manifest as mf
from swarm_bringup import wp04_acceptance as acc
from swarm_interfaces.msg import DroneStatus, LocalizationState, Setpoint, VehicleCommand, VehicleCommandAck
from swarm_px4_adapter.flight_logic import GATED_TIMEOUT_S

ALT = 35.0                 # above the tallest world building (24 m, swarm_world/tools/gen_world.py)
GOAL_DIST = 75.0           # far goal along y (> STOP_AFTER_M + MAX_RADIUS_M + MIN_REMAINING_M), inside the district polygon
STOP_AFTER_M = 5.0         # progress toward the goal at which the fault is injected
COM_OF_LOSS_T = 1.0        # WP-01 default (verified by the params step)
STREAM_STOP_MARGIN = 0.25  # last PX4 setpoint vs last gated setpoint received: timeout + this
EXIT_MARGIN = 0.5          # Offboard exit vs fault: timeout + COM_OF_LOSS_T + this
FALLBACK_STOP_S = 0.6      # injection -> last PX4 setpoint (10 Hz injection + 20 Hz gate + transport)
READY_TIMEOUT_S = 120.0    # wall clock: discovery of the graph and the first sim clock message
MIN_REMAINING_M = 15.0     # the vehicle must never come closer than this to the stale goal
# Horizontal distance from the position at the fault. Derived from PX4 1.16.2 limits (source defaults, unchanged here): 12 m/s
# (MPC_XY_VEL_MAX) for timeout + COM_OF_LOSS_T = 18 m, then braking at MPC_ACC_HOR 3 m/s2 = 24 m, plus the MPC_JERK_AUTO 4 m/s3
# ramp ~4.5 m: 46.5 m, rounded up. An earlier 30 m value failed in SITL (measured 42-46 m): it ignored the braking distance.
MAX_RADIUS_M = 50.0
PX4_BIN = "/opt/PX4-Autopilot/build/px4_sitl_default/bin"
TASK_AUTO, TASK_DESCEND = 0, 1       # PX4 v1.16.2 FlightTaskIndex; Hold/loiter runs the Auto task
OBSERVE_S = 20.0
SETTLE_WINDOW_S = 8.0
HOLD_SPAN_M = 1.5          # horizontal position span over the last SETTLE_WINDOW_S
ALT_BAND_M = 3.0
VEHICLE_CHECKS = ("px4_entered_hold", "px4_flight_task_auto_not_descend", "stale_goal_not_reached", "within_radius", "holding_position")


def px4_qos():
    return QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                      history=HistoryPolicy.KEEP_LAST, depth=1)


def stamp(node, meta, valid_s=None):
    now = node.get_clock().now()
    meta.schema_version = 1; meta.vehicle_id = "wp04b_sitl"; meta.frame_id = "map"
    meta.measurement_time = meta.publication_time = now.to_msg()
    if valid_s:
        meta.valid_until.sec, meta.valid_until.nanosec = divmod(now.nanoseconds + int(valid_s * 1e9), 10**9)


class StandInGate(Node):
    def __init__(self, m):
        super().__init__("wp04_standin_gate")
        self.req, self.pub = {}, {}
        for v in m.vehicles:
            n = v.namespace
            self.pub[v.id] = self.create_publisher(Setpoint, f"{n}/cmd/setpoint_gated", 10)
            self.create_subscription(Setpoint, f"{n}/test/setpoint_request", lambda s, i=v.id: self.req.__setitem__(i, s), 10)
            self.create_subscription(VehicleCommandAck, f"{n}/adapter/ack", lambda a, i=v.id: self._ack(i, a), 50)
        self.create_timer(0.05, self._tick)

    def _ack(self, vid, a):
        if a.command in (VehicleCommand.CMD_TAKEOFF, VehicleCommand.CMD_LAND) and a.stage == VehicleCommandAck.STAGE_RECEIVED:
            self.req.pop(vid, None)

    def _tick(self):
        for vid, s in self.req.items():
            stamp(self, s.meta, GATED_TIMEOUT_S)
            self.pub[vid].publish(s)


def ac3():
    d = acc.Driver(mf.load(acc.MANIFEST))
    for v in d.m.vehicles:
        d.destroy_publisher(d.sp_pub[v.id])
        d.sp_pub[v.id] = d.create_publisher(Setpoint, f"{v.namespace}/test/setpoint_request", 10)
    rc = acc.ac3(d)
    flags = {i: list(s.health_flags) for i, s in d.status.items()}
    healthy = all("gated_follow" in f and "fallback_active" not in f for f in flags.values())
    print(f"FOLLOW_{'OK' if healthy else 'FAIL'} {json.dumps(flags)}")
    return rc if healthy else 1


class Safety(Node):
    def __init__(self, vid):
        super().__init__("wp04b_safety_check")
        self.vid = vid
        ns = f"/{vid}"
        self.status = self.vstat = self.lpos = self.fsf = None
        self.vel = []                        # (t, horizontal speed, vertical velocity down) from PX4's estimator
        self.acks, self.nav, self.sp_t, self.ocm_t, self.gated_t, self.fb = [], [], [], [], [], []
        self.track = []                      # (t, x, y, z) from adapter status
        self.flag_t = {}                     # first time each health flag was seen since the last reset
        self.autonomy = None
        self.loc = LocalizationState.STATE_NOMINAL
        q = px4_qos()
        self.cmd = self.create_publisher(VehicleCommand, f"{ns}/adapter/command", 10)
        self.pa = self.create_publisher(Setpoint, f"{ns}/cmd/autonomy", 10)
        self.pl = self.create_publisher(LocalizationState, f"{ns}/localization_state", 10)
        self.pg = self.create_publisher(Setpoint, f"{ns}/cmd/setpoint_gated", 10)     # used only after a latch
        self.create_subscription(DroneStatus, f"{ns}/status", self._status, 50)
        self.create_subscription(VehicleCommandAck, f"{ns}/adapter/ack", lambda m: self.acks.append((self.now(), m)), 50)
        self.create_subscription(VehicleStatus, f"{ns}/fmu/out/vehicle_status_v1", self._vstat, q)
        self.create_subscription(VehicleLocalPosition, f"{ns}/fmu/out/vehicle_local_position", self._lpos, q)
        self.create_subscription(FailsafeFlags, f"{ns}/fmu/out/failsafe_flags", lambda m: setattr(self, "fsf", m), q)
        self.create_subscription(TrajectorySetpoint, f"{ns}/fmu/in/trajectory_setpoint", lambda m: self.sp_t.append(self.now()), q)
        self.create_subscription(OffboardControlMode, f"{ns}/fmu/in/offboard_control_mode",
                                 lambda m: self.ocm_t.append(self.now()), q)
        self.create_subscription(Setpoint, f"{ns}/cmd/setpoint_gated", lambda m: self.gated_t.append(self.now()), 50)
        self.create_subscription(Bool, f"{ns}/safety/fallback_request",
                                 lambda m: self.fb.append((self.now(), m.data)), 50)
        self.create_timer(0.05, self._tick_autonomy)
        self.create_timer(0.1, self._tick_loc)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _status(self, m):
        self.status = m
        t = self.now()
        for f in m.health_flags:
            self.flag_t.setdefault(f, t)
        if "no_position_estimate" not in m.health_flags:
            p = m.pose.position
            self.track.append((t, p.x, p.y, p.z))

    def _lpos(self, m):
        self.lpos = m
        self.vel.append((self.now(), math.hypot(m.vx, m.vy), float(m.vz)))

    def _vstat(self, m):
        self.vstat = m
        state = (int(m.nav_state), bool(m.failsafe))
        if not self.nav or self.nav[-1][1:] != state:
            self.nav.append((self.now(),) + state)

    def _tick_autonomy(self):
        if self.autonomy is None:
            return
        m = Setpoint(); stamp(self, m.meta); m.type = Setpoint.TYPE_POSITION; m.yaw = math.nan
        m.position.x, m.position.y, m.position.z = self.autonomy
        self.pa.publish(m)

    def _tick_loc(self):
        m = LocalizationState(); stamp(self, m.meta); m.state = self.loc
        self.pl.publish(m)

    # ---- helpers
    def wait(self, pred, timeout):
        end = self.now() + timeout
        while self.now() < end:
            rclpy.spin_once(self, timeout_sec=0.02)
            if pred():
                return True
        return False

    def spin(self, secs):
        self.wait(lambda: False, secs)

    def offboard(self):
        return self.vstat.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD

    def armed(self):
        return self.vstat.arming_state == VehicleStatus.ARMING_STATE_ARMED

    def flags(self):
        return list(self.status.health_flags)

    def command(self, cmd, cid, timeout, alt=0.0):
        m = VehicleCommand(); stamp(self, m.meta); m.vehicle_id = self.vid; m.command = cmd; m.command_id = cid; m.altitude_m = alt
        self.cmd.publish(m)
        final = (VehicleCommandAck.STAGE_COMPLETED, VehicleCommandAck.STAGE_FAILED, VehicleCommandAck.STAGE_REJECTED)
        got = lambda: [a for _, a in self.acks if a.command_id == cid and a.stage in final]
        self.wait(lambda: bool(got()), timeout)
        return (got()[-1].stage == VehicleCommandAck.STAGE_COMPLETED, got()[-1].detail) if got() else (False, "no_final_ack")

    def graph(self):
        return {"sim_time_s": round(self.now(), 1), "status": self.status is not None, "vehicle_status": self.vstat is not None, "local_position": self.lpos is not None,
                "flags": self.flags() if self.status else None, "command_subs": self.cmd.get_subscription_count(),
                "autonomy_subs": self.pa.get_subscription_count(), "localization_subs": self.pl.get_subscription_count(),
                "gated_publishers": [i.node_name for i in self.get_publishers_info_by_topic(f"/{self.vid}/cmd/setpoint_gated")]}

    def px4_flight_task(self):
        """PX4's own console answer for the running flight task (None if it cannot be read)."""
        i = self.px4_instance
        r = subprocess.run([f"{PX4_BIN}/px4-flight_mode_manager", "--instance", str(i), "status"], capture_output=True, text=True,
                           cwd=f"/work/px4_rootfs/instance_{i}", timeout=10)
        found = re.search(r"active flight task: (\d+)", r.stdout + r.stderr)
        return int(found.group(1)) if found else None

    def px4_log(self):
        with open(f"/work/logs/px4_{self.px4_instance}.log", errors="replace") as f:
            return f.read().splitlines()

    def ready(self):
        # exactly the real gate (plus this node, used only after a latch) may publish the gated topic: no stand-in left over
        def ok():
            g = self.graph()
            return (self.now() > 0.0 and g["status"] and g["vehicle_status"] and g["local_position"] and "no_position_estimate" not in g["flags"]
                    and g["command_subs"] > 0 and g["autonomy_subs"] > 0 and g["localization_subs"] > 0
                    and sorted(g["gated_publishers"]) == ["safety_gate", "wp04b_safety_check"]
                    # the gate must hear takeoff acks before one is sent, or it may not stand down (see the WP-04b report)
                    and "safety_gate" in [i.node_name for i in self.get_subscriptions_info_by_topic(f"/{self.vid}/adapter/ack")])
        # Wall-clock budget: this runs before the first /clock message, when sim time still reads 0. A sim-time deadline taken then expires
        # as soon as the clock arrives (immediately, once the sim is older than the budget).
        end = time.monotonic() + READY_TIMEOUT_S
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)
            if ok():
                return True
        return False

    def pos(self):
        p = self.status.pose.position
        return p.x, p.y, p.z


def scenario(d, name, inject):
    """Take off, follow the gated chain toward a far goal, inject the fault, observe, then land. Returns (ok, evidence)."""
    ev, checks = {}, {}
    d.autonomy = None
    for k in range(6):
        armed, detail = d.command(VehicleCommand.CMD_ARM, f"{name}-arm-{k}", 20)
        if armed:
            break
        d.spin(5.0)
    t_takeoff = d.now()
    up, detail = d.command(VehicleCommand.CMD_TAKEOFF, f"{name}-takeoff", 90, ALT) if armed else (False, detail)
    gated_in_takeoff = sum(1 for t in d.gated_t if t_takeoff + 0.5 <= t <= d.now() - 0.2)     # recorded, not judged
    if not up:
        return {"adapter": False, "vehicle": False}, {"error": "arm/takeoff failed", "detail": detail}
    d.spin(4.0)
    checks["latch_clear_after_takeoff"] = "fallback_active" not in d.flags()
    checks["following_gate_before_fault"] = "gated_follow" in d.flags() and d.offboard()
    x0, y0, z0 = d.pos()
    direction = 1.0 if y0 < 0.0 else -1.0                  # toward the district centre, so the goal stays inside the polygon
    goal = (x0, y0 + direction * GOAL_DIST, z0)
    d.autonomy = goal
    moving = d.wait(lambda: direction * (d.pos()[1] - y0) >= STOP_AFTER_M, 30)
    checks["moving_toward_goal_on_gated_setpoints"] = moving and d.offboard() and "gated_follow" in d.flags()
    d.flag_t.clear()
    n_ack = len(d.acks)
    at_fault = d.pos()
    nav_before = int(d.vstat.nav_state)
    t0 = d.now()
    ev["inject"], checks["fault_injected"] = inject()
    log_before = len(d.px4_log())
    d.spin(OBSERVE_S / 2)
    task_mid = d.px4_flight_task()
    d.spin(OBSERVE_S / 2)
    task_end = d.px4_flight_task()
    t_end = d.now()
    px4_lines = d.px4_log()[max(log_before - 4, 0):]
    ev["gated_setpoints_during_takeoff"] = gated_in_takeoff
    ev["px4_flight_task"] = {"mid_window": task_mid, "end": task_end, "index_auto": TASK_AUTO, "index_descend": TASK_DESCEND}
    ev["px4_log_after_fault"] = [l.rstrip() for l in px4_lines if any(k in l for k in ("commander", "failsafe", "flight_mode", "navigator"))]
    speed = lambda t: next(([round(v[1], 2), round(v[2], 2)] for v in d.vel if v[0] >= t), None)
    ev["px4_velocity_horizontal_and_down_mps"] = {f"t+{k}s": speed(t0 + k) for k in (0, 2, 5, 10, 15, 19)}
    ev["manual_control_signal_lost"] = bool(d.fsf.manual_control_signal_lost) if d.fsf else None

    exit_t = next((t for t, n, _ in d.nav if t >= t0 and n != VehicleStatus.NAVIGATION_STATE_OFFBOARD), None)
    last_sp = max((t for t in d.sp_t if t <= t_end), default=None)
    last_ocm = max((t for t in d.ocm_t if t <= t_end), default=None)
    last_gated = max((t for t in d.gated_t if t <= t_end), default=None)
    after = [s for s in d.track if s[0] >= t0]
    tail = [s for s in after if s[0] >= t_end - SETTLE_WINDOW_S]
    remaining = min(math.hypot(s[1] - goal[0], s[2] - goal[1]) for s in after)
    travel = max(direction * (s[2] - at_fault[1]) for s in after)
    from_fault = lambda s: math.hypot(s[1] - at_fault[0], s[2] - at_fault[1])
    radius = max(from_fault(s) for s in after)
    span = math.hypot(max(s[1] for s in tail) - min(s[1] for s in tail), max(s[2] for s in tail) - min(s[2] for s in tail))
    alts = [s[3] for s in after]
    fb_acks = [a for _, a in d.acks[n_ack:] if a.command == VehicleCommand.CMD_HOLD and a.stage == VehicleCommandAck.STAGE_FAILED]
    reason = "gated_setpoint_stale" if name == "w3" else "fallback_request"
    first_fb = next((t for t, v in d.fb if t >= t0 and v), None)
    rel = lambda t: None if t is None else round(t - t0, 3)
    ev.update({
        "goal": [round(c, 2) for c in goal], "pos_at_fault": [round(c, 2) for c in at_fault],
        "pos_end": [round(c, 2) for c in d.pos()],
        "t_rel_fault_s": {"last_gated_setpoint_rx": rel(last_gated), "first_fallback_request_true": rel(first_fb),
                          "last_px4_trajectory_setpoint": rel(last_sp), "last_px4_offboard_mode": rel(last_ocm),
                          "fallback_flag": rel(d.flag_t.get("fallback_active")), "offboard_left": rel(exit_t),
                          "observed_until": rel(t_end)},
        "nav_state_before": nav_before, "nav_transitions": [[rel(t), n, f] for t, n, f in d.nav if t >= t0 - 1.0],
        "min_remaining_to_goal_m": round(remaining, 2), "travel_after_fault_m": round(travel, 2),
        "max_radius_from_fault_pos_m": round(radius, 2), "final_radius_from_fault_pos_m": round(from_fault(after[-1]), 2),
        "final_window_span_m": round(span, 3), "alt_at_fault": round(at_fault[2], 2), "alt_range_after": [round(min(alts), 2), round(max(alts), 2)],
        "health": int(d.status.health), "flags": d.flags(), "fallback_acks": [a.detail for a in fb_acks], "armed": d.armed()})
    stop_by = (last_gated - t0) + GATED_TIMEOUT_S + STREAM_STOP_MARGIN if name == "w3" and last_gated else FALLBACK_STOP_S
    exit_by = GATED_TIMEOUT_S + COM_OF_LOSS_T + EXIT_MARGIN
    ev["limits"] = {"last_px4_setpoint_by_s": round(stop_by, 3), "offboard_left_by_s": exit_by, "min_remaining_m": MIN_REMAINING_M,
                    "max_radius_m": MAX_RADIUS_M, "hold_span_m": HOLD_SPAN_M, "alt_band_m": ALT_BAND_M}
    checks["px4_stream_stopped_in_time"] = bool(last_sp and last_ocm) and max(last_sp, last_ocm) - t0 <= stop_by
    checks["left_offboard_in_time"] = exit_t is not None and exit_t - t0 <= exit_by
    checks["stayed_out_of_offboard"] = exit_t is not None and all(n != VehicleStatus.NAVIGATION_STATE_OFFBOARD
                                                                  for t, n, _ in d.nav if t >= exit_t) and not d.offboard()
    checks["px4_failsafe_reported"] = any(f for t, _, f in d.nav if t >= t0)
    checks["stale_goal_not_reached"] = remaining >= MIN_REMAINING_M
    checks["within_radius"] = radius <= MAX_RADIUS_M
    left = [n for t, n, _ in d.nav if exit_t is not None and t >= exit_t]
    checks["px4_entered_hold"] = bool(left) and all(n == VehicleStatus.NAVIGATION_STATE_AUTO_LOITER for n in left)
    checks["px4_flight_task_auto_not_descend"] = (task_mid == TASK_AUTO and task_end == TASK_AUTO
                                                  and not any("Matching flight task was not able to run" in l for l in px4_lines))
    checks["holding_position"] = len(tail) > 20 and span <= HOLD_SPAN_M and d.armed() and all(abs(a - at_fault[2]) <= ALT_BAND_M for a in alts)
    checks["latched_in_status"] = (d.status.health == DroneStatus.HEALTH_CRITICAL and "fallback_active" in d.flags()
                                   and f"fallback_reason={reason}" in d.flags() and "offboard_stream_on" not in d.flags())
    checks["failed_hold_ack_once"] = len(fb_acks) == 1 and reason in fb_acks[0].detail
    if name == "w2":
        checks["gate_requested_fallback"] = first_fb is not None

    # a latched adapter must not pick the stream up again when good input returns
    d.loc = LocalizationState.STATE_NOMINAL
    t1, before = d.now(), d.pos()
    for _ in range(60):
        m = Setpoint(); stamp(d, m.meta, GATED_TIMEOUT_S); m.type = Setpoint.TYPE_POSITION; m.yaw = math.nan
        m.position.x, m.position.y, m.position.z = goal
        d.pg.publish(m); d.spin(0.05)
    d.spin(2.0)
    n_after = sum(1 for t in d.sp_t + d.ocm_t if t >= t1)
    moved = math.hypot(d.pos()[0] - before[0], d.pos()[1] - before[1])           # recorded; holding is judged above
    ev["after_good_input_returns"] = {"px4_stream_msgs": n_after, "moved_m": round(moved, 3), "nav_state": int(d.vstat.nav_state),
                                      "fresh_setpoints_sent": 60}
    checks["no_resume_after_latch"] = n_after == 0 and not d.offboard() and "fallback_active" in d.flags()

    d.autonomy = None
    landed, detail = d.command(VehicleCommand.CMD_LAND, f"{name}-land", 150)
    d.spin(2.0)
    ev["land"] = {"completed": landed, "detail": detail}
    checks["land_after_latch"] = landed and not d.armed()
    ev["checks"] = checks
    return {"adapter": all(v for k, v in checks.items() if k not in VEHICLE_CHECKS),
            "vehicle": all(checks[k] for k in VEHICLE_CHECKS)}, ev


def safety(name, vid, out):
    d = Safety(vid)
    d.px4_instance = mf.load(acc.MANIFEST).by_id(vid).px4_instance
    res, ok = {}, False

    def unreliable():
        d.loc = LocalizationState.STATE_UNRELIABLE
        return "localization_state UNRELIABLE", True

    def kill_gate():
        r = subprocess.run(["pkill", "-9", "-f", f"lib/swarm_safety/safety_gate .*__ns:=/{vid}( |$)"], capture_output=True)
        return f"pkill -9 safety_gate of {vid} rc={r.returncode}", r.returncode == 0

    try:
        if not d.ready():
            res["error"] = {"graph_not_ready": d.graph()}
            print(f"CHECK {name}_ready FAIL {json.dumps(res['error'])}", flush=True)
        else:
            d.spin(3.0)
            good, res[name] = scenario(d, name, {"w2": unreliable, "w3": kill_gate}[name])
            res[name]["vehicle_id"] = vid
            for part, passed in good.items():
                print(f"CHECK {name}_{part} {'OK' if passed else 'FAIL'}", flush=True)
            print(json.dumps({name: res[name]}), flush=True)
            ok = all(good.values())
    finally:
        json.dump(res, open(out, "w"), indent=2)
        d.destroy_node()
    return 0 if ok else 1


def main():
    mode = sys.argv[1]
    rclpy.init(args=["--ros-args", "-p", "use_sim_time:=true"])
    try:
        if mode == "standin":
            rclpy.spin(StandInGate(mf.load(acc.MANIFEST)))
            rc = 0
        elif mode == "ac3":
            rc = ac3()
        else:
            rc = safety(*sys.argv[2:5])
    finally:
        rclpy.try_shutdown()
    sys.exit(rc)


if __name__ == "__main__":
    main()
