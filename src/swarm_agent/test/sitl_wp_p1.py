#!/usr/bin/env python3
"""WP-P1 SITL driver (run inside the sim container; not picked up by unittest discovery).

  <outdir>   One flight, in order: AC2 (autonomous arm/takeoff/patrol), AC3 (manual takeover of the leader and back), AC4 (fault
             injection: leader agent killed, leader gate killed, a scout's phase_relay killed), LAND (agent land path).

The driver starts the real P0 demo launch itself, so it records from before the first command. After that it only observes, and acts as
the operator through /operator/request (AC3), kills processes (AC4) and asks agents / adapters to land. It publishes no setpoint.
Positions come from adapter status and PX4 topics; no simulator truth (REQ-TRUTH-1). Thresholds are [ENG]; times are sim seconds.
Simulation results are not real-world flight validation.
"""
import csv
import json
import math
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

from px4_msgs.msg import TrajectorySetpoint, VehicleStatus
from swarm_agent import patrol as pt
from swarm_interfaces.msg import (DroneStatus, OperatorAck, OperatorRequest, SafetyEvent, Setpoint, VehicleCommand,
                                  VehicleCommandAck)

REPO = "/opt/swarm_repo"
LEADER, SCOUT_E, SCOUT_W = "uav_1", "uav_2", "uav_3"
VEHICLES = (LEADER, SCOUT_E, SCOUT_W)
BAND = {LEADER: (30.0, 40.0), SCOUT_E: (10.0, 20.0), SCOUT_W: (10.0, 20.0)}
NOMINAL = {LEADER: 35.0, SCOUT_E: 15.0, SCOUT_W: 15.0}
PATROL_S = 75.0               # AC2 window (the brief asks for >= 60)
BAND_TOL_M = 0.0
NOMINAL_TOL_M = 1.0
CEILING_M = 50.0
MIN_SEP_M = 8.0
AIRBORNE_Z_M = 1.0
PATH_ERR_M = 2.5              # distance from the planned loop while patrolling
MIN_PATH_FLOWN_M = 100.0      # over the AC2 window
ARM_TO_TAKEOFF_S = 3.0        # well inside COM_DISARM_PRFLT
STILL_SPAN_M = 1.0
MAX_RADIUS_M = 15.0           # travel from where a fault hit
SEND_PERIOD_WALL_S = 0.05


class Driver(Node):
    def __init__(self):
        super().__init__("wp_p1_driver")
        self.status, self.agent_state, self.vstat, self.active = {}, {}, {}, {}
        self.trace, self.events, self.acks, self.sources, self.op_acks = [], [], [], [], {}
        self.autonomy = {v: [] for v in VEHICLES}
        self.gated = {v: [] for v in VEHICLES}
        self.px4_sp = {v: [] for v in VEHICLES}
        self.fallback = {v: [] for v in VEHICLES}
        self.phases = {v: [] for v in VEHICLES}
        self.label, self.seq = "startup", 0
        q = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       history=HistoryPolicy.KEEP_LAST, depth=1)
        self.req = self.create_publisher(OperatorRequest, "/operator/request", 10)
        self.create_subscription(OperatorAck, "/operator/ack", lambda a: self.op_acks.__setitem__(a.seq, a), 200)
        self.agent_cmd, self.adapter_cmd = {}, {}
        for v in VEHICLES:
            ns = f"/{v}"
            sub = lambda t, topic, cb, depth=100: self.create_subscription(t, f"{ns}/{topic}", cb, depth)
            self.agent_cmd[v] = self.create_publisher(VehicleCommand, f"{ns}/agent/command", 10)
            self.adapter_cmd[v] = self.create_publisher(VehicleCommand, f"{ns}/adapter/command", 10)
            sub(DroneStatus, "status", lambda m, v=v: self._status(v, m))
            sub(DroneStatus, "agent/status", lambda m, v=v: self.phases[v].append((self.now(), int(m.phase), int(m.control_mode))))
            sub(String, "agent/state", lambda m, v=v: self.agent_state.__setitem__(v, m.data))
            sub(String, "cmd/active_source", lambda m, v=v: self._source(v, m.data))
            sub(VehicleCommandAck, "adapter/ack", lambda m, v=v: self.acks.append((self.now(), v, m)))
            sub(Setpoint, "cmd/autonomy", lambda m, v=v: self.autonomy[v].append((self.now(), m)))
            sub(Setpoint, "cmd/setpoint_gated", lambda m, v=v: self.gated[v].append((self.now(), m)))
            sub(Bool, "safety/fallback_request", lambda m, v=v: self.fallback[v].append((self.now(), m.data)))
            sub(SafetyEvent, "safety/events", lambda m, v=v: self.events.append((self.now(), v, m.rule_id, int(m.action), m.detail)), 200)
            self.create_subscription(VehicleStatus, f"{ns}/fmu/out/vehicle_status_v1", lambda m, v=v: self.vstat.__setitem__(v, m), q)
            self.create_subscription(TrajectorySetpoint, f"{ns}/fmu/in/trajectory_setpoint",
                                     lambda m, v=v: self.px4_sp[v].append(self.now()), q)

    # ---- recording ----------------------------------------------------------------------------------------------------------------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _status(self, v, m):
        self.status[v] = m
        if "no_position_estimate" not in m.health_flags:
            p = m.pose.position
            ph = self.phases[v][-1][1] if self.phases[v] else -1
            self.trace.append((round(self.now(), 3), v, self.label, round(p.x, 3), round(p.y, 3), round(p.z, 3), ph,
                               self.active.get(v, ""), int(self.vstat[v].nav_state) if v in self.vstat else -1))

    def _source(self, v, s):
        self.active[v] = s
        self.sources.append((self.now(), v, s))

    # ---- helpers ------------------------------------------------------------------------------------------------------------------
    def wait(self, pred, timeout_wall):
        end = time.monotonic() + timeout_wall
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)
            if pred():
                return True
        return False

    def spin(self, sim_s, pred=None):
        """Spin for sim_s sim seconds, or until pred() holds; returns pred's final value."""
        end = self.now() + sim_s
        self.wait(lambda: self.now() >= end or bool(pred and pred()), sim_s * 5 + 20)
        if self.now() < end and not (pred and pred()):
            raise RuntimeError("sim clock stalled")
        return bool(pred()) if pred else True

    def track(self, v, since, until=math.inf):
        return [r for r in self.trace if r[1] == v and since <= r[0] <= until]

    def pos(self, v):
        p = self.status[v].pose.position
        return p.x, p.y, p.z

    def span(self, v, since):
        t = self.track(v, since)
        if len(t) < 6:
            return math.inf
        return math.dist([min(r[i] for r in t) for i in (3, 4, 5)], [max(r[i] for r in t) for i in (3, 4, 5)])

    def flown(self, v, since, until=math.inf):
        t = self.track(v, since, until)
        return sum(math.dist(a[3:6], b[3:6]) for a, b in zip(t, t[1:]))

    def count(self, series, since, until=math.inf):
        return sum(1 for e in series if since <= (e[0] if isinstance(e, tuple) else e) <= until)

    def srcs(self, v, since, until=math.inf):
        return sorted({s for t, vv, s in self.sources if vv == v and since <= t <= until})

    def evs(self, v, since, until=math.inf, rule=None, action=None):
        return [e for e in self.events if e[1] == v and since <= e[0] <= until
                and (rule is None or e[2] == rule) and (action is None or e[3] == action)]

    def publishers(self, topic):
        return sorted(i.node_name for i in self.get_publishers_info_by_topic(topic))

    def ask(self, kind):
        self.seq += 1
        s = self.seq
        self.req.publish(OperatorRequest(seq=s, type=kind))
        if not self.wait(lambda: s in self.op_acks, 5):
            raise RuntimeError(f"no operator ack seq={s}")
        a = self.op_acks[s]
        print(f"ACK seq={s} type={kind} accepted={a.accepted} reason={a.reason}", flush=True)
        return a

    def stream(self, sim_s, fwd=0.0, left=0.0, climb=0.0):
        """Hold the deadman: velocity requests at 20 Hz wall."""
        end, next_send, wall_end = self.now() + sim_s, 0.0, time.monotonic() + sim_s * 5 + 20
        while self.now() < end and time.monotonic() < wall_end:
            if time.monotonic() >= next_send:
                next_send = time.monotonic() + SEND_PERIOD_WALL_S
                self.seq += 1
                m = OperatorRequest(seq=self.seq, type=OperatorRequest.TYPE_MANUAL_VELOCITY)
                m.velocity.x, m.velocity.y, m.climb_rate = float(fwd), float(left), float(climb)
                self.req.publish(m)
            rclpy.spin_once(self, timeout_sec=0.005)

    def land(self, pub, v, cid):
        m = VehicleCommand()
        m.meta.schema_version, m.meta.vehicle_id, m.meta.frame_id = 1, "wp_p1_sitl", "map"
        m.meta.measurement_time = m.meta.publication_time = self.get_clock().now().to_msg()
        m.vehicle_id, m.command, m.command_id = v, VehicleCommand.CMD_LAND, cid
        pub[v].publish(m)


class Checks:
    def __init__(self):
        self.ok, self.evidence = {}, {}

    def __call__(self, group, name, passed, detail):
        self.ok.setdefault(group, []).append(bool(passed))
        self.evidence.setdefault(group, {})[name] = {"ok": bool(passed), **detail}
        print(f"CHECK {group} {name} {'OK' if passed else 'FAIL'} {json.dumps(detail)}", flush=True)
        return bool(passed)

    def summary(self, groups):
        rc = 0
        for g in groups:
            good = bool(self.ok.get(g)) and all(self.ok[g])
            print(f"{g}_{'OK' if good else 'FAIL'}", flush=True)
            rc |= not good
        return rc


def loop_error(plan, v, samples):
    path = pt.Polyline(pt.loop_points(plan.vehicles[v]), True).samples()
    return [min(math.dist(r[3:6], q) for q in path) for r in samples]


def separation(d, since, until=math.inf):
    """Smallest distance between time-aligned (<= 0.15 s) estimator positions of two airborne vehicles."""
    best = {}
    tr = {v: [r for r in d.track(v, since, until) if r[5] > AIRBORNE_Z_M] for v in VEHICLES}
    for i, a in enumerate(VEHICLES):
        for b in VEHICLES[i + 1:]:
            j, n, low = 0, 0, math.inf
            for r in tr[a]:
                while j + 1 < len(tr[b]) and abs(tr[b][j + 1][0] - r[0]) <= abs(tr[b][j][0] - r[0]):
                    j += 1
                if tr[b] and abs(tr[b][j][0] - r[0]) <= 0.15:
                    n, low = n + 1, min(low, math.dist(r[3:6], tr[b][j][3:6]))
            best[f"{a}-{b}"] = (round(low, 2) if n else None, n)
    return best


def inside_fence(fence, r):
    return math.hypot(r[3], r[4]) <= fence.r_bound_m and pt.rules.point_in_polygon(r[3], r[4], fence.district_polygon)


# ---------------------------------------------------------------------------------------------------------------------------------------
def ac2(d, c, plan):
    d.label = "takeoff"
    mission = lambda v: bool(d.phases[v]) and d.phases[v][-1][1] == DroneStatus.PHASE_MISSION
    all_mission = d.wait(lambda: all(mission(v) for v in VEHICLES), 300)
    if not c("AC2", "all_vehicles_reach_mission_phase", all_mission,
             {"agent_state": d.agent_state, "phase": {v: d.phases[v][-1][1] if d.phases[v] else None for v in VEHICLES}}):
        return False
    for v in VEHICLES:
        done = {m.command: (t, m) for t, vv, m in d.acks if vv == v and m.stage == VehicleCommandAck.STAGE_COMPLETED}
        taken = [t for t, vv, m in d.acks if vv == v and m.command == VehicleCommand.CMD_TAKEOFF
                 and m.stage == VehicleCommandAck.STAGE_RECEIVED]
        ok = VehicleCommand.CMD_ARM in done and VehicleCommand.CMD_TAKEOFF in done and bool(taken)
        gap = taken[0] - done[VehicleCommand.CMD_ARM][0] if ok else None
        c("AC2", f"autonomous_arm_takeoff_{v}", ok and 0.0 <= gap <= ARM_TO_TAKEOFF_S and done[0][1].command_id.startswith(f"agent-{v}-"),
          {"arm_completed_t": ok and round(done[0][0], 2), "arm_to_takeoff_s": gap and round(gap, 3),
           "takeoff_completed_t": ok and round(done[2][0], 2), "takeoff_detail": ok and done[2][1].detail})
    d.label = "settle"
    on_path = lambda v: loop_error(plan, v, d.track(v, d.now() - 1.0))
    settled = d.spin(60.0, lambda: all((e := on_path(v)) and max(e) <= PATH_ERR_M for v in VEHICLES))
    c("AC2", "all_vehicles_joined_their_patrol", settled, {"error_m": {v: round(max(on_path(v) or [math.inf]), 2) for v in VEHICLES}})
    d.label = "patrol"
    t0 = d.now()
    d.spin(PATROL_S)
    t1 = d.now()
    d.window = (t0, t1)
    for v in VEHICLES:
        s = d.track(v, t0, t1)
        z = sorted(r[5] for r in s)
        err = loop_error(plan, v, s)
        gated = [m for t, m in d.gated[v] if t0 <= t <= t1]
        passed = [m for m in gated if list(m.meta.quality_reasons) == ["PASS"]
                  and list(m.meta.provenance) == ["swarm_agent", v, "AUTONOMY", "safety_gate"]]
        phases = sorted({p for t, p, _ in d.phases[v] if t0 <= t <= t1})
        ev = d.evs(v, t0, t1)
        lo, hi = BAND[v]
        detail = {"duration_s": round(t1 - t0, 1), "samples": len(s), "alt_min": z[0], "alt_median": z[len(z) // 2], "alt_max": z[-1],
                  "band": [lo, hi], "path_flown_m": round(d.flown(v, t0, t1), 1), "max_distance_from_planned_loop_m": round(max(err), 2),
                  "x_range": [min(r[3] for r in s), max(r[3] for r in s)], "y_range": [min(r[4] for r in s), max(r[4] for r in s)],
                  "autonomy_setpoints": d.count(d.autonomy[v], t0, t1), "gated_setpoints": len(gated),
                  "gated_PASS_from_autonomy": len(passed), "safety_events": [e[2:] for e in ev][:5], "n_safety_events": len(ev),
                  "phases": phases, "active_sources": d.srcs(v, t0, t1), "flags": list(d.status[v].health_flags)}
        c("AC2", f"patrol_{v}",
          t1 - t0 >= 60.0 and len(s) > 200 and lo - BAND_TOL_M <= z[0] and z[-1] <= hi + BAND_TOL_M
          and abs(z[len(z) // 2] - NOMINAL[v]) <= NOMINAL_TOL_M and detail["path_flown_m"] >= MIN_PATH_FLOWN_M
          and max(err) <= PATH_ERR_M and len(gated) > 500 and len(passed) == len(gated) and not ev
          and phases == [DroneStatus.PHASE_MISSION] and detail["active_sources"] == ["AUTONOMY"]
          and "fallback_active" not in detail["flags"] and "offboard_stream_on" in detail["flags"], detail)
    graph = {v: {"cmd/autonomy": d.publishers(f"/{v}/cmd/autonomy"), "cmd/setpoint_gated": d.publishers(f"/{v}/cmd/setpoint_gated"),
                 "fmu/in/trajectory_setpoint": d.publishers(f"/{v}/fmu/in/trajectory_setpoint"),
                 "fmu/in/vehicle_command": d.publishers(f"/{v}/fmu/in/vehicle_command")} for v in VEHICLES}
    c("AC2", "single_setpoint_chain_only_adapter_talks_to_px4",
      all(g == {"cmd/autonomy": ["swarm_agent"], "cmd/setpoint_gated": ["safety_gate"],
                "fmu/in/trajectory_setpoint": ["px4_adapter"], "fmu/in/vehicle_command": ["px4_adapter"]} for g in graph.values()), graph)
    return True


def whole_run_limits(d, c, fence, until):
    air = [r for r in d.trace if r[5] > AIRBORNE_Z_M and r[0] <= until]
    hard = [e for e in d.events if e[0] <= until and e[2] in ("REQ-SAF-3", "REQ-SAF-5")]
    out = [r for r in air if not inside_fence(fence, r)]
    c("AC2", "no_ceiling_or_geofence_violation_takeoff_through_patrol",
      air and max(r[5] for r in air) <= CEILING_M and not out and not hard,
      {"max_alt_m": max(r[5] for r in air), "samples": len(air), "outside_fence_samples": len(out),
       "max_abs_x_m": max(abs(r[3]) for r in air), "max_abs_y_m": max(abs(r[4]) for r in air), "ceiling_fence_events": hard[:3]})
    sep = separation(d, 0.0, until)
    c("AC2", "airborne_separation_at_least_8m_takeoff_through_patrol",
      all(m is not None and m >= MIN_SEP_M and n > 100 for m, n in sep.values()), {"min_m_and_samples": sep})
    bad = [e for e in d.events if e[0] <= until and e[3] in (SafetyEvent.ACTION_REJECT, SafetyEvent.ACTION_HOLD_FAILED)
           and any(ph for t, ph, _ in d.phases[e[1]] if abs(t - e[0]) < 0.2 and ph == DroneStatus.PHASE_MISSION)]
    c("AC2", "no_gate_reject_in_mission_phase", not bad, {"events": bad[:5]})


def ac3(d, c, plan):
    d.label = "manual_toggle"
    scouts0 = {v: d.pos(v) for v in (SCOUT_E, SCOUT_W)}
    a = d.ask(OperatorRequest.TYPE_TOGGLE_MODE)
    t_toggle = d.now()
    d.spin(6.0)
    t = t_toggle + 0.5
    idle_pos = d.track(LEADER, d.now() - 3.0)
    c("AC3", "toggle_pauses_leader_autonomy_and_leader_holds",
      a.accepted and "requested=MANUAL_LEADER" in a.reason and d.count(d.autonomy[LEADER], t) == 0
      and d.agent_state[LEADER] == "PATROL MANUAL_PAUSED" and d.srcs(LEADER, t) == ["HOLD"] and d.span(LEADER, d.now() - 3.0) <= STILL_SPAN_M,
      {"ack": a.reason, "autonomy_setpoints_after_toggle": d.count(d.autonomy[LEADER], t), "agent_state": d.agent_state[LEADER],
       "sources": d.srcs(LEADER, t), "span_last_3s_m": round(d.span(LEADER, d.now() - 3.0), 3), "samples": len(idle_pos)})

    # manual: forward along the (unchanged) heading
    d.label = "manual_forward"
    p0, t0 = d.pos(LEADER), d.now()
    q = d.status[LEADER].pose.orientation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    d.stream(9.0, fwd=2.5)
    t1, p1 = d.now(), d.pos(LEADER)
    along = (p1[0] - p0[0]) * math.cos(yaw) + (p1[1] - p0[1]) * math.sin(yaw)
    cross = -(p1[0] - p0[0]) * math.sin(yaw) + (p1[1] - p0[1]) * math.cos(yaw)
    gated = [m for ts, m in d.gated[LEADER] if t0 + 1.0 <= ts <= t1]
    manual = [m for m in gated if "MANUAL_LEADER" in m.meta.provenance and m.meta.provenance[-1] == "safety_gate"]
    off_loop = max(loop_error(plan, LEADER, d.track(LEADER, t1 - 0.5)))
    c("AC3", "leader_follows_manual_velocity",
      along >= 12.0 and abs(cross) <= max(2.5, 0.2 * along) and gated and len(manual) >= 0.9 * len(gated)
      and d.srcs(LEADER, t0 + 1.0, t1) == ["MANUAL_LEADER"] and d.count(d.autonomy[LEADER], t0, t1) == 0 and off_loop > PATH_ERR_M,
      {"from": p0, "to": p1, "along_heading_m": round(along, 2), "cross_m": round(cross, 2),
       "gated_from_manual": f"{len(manual)}/{len(gated)}", "sources": d.srcs(LEADER, t0 + 1.0, t1),
       "distance_from_patrol_loop_m": round(off_loop, 2)})

    # manual: the mission-phase band applies to the operator too
    d.label = "manual_climb"
    t0 = d.now()
    d.stream(9.0, climb=1.5)
    d.spin(1.0)
    ev = d.evs(LEADER, t0, rule="REQ-SAF-1", action=SafetyEvent.ACTION_CLAMP)
    zmax = max(r[5] for r in d.track(LEADER, t0))
    zsp = max(m.position.z for ts, m in d.gated[LEADER] if ts >= t0)
    c("AC3", "manual_climb_clamped_to_leader_band_in_mission_phase",
      ev and zsp <= 40.0 + 1e-6 and 38.0 <= zmax <= 40.6,
      {"max_alt_m": zmax, "max_gated_z_m": round(zsp, 3), "clamp_events": len(ev), "event": ev[:1]})
    d.label = "manual_released"
    d.spin(6.0)
    c("AC3", "release_leaves_leader_holding_not_patrolling",
      d.count(d.autonomy[LEADER], t0) == 0 and d.span(LEADER, d.now() - 3.0) <= STILL_SPAN_M and d.srcs(LEADER, d.now() - 3.0) == ["HOLD"],
      {"span_last_3s_m": round(d.span(LEADER, d.now() - 3.0), 3), "sources": d.srcs(LEADER, d.now() - 3.0)})
    t_manual_end = d.now()
    for v in (SCOUT_E, SCOUT_W):
        err = loop_error(plan, v, d.track(v, t_toggle, t_manual_end))
        ev = d.evs(v, t_toggle, t_manual_end)
        detail = {"duration_s": round(t_manual_end - t_toggle, 1), "path_flown_m": round(d.flown(v, t_toggle, t_manual_end), 1),
                  "max_distance_from_planned_loop_m": round(max(err), 2), "sources": d.srcs(v, t_toggle, t_manual_end),
                  "agent_state": d.agent_state[v], "n_safety_events": len(ev), "start": scouts0[v], "end": d.pos(v),
                  "autonomy_setpoints": d.count(d.autonomy[v], t_toggle, t_manual_end)}
        c("AC3", f"scout_keeps_patrolling_{v}", detail["path_flown_m"] >= 50.0 and max(err) <= PATH_ERR_M
          and detail["sources"] == ["AUTONOMY"] and detail["agent_state"] == "PATROL" and not ev, detail)

    d.label = "resume"
    a = d.ask(OperatorRequest.TYPE_TOGGLE_MODE)
    t_back, away = d.now(), d.pos(LEADER)
    back = d.spin(60.0, lambda: max(loop_error(plan, LEADER, d.track(LEADER, d.now() - 1.0)) or [math.inf]) <= PATH_ERR_M
                  and abs(d.pos(LEADER)[2] - 35.0) <= NOMINAL_TOL_M and d.now() > t_back + 2.0)
    t_join = d.now()
    d.label = "resumed_patrol"
    d.spin(25.0)
    err = loop_error(plan, LEADER, d.track(LEADER, t_join))
    z = [r[5] for r in d.track(LEADER, t_join)]
    ev = d.evs(LEADER, t_back + 0.5)
    c("AC3", "toggle_back_resumes_leader_patrol",
      a.accepted and "requested=AUTONOMY" in a.reason and back and max(err) <= PATH_ERR_M and d.flown(LEADER, t_join) >= 40.0
      and all(abs(h - 35.0) <= NOMINAL_TOL_M for h in z) and d.srcs(LEADER, t_back + 0.5) == ["AUTONOMY"] and not ev,
      {"ack": a.reason, "from": away, "rejoined_after_s": round(t_join - t_back, 1), "resumed_path_flown_m": round(d.flown(LEADER, t_join), 1),
       "max_distance_from_loop_after_rejoin_m": round(max(err), 2), "alt_range": [min(z), max(z)],
       "sources": d.srcs(LEADER, t_back + 0.5), "safety_events": [e[2:] for e in ev][:3]})
    sep = separation(d, t_toggle)
    c("AC3", "separation_kept_through_manual_and_resume", all(m is not None and m >= MIN_SEP_M for m, _ in sep.values()),
      {"min_m_and_samples": sep})


def kill(process, v):
    r = subprocess.run(["pkill", "-9", "-f", f"lib/{process} .*__ns:=/{v}( |$)"], capture_output=True)
    return r.returncode == 0


def speed(d, v, window=1.0):
    t = d.track(v, d.now() - window)
    return d.flown(v, d.now() - window) / (t[-1][0] - t[0][0]) if len(t) > 2 else 0.0


def made_safe(d, c, name, v, t0, p0, reason, extra):
    """Adapter make-safe path -> stream stopped, PX4 out of Offboard into Hold (auto loiter), position held, latched and reported.
    `reason`: gated_setpoint_stale = the adapter's own watchdog; fallback_request = the gate asked after a HOLD it could not support."""
    d.spin(12.0)
    radius = max(math.dist(r[3:6], p0) for r in d.track(v, t0))
    flags = list(d.status[v].health_flags)
    acks = [m.detail for t, vv, m in d.acks if vv == v and t >= t0 and m.command == VehicleCommand.CMD_HOLD
            and m.stage == VehicleCommandAck.STAGE_FAILED]
    last_sp = max((t for t in d.px4_sp[v]), default=None)
    nav = [r[8] for r in d.track(v, t0 + 3.0)]
    span = d.span(v, d.now() - 4.0)
    detail = {"last_px4_setpoint_after_fault_s": last_sp and round(last_sp - t0, 3), "fallback_acks": acks,
              "nav_states_from_t+3s": sorted(set(nav)), "nav_state_hold": int(VehicleStatus.NAVIGATION_STATE_AUTO_LOITER),
              "px4_failsafe": bool(d.vstat[v].failsafe), "armed": d.vstat[v].arming_state == VehicleStatus.ARMING_STATE_ARMED,
              "span_last_4s_m": round(span, 3), "pos_at_fault": p0, "max_radius_from_fault_pos_m": round(radius, 2), "pos": d.pos(v),
              "flags": flags, **extra}
    c("AC4", name, last_sp and last_sp - t0 <= 1.5 and len(acks) == 1 and f"reason={reason}" in acks[0] and radius <= MAX_RADIUS_M and nav
      and set(nav) == {int(VehicleStatus.NAVIGATION_STATE_AUTO_LOITER)} and detail["armed"] and span <= STILL_SPAN_M
      and "fallback_active" in flags and "offboard_stream_on" not in flags, detail)


def ac4(d, c, plan):
    # (a) the leader's autonomy stream dies: first layer is the gate's input timeout
    d.label = "kill_leader_agent"
    t0 = d.now()
    killed = kill("swarm_agent/agent", LEADER)
    d.spin(12.0)
    ev = d.evs(LEADER, t0, rule="REQ-SAF-10", action=SafetyEvent.ACTION_HOLD)
    flags = list(d.status[LEADER].health_flags)
    span = d.span(LEADER, d.now() - 4.0)
    last_auto = max(t for t, _ in d.autonomy[LEADER])
    c("AC4", "leader_agent_killed_gate_holds",
      killed and last_auto - t0 <= 0.5 and d.srcs(LEADER, t0 + 1.0) == ["HOLD"] and ev and span <= STILL_SPAN_M
      and d.vstat[LEADER].nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD and "gated_follow" in flags
      and "fallback_active" not in flags and d.phases[LEADER][-1][1] == DroneStatus.PHASE_MISSION and d.phases[LEADER][-1][0] > d.now() - 1.0,
      {"killed": killed, "last_autonomy_setpoint_after_kill_s": round(last_auto - t0, 3), "sources": d.srcs(LEADER, t0 + 1.0),
       "gate_hold_events": len(ev), "event": ev[:1], "span_last_4s_m": round(span, 3), "nav_state": int(d.vstat[LEADER].nav_state),
       "phase_still_reported": d.phases[LEADER][-1][1], "flags": flags})
    # (b) then the leader's gate dies (vehicle holding after (a)): the adapter watchdog is the floor
    d.label = "kill_leader_gate"
    t0, p0 = d.now(), d.pos(LEADER)
    killed = kill("swarm_safety/safety_gate", LEADER)
    made_safe(d, c, "leader_gate_killed_watchdog_px4_hold", LEADER, t0, p0, "gated_setpoint_stale", {"killed": killed})
    # (c) the new dependency of this launch: a scout loses its phase_relay (the gate's pose feed) in mid-patrol
    d.label = "kill_scout_relay"
    moving = speed(d, SCOUT_E)
    before = d.srcs(SCOUT_E, d.now() - 2.0)
    t0, p0 = d.now(), d.pos(SCOUT_E)
    killed = kill("swarm_agent/phase_relay", SCOUT_E)
    made_safe(d, c, "scout_relay_killed_mid_patrol_px4_hold", SCOUT_E, t0, p0, "fallback_request",
              {"killed": killed, "speed_at_fault_mps": round(moving, 2), "sources_before_fault": before})
    c("AC4", "scout_was_flying_autonomously_at_fault", moving >= 1.0 and before == ["AUTONOMY"],
      {"speed_mps": round(moving, 2), "sources": before})
    ev = d.evs(SCOUT_E, t0, action=SafetyEvent.ACTION_HOLD_FAILED)
    c("AC4", "scout_gate_reports_failed_hold", killed and ev and any(v for t, v in d.fallback[SCOUT_E] if t >= t0), {"event": ev[:1]})
    err = loop_error(plan, SCOUT_W, d.track(SCOUT_W, d.window[0]))
    t_a = d.track(LEADER, 0)[-1][0] - 30.0
    c("AC4", "other_scout_keeps_patrolling", d.flown(SCOUT_W, t_a) >= 50.0 and d.srcs(SCOUT_W, t_a) == ["AUTONOMY"]
      and max(loop_error(plan, SCOUT_W, d.track(SCOUT_W, t_a))) <= PATH_ERR_M and not d.evs(SCOUT_W, t_a),
      {"path_flown_last_30s_m": round(d.flown(SCOUT_W, t_a), 1), "max_error_since_ac2_m": round(max(err), 2)})


def landing(d, c):
    d.label = "land"
    t0 = d.now()
    d.land(d.agent_cmd, SCOUT_W, "wp-p1-land-agent")
    for v in (LEADER, SCOUT_E):                      # their chain is broken by AC4: land them directly through the adapter
        d.land(d.adapter_cmd, v, f"wp-p1-land-{v}")
    landed = lambda v: [m for t, vv, m in d.acks if vv == v and t >= t0 and m.command == VehicleCommand.CMD_LAND
                        and m.stage == VehicleCommandAck.STAGE_COMPLETED]
    d.wait(lambda: all(landed(v) for v in VEHICLES) and d.agent_state[SCOUT_W] == "LANDED", 250)
    for v in VEHICLES:
        c("LAND", f"land_{v}", landed(v) and d.pos(v)[2] < 1.5,
          {"detail": [m.detail for m in landed(v)], "command_id": [m.command_id for m in landed(v)], "pos": d.pos(v)})
    c("LAND", "agent_land_path", d.agent_state[SCOUT_W] == "LANDED" and landed(SCOUT_W)
      and landed(SCOUT_W)[0].command_id.startswith(f"agent-{SCOUT_W}-") and d.phases[SCOUT_W][-1][1] == DroneStatus.PHASE_LANDING,
      {"agent_state": d.agent_state[SCOUT_W]})


def main():
    out = sys.argv[1]
    plan = pt.load_plan(f"{REPO}/src/swarm_agent/config/p0_patrol.yaml")
    fence = pt.load_fence(f"{REPO}/src/swarm_world/config/boundary.yaml")
    rclpy.init(args=["--ros-args", "-p", "use_sim_time:=true"])
    d, c, rc, demo = Driver(), Checks(), 1, None
    try:
        with open(f"{out}/p0_demo_launch.log", "w") as log:
            demo = subprocess.Popen(["ros2", "launch", "swarm_agent", "p0_demo.launch.py"], stdout=log, stderr=subprocess.STDOUT)
            if ac2(d, c, plan):
                whole_run_limits(d, c, fence, d.window[1])
                ac3(d, c, plan)
                ac4(d, c, plan)
                landing(d, c)
            rc = c.summary(["AC2", "AC3", "AC4", "LAND"])
    finally:
        with open(f"{out}/wp_p1_trace.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow("sim_t vehicle step x_enu y_enu z_enu phase active_source px4_nav_state".split())
            w.writerows(d.trace)
        with open(f"{out}/wp_p1_safety_events.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow("sim_t vehicle rule_id action detail".split())
            w.writerows(d.events)
        with open(f"{out}/wp_p1_evidence.json", "w") as f:
            json.dump(c.evidence, f, indent=1)
        if demo and demo.poll() is None:
            demo.terminate()
        d.destroy_node()
        rclpy.try_shutdown()
    sys.exit(rc)


if __name__ == "__main__":
    main()
