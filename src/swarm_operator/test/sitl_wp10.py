#!/usr/bin/env python3
"""WP-10 SITL driver (run inside the sim container; not picked up by unittest discovery).

  probe  <outdir>   Leader on the ground, default chain (REQ-SAF-7 enforced): shows why the P0 demo needs the relaxation, and that the
                    gate refuses a velocity-type setpoint on the manual source.
  flight <outdir>   AC2 / AC3: operator input only through /operator/request; the leader flies under manual control through
                    arbiter -> safety_gate -> adapter, a scout hovers untouched, the envelope and the deadman hold.
The driver is the operator (and, as test harness, sends arm / takeoff / land). Positions come from adapter status (PX4 estimator);
no simulator truth (REQ-TRUTH-1). Thresholds are [ENG]; durations are sim seconds, request pacing is wall clock like a real operator
device. Simulation results are not real-world flight validation.
"""
import csv
import json
import math
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from swarm_interfaces.msg import DroneStatus, OperatorAck, OperatorRequest, SafetyEvent, Setpoint, VehicleCommand, VehicleCommandAck

from swarm_operator.shaping import yaw_from_quat

LEADER, SCOUT = "uav_1", "uav_2"
LEADER_ALT, SCOUT_ALT = 35.0, 15.0
SEND_PERIOD_WALL_S = 0.05
RELEASE_PAUSE_WALL_S = 0.8
HOLD_BY_S = 0.8               # last request -> arbiter reports HOLD (0.5 s timeout + 20 Hz tick + transport)
STOP_DIST_M = 7.0             # travel after the deadman release at 2.5 m/s
STILL_SPAN_M = 0.7            # position span over STILL_WINDOW_S that counts as stopped
STILL_WINDOW_S = 3.0
SCOUT_SPAN_M = 1.5
CEILING_M, CEILING_TOL_M = 50.0, 0.5
FENCE_X_M, INSET_M, FENCE_TOL_M = 80.0, 2.0, 0.5      # east edge of boundary.yaml's district polygon and the gate's inset
R = OperatorRequest


class Driver(Node):
    def __init__(self):
        super().__init__("wp10_operator_driver")
        self.status, self.active, self.label = {}, {}, "init"
        self.trace, self.sources, self.events, self.acks, self.cmd_acks = [], [], [], {}, []
        self.manual, self.gated, self.scout_manual = [], [], []
        self.seq = 0
        self.req = self.create_publisher(R, "/operator/request", 10)
        self.create_subscription(OperatorAck, "/operator/ack", lambda a: self.acks.__setitem__(a.seq, a), 200)
        self.cmd, self.auto = {}, {}
        for v in (LEADER, SCOUT):
            ns = f"/{v}"
            self.cmd[v] = self.create_publisher(VehicleCommand, f"{ns}/adapter/command", 10)
            self.auto[v] = self.create_publisher(Setpoint, f"{ns}/cmd/autonomy", 10)
            self.create_subscription(DroneStatus, f"{ns}/status", lambda m, v=v: self._status(v, m), 50)
            self.create_subscription(String, f"{ns}/cmd/active_source", lambda m, v=v: self._source(v, m), 100)
            self.create_subscription(VehicleCommandAck, f"{ns}/adapter/ack", lambda m: self.cmd_acks.append(m), 50)
            self.create_subscription(SafetyEvent, f"{ns}/safety/events",
                                     lambda m, v=v: self.events.append((self.now(), v, m.rule_id, int(m.action), m.detail)), 200)
        self.raw = self.create_publisher(Setpoint, f"/{LEADER}/cmd/manual_leader", 10)   # used only for the bypass probes
        self.create_subscription(Setpoint, f"/{LEADER}/cmd/manual_leader", lambda m: self.manual.append((self.now(), m)), 200)
        self.create_subscription(Setpoint, f"/{LEADER}/cmd/setpoint_gated", lambda m: self.gated.append((self.now(), m)), 200)
        for t in ("cmd/manual_leader", "cmd/manual_velocity"):
            self.create_subscription(Setpoint, f"/{SCOUT}/{t}", self.scout_manual.append, 10)
        self.create_subscription(String, f"/{SCOUT}/cmd/mode", self.scout_manual.append, 10)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _status(self, v, m):
        self.status[v] = m
        if "no_position_estimate" not in m.health_flags:
            p, q = m.pose.position, m.pose.orientation
            self.trace.append((round(self.now(), 3), v, self.label, round(p.x, 3), round(p.y, 3), round(p.z, 3),
                               round(yaw_from_quat(q.x, q.y, q.z, q.w), 4), self.active.get(v, "")))

    def _source(self, v, m):
        self.active[v] = m.data
        self.sources.append((self.now(), v, m.data))

    # ---- helpers ------------------------------------------------------------------------------------------------------------------
    def wait(self, pred, timeout_wall):
        end = time.monotonic() + timeout_wall
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)
            if pred():
                return True
        return False

    def spin(self, sim_s):
        end = self.now() + sim_s
        if not self.wait(lambda: self.now() >= end, sim_s * 5 + 20):
            raise RuntimeError("sim clock stalled")

    def pose(self, v=LEADER):
        s = self.status[v]
        p, q = s.pose.position, s.pose.orientation
        return p.x, p.y, p.z, yaw_from_quat(q.x, q.y, q.z, q.w)

    def request(self, kind, vel=(0.0, 0.0, 0.0, 0.0)):
        self.seq += 1
        m = R(seq=self.seq, type=kind)
        m.velocity.x, m.velocity.y, m.climb_rate, m.yaw_rate = (float(c) for c in vel)
        self.req.publish(m)
        return self.seq

    def ask(self, kind, vel=(0.0, 0.0, 0.0, 0.0)):
        """Send one request and return its ack."""
        s = self.request(kind, vel)
        if not self.wait(lambda: s in self.acks, 5):
            raise RuntimeError(f"no ack for request seq={s}")
        a = self.acks[s]
        print(f"ACK seq={s} type={kind} accepted={a.accepted} reason={a.reason}", flush=True)
        return a

    def stream(self, sim_s, vel, until=None):
        """Hold the deadman: velocity requests at 20 Hz wall. Returns (sim time of the last request, [seq])."""
        end, seqs, last = self.now() + sim_s, [], self.now()
        next_send, wall_end = 0.0, time.monotonic() + sim_s * 5 + 20
        while self.now() < end and time.monotonic() < wall_end and not (until and until()):
            if time.monotonic() >= next_send:
                next_send = time.monotonic() + SEND_PERIOD_WALL_S
                seqs.append(self.request(R.TYPE_MANUAL_VELOCITY, vel() if callable(vel) else vel))
                last = self.now()
            rclpy.spin_once(self, timeout_sec=0.005)
        return last, seqs

    def release(self, sim_s=5.0):
        t0 = time.monotonic()
        self.spin(sim_s)
        self.wait(lambda: time.monotonic() - t0 >= RELEASE_PAUSE_WALL_S, 5)

    def accepted(self, seqs):
        self.wait(lambda: all(s in self.acks for s in seqs[-3:]), 3)
        got = [self.acks[s] for s in seqs if s in self.acks]
        return sum(a.accepted for a in got), len(got), sorted({a.reason for a in got if not a.accepted})

    def track(self, since, v=LEADER):
        return [r for r in self.trace if r[1] == v and r[0] >= since]

    def span(self, window=STILL_WINDOW_S, v=LEADER):
        t = self.track(self.now() - window, v)
        return math.dist((min(r[3] for r in t), min(r[4] for r in t), min(r[5] for r in t)),
                         (max(r[3] for r in t), max(r[4] for r in t), max(r[5] for r in t))) if len(t) > 5 else math.inf

    def events_since(self, t, rule, action, v=LEADER):
        return [e for e in self.events if e[0] >= t and e[1] == v and e[2] == rule and e[3] == action]

    def flags(self, v):
        return list(self.status[v].health_flags)

    def command(self, v, cmd, cid, timeout, alt=0.0):
        m = VehicleCommand()
        now = self.get_clock().now().to_msg()
        m.meta.schema_version, m.meta.vehicle_id, m.meta.frame_id = 1, "wp10_sitl", "map"
        m.meta.measurement_time = m.meta.publication_time = now
        m.vehicle_id, m.command, m.command_id, m.altitude_m = v, cmd, cid, alt
        self.cmd[v].publish(m)
        final = (VehicleCommandAck.STAGE_COMPLETED, VehicleCommandAck.STAGE_FAILED, VehicleCommandAck.STAGE_REJECTED)
        got = lambda: [a for a in self.cmd_acks if a.command_id == cid and a.stage in final]
        self.wait(lambda: bool(got()), timeout)
        return (got()[-1].stage == VehicleCommandAck.STAGE_COMPLETED, got()[-1].detail) if got() else (False, "no_final_ack")

    def ready(self, vehicles):
        def ok():
            if self.now() <= 0.0 or self.req.get_subscription_count() < 1:
                return False
            for v in vehicles:
                s = self.status.get(v)
                subs = [i.node_name for i in self.get_subscriptions_info_by_topic(f"/{v}/adapter/ack")]
                if s is None or "no_position_estimate" in s.health_flags or v not in self.active or "safety_gate" not in subs \
                        or self.cmd[v].get_subscription_count() < 1:
                    return False
            return self.raw.get_subscription_count() >= 1
        good = self.wait(ok, 150)
        self.wait(lambda: False, 3.0)
        return good


class Checks:
    def __init__(self):
        self.ok = {}

    def __call__(self, group, name, passed, detail):
        self.ok.setdefault(group, []).append(bool(passed))
        print(f"CHECK {group} {name} {'OK' if passed else 'FAIL'} {json.dumps(detail)}", flush=True)

    def summary(self, groups):
        rc = 0
        for g in groups:
            good = bool(self.ok.get(g)) and all(self.ok[g])
            print(f"{g}_{'OK' if good else 'FAIL'}", flush=True)
            rc |= not good
        return rc


def probe(d, c):
    z0 = d.pose()
    d.label = "probe_velocity_type"
    c("PROBE", "toggle_to_manual", d.ask(R.TYPE_TOGGLE_MODE).accepted, {})
    d.spin(1.0)
    t = d.now()
    end = t + 2.0
    while d.now() < end:            # a velocity-type setpoint placed directly on the manual source
        m = Setpoint()
        now = d.get_clock().now().to_msg()
        m.meta.vehicle_id, m.meta.frame_id, m.meta.measurement_time = "wp10_probe", "map", now
        m.type = Setpoint.TYPE_VELOCITY
        m.velocity.x = 1.0
        d.raw.publish(m)
        d.wait(lambda: False, 0.05)
    ev = [e for e in d.events if e[0] >= t and "unsupported setpoint type" in e[4]]
    c("PROBE", "gate_rejects_velocity_type", ev, {"event": ev[:1]})
    d.spin(2.0)
    d.label = "probe_req_saf_7"
    t = d.now()
    d.stream(3.0, (2.0, 0.0, 0.0, 0.0))
    ev = d.events_since(t, "REQ-SAF-7", SafetyEvent.ACTION_REJECT)
    c("PROBE", "default_chain_rejects_leader_horizontal_motion", ev, {"event": ev[:1]})
    c("PROBE", "leader_did_not_move", math.dist(d.pose()[:3], z0[:3]) < 1.0, {"moved_m": round(math.dist(d.pose()[:3], z0[:3]), 3)})
    d.release(1.0)
    c("PROBE", "toggle_back", d.ask(R.TYPE_TOGGLE_MODE).accepted, {})
    return c.summary(["PROBE"])


def move(d, c, name, secs, vel, direction_offset, min_dist):
    """Stream one manual command from rest; check the displacement follows heading + direction_offset."""
    d.label = name
    x0, y0, z0, yaw0 = d.pose()
    t = d.now()
    _, seqs = d.stream(secs, vel)
    n_ok, n, why = d.accepted(seqs)
    x1, y1, z1, _ = d.pose()
    want = yaw0 + direction_offset
    along = (x1 - x0) * math.cos(want) + (y1 - y0) * math.sin(want)
    cross = -(x1 - x0) * math.sin(want) + (y1 - y0) * math.cos(want)
    srcs = {s for ts, v, s in d.sources if ts >= t + 1.0 and v == LEADER}
    gated = [m for ts, m in d.gated if ts >= t + 1.0]
    manual_gated = [m for m in gated if "MANUAL_LEADER" in m.meta.provenance and "velocity_shaper" in m.meta.provenance
                    and m.meta.provenance[-1] == "safety_gate"]
    detail = {"from": [round(x0, 2), round(y0, 2), round(z0, 2)], "to": [round(x1, 2), round(y1, 2), round(z1, 2)],
              "heading_deg": round(math.degrees(yaw0), 1), "commanded_direction_deg": round(math.degrees(want), 1),
              "along_m": round(along, 2), "cross_m": round(cross, 2), "requests_accepted": f"{n_ok}/{n}", "reject_reasons": why,
              "active_sources": sorted(srcs), "gated_from_manual": f"{len(manual_gated)}/{len(gated)}", "flags": d.flags(LEADER)}
    c("AC2", name, along >= min_dist and abs(cross) <= max(2.0, 0.2 * along) and abs(z1 - z0) <= 1.5 and n and n_ok == n
      and srcs == {"MANUAL_LEADER"} and manual_gated and len(manual_gated) >= 0.9 * len(gated)
      and "gated_follow" in d.flags(LEADER), detail)


def turn_to(d, yaw):
    err = lambda: math.remainder(yaw - d.pose()[3], 2 * math.pi)
    d.stream(15.0, lambda: (0.0, 0.0, 0.0, max(-0.8, min(0.8, 1.5 * err()))), until=lambda: abs(err()) < math.radians(4))
    d.release(3.0)
    return err()


def flight(d, c):
    for v, alt in ((LEADER, LEADER_ALT), (SCOUT, SCOUT_ALT)):
        for k in range(6):
            armed, detail = d.command(v, VehicleCommand.CMD_ARM, f"wp10-{v}-arm-{k}", 20)
            if armed:
                break
            d.spin(5.0)
        up, detail = d.command(v, VehicleCommand.CMD_TAKEOFF, f"wp10-{v}-takeoff", 150, alt) if armed else (False, detail)
        c("AC2", f"takeoff_{v}", up, {"detail": detail})
        if not up:
            return 1
    d.spin(8.0)
    t_air = d.now()
    scout0 = d.pose(SCOUT)

    # ---- AC2 -------------------------------------------------------------------------------------------------------------------
    d.label = "autonomy_idle"
    before = d.pose()
    _, seqs = d.stream(2.0, (2.0, 0.0, 0.0, 0.0))
    n_ok, n, why = d.accepted(seqs)
    moved = math.dist(d.pose()[:3], before[:3])
    c("AC2", "velocity_ignored_in_autonomy", n and n_ok == 0 and moved < 1.0 and d.active[LEADER] == "HOLD",
      {"accepted": n_ok, "of": n, "reasons": why, "moved_m": round(moved, 3)})
    d.release(1.0)
    a = d.ask(R.TYPE_TOGGLE_MODE)
    before = d.pose()
    d.spin(3.0)
    c("AC2", "toggle_manual_acked_and_no_motion_without_deadman",
      a.accepted and "requested=MANUAL_LEADER" in a.reason and math.dist(d.pose()[:3], before[:3]) < 1.0 and d.active[LEADER] == "HOLD",
      {"reason": a.reason, "moved_m": round(math.dist(d.pose()[:3], before[:3]), 3)})
    move(d, c, "manual_forward", 8.0, (2.0, 0.0, 0.0, 0.0), 0.0, 10.0)
    d.release()
    d.label = "manual_turn"
    yaw0 = d.pose()[3]
    err = turn_to(d, yaw0 + math.pi / 2)
    turned = math.degrees(math.remainder(d.pose()[3] - yaw0, 2 * math.pi))
    c("AC2", "manual_yaw_left", abs(turned - 90.0) <= 12.0, {"turned_deg": round(turned, 1)})
    move(d, c, "manual_forward_after_turn", 6.0, (2.0, 0.0, 0.0, 0.0), 0.0, 6.0)
    d.release()
    move(d, c, "manual_strafe_right", 5.0, (0.0, -2.0, 0.0, 0.0), -math.pi / 2, 4.5)
    d.release()

    # ---- AC3: deadman ------------------------------------------------------------------------------------------------------------
    d.label = "deadman_release"
    x0 = d.pose()
    t_last, _ = d.stream(5.0, (0.0, 2.5, 0.0, 0.0))     # left: back across the area just strafed
    at = d.pose()
    d.label = "after_release"
    d.spin(10.0)
    t_hold = next((ts for ts, v, s in d.sources if v == LEADER and ts >= t_last and s == "HOLD"), None)
    srcs = {s for ts, v, s in d.sources if v == LEADER and ts >= t_last + HOLD_BY_S}
    after = d.track(t_last)
    travel = max(math.dist((r[3], r[4]), at[:2]) for r in after)
    late_manual = [ts for ts, _ in d.manual if ts > t_last + 0.3]
    c("AC3", "deadman_release_stops_leader",
      math.dist(at[:2], x0[:2]) >= 5.0 and t_hold is not None and t_hold - t_last <= HOLD_BY_S and srcs == {"HOLD"} and not late_manual
      and travel <= STOP_DIST_M and d.span() <= STILL_SPAN_M,
      {"moved_while_held_m": round(math.dist(at[:2], x0[:2]), 2), "hold_after_last_request_s": None if t_hold is None else round(t_hold - t_last, 3),
       "max_travel_after_release_m": round(travel, 2), "final_span_m": round(d.span(), 3), "sources_after": sorted(srcs),
       "manual_setpoints_after_release": len(late_manual),
       "gate_events": [e[2:] for e in d.events_since(t_last, "REQ-SAF-10", SafetyEvent.ACTION_HOLD)][:1]})
    d.release(1.0)

    d.label = "hold_while_streaming"
    d.stream(3.0, (0.0, -2.0, 0.0, 0.0))
    h = d.ask(R.TYPE_HOLD)
    _, seqs = d.stream(7.0, (0.0, -2.0, 0.0, 0.0))        # sender never lets go
    n_ok, n, why = d.accepted(seqs)
    c("AC3", "operator_hold_stops_and_refuses_held_stream",
      h.accepted and n and n_ok == 0 and d.active[LEADER] == "HOLD" and d.span() <= STILL_SPAN_M,
      {"accepted_after_hold": n_ok, "of": n, "reasons": why, "final_span_m": round(d.span(), 3)})
    d.release(1.0)
    before = d.pose()
    _, seqs = d.stream(4.0, (0.0, 2.0, 0.0, 0.0))
    n_ok, n, why = d.accepted(seqs)
    moved = math.dist(d.pose()[:2], before[:2])
    c("AC3", "fresh_press_after_hold_moves_again", n and n_ok == n and moved >= 3.0, {"moved_m": round(moved, 2), "reasons": why})
    d.release()

    # ---- AC3: limits and envelope -------------------------------------------------------------------------------------------------
    d.label = "over_limit_request"
    before = d.pose()
    a = d.ask(R.TYPE_MANUAL_VELOCITY, (25.0, 0.0, 0.0, 0.0))
    d.spin(2.0)
    c("AC3", "over_limit_velocity_rejected_by_gateway", not a.accepted and math.dist(d.pose()[:3], before[:3]) < 0.7, {"reason": a.reason})
    d.release(1.0)

    d.label = "raw_outside_fence"
    before, t = d.pose(), d.now()
    end = t + 3.0
    while d.now() < end:             # bypass attempt: skip the gateway and shaper, far outside the fence
        m = Setpoint()
        m.meta.vehicle_id, m.meta.frame_id = "wp10_probe", "map"
        m.meta.measurement_time = d.get_clock().now().to_msg()
        m.type, m.yaw = Setpoint.TYPE_POSITION, math.nan
        m.position.x, m.position.y, m.position.z = 200.0, before[1], before[2]
        d.raw.publish(m)
        d.wait(lambda: False, 0.05)
    d.spin(3.0)
    ev = d.events_since(t, "REQ-SAF-5", SafetyEvent.ACTION_REJECT)
    moved = math.dist(d.pose()[:3], before[:3])
    c("AC3", "direct_manual_setpoint_outside_fence_rejected", ev and moved < 1.0, {"moved_m": round(moved, 3), "event": ev[:1]})

    d.label = "ceiling_climb"
    t, z0 = d.now(), d.pose()[2]
    _, seqs = d.stream(22.0, (0.0, 0.0, 1.5, 0.0))
    n_ok, n, why = d.accepted(seqs)
    d.release()
    ev = d.events_since(t, "REQ-SAF-3", SafetyEvent.ACTION_CLAMP)
    zmax = max(r[5] for r in d.track(t))
    asked = max(m.position.z for ts, m in d.manual if ts >= t)
    gated = max(m.position.z for ts, m in d.gated if ts >= t)
    c("AC3", "ceiling_clamped_by_gate",
      ev and asked > CEILING_M + 0.5 and gated <= CEILING_M + 1e-6 and CEILING_M - 2.0 <= zmax <= CEILING_M + CEILING_TOL_M and n_ok == n,
      {"start_alt_m": round(z0, 2), "max_alt_m": round(zmax, 2), "max_manual_setpoint_z_m": round(asked, 2),
       "max_gated_setpoint_z_m": round(gated, 2), "clamp_events": len(ev), "event": ev[:1], "requests_accepted": f"{n_ok}/{n}"})

    d.label = "turn_east"
    turn_to(d, 0.0)
    d.label = "geofence_push"
    t, before = d.now(), d.pose()
    need = (FENCE_X_M - before[0]) / 2.0 + 15.0
    d.stream(need, (3.0, 0.0, 0.0, 0.0))
    still = d.span()
    xmax = max(r[3] for r in d.track(t))
    asked = max(m.position.x for ts, m in d.manual if ts >= t)
    gated = max(m.position.x for ts, m in d.gated if ts >= t)
    ev = d.events_since(t, "REQ-SAF-5", SafetyEvent.ACTION_REJECT)
    c("AC3", "geofence_enforced_by_gate",
      ev and asked > FENCE_X_M - INSET_M and gated <= FENCE_X_M - INSET_M + 1e-6 and xmax <= FENCE_X_M - INSET_M + FENCE_TOL_M
      and xmax - before[0] >= 10.0,
      {"start_x_m": round(before[0], 2), "max_x_m": round(xmax, 2), "fence_x_m": FENCE_X_M, "gate_limit_x_m": FENCE_X_M - INSET_M,
       "max_manual_setpoint_x_m": round(asked, 2), "max_gated_setpoint_x_m": round(gated, 2), "reject_events": len(ev),
       "event": ev[:1], "span_while_still_pushing_m": round(still, 2)})
    d.release()
    c("AC3", "no_adapter_fallback", "fallback_active" not in d.flags(LEADER) and d.status[LEADER].health != DroneStatus.HEALTH_CRITICAL,
      {"flags": d.flags(LEADER)})

    # ---- back to autonomy ---------------------------------------------------------------------------------------------------------
    d.label = "back_to_autonomy"
    a = d.ask(R.TYPE_TOGGLE_MODE)
    v = d.ask(R.TYPE_MANUAL_VELOCITY, (1.0, 0.0, 0.0, 0.0))
    x0 = d.pose()
    t, end = d.now(), d.now() + 8.0
    while d.now() < end:             # a stand-in autonomy source: the arbiter must select it again
        m = Setpoint()
        m.meta.vehicle_id, m.meta.frame_id = "wp10_autonomy_standin", "map"
        m.meta.measurement_time = d.get_clock().now().to_msg()
        m.type, m.yaw = Setpoint.TYPE_POSITION, math.nan
        m.position.x, m.position.y, m.position.z = x0[0] - 8.0, x0[1], x0[2]
        d.auto[LEADER].publish(m)
        d.wait(lambda: False, 0.05)
    went = x0[0] - d.pose()[0]
    srcs = {s for ts, vv, s in d.sources if vv == LEADER and ts >= t + 1.0}
    c("AC2", "toggle_back_to_autonomy_acked_and_autonomy_flies",
      a.accepted and "requested=AUTONOMY" in a.reason and not v.accepted and went >= 4.0 and srcs == {"AUTONOMY"},
      {"reason": a.reason, "velocity_reason": v.reason, "autonomy_moved_m": round(went, 2), "sources": sorted(srcs)})

    # ---- scout --------------------------------------------------------------------------------------------------------------------
    st = d.track(t_air, SCOUT)
    drift = max(math.dist((r[3], r[4], r[5]), scout0[:3]) for r in st)
    srcs = sorted({s for ts, vv, s in d.sources if vv == SCOUT and ts >= t_air})
    pubs = [i.node_name for i in d.get_publishers_info_by_topic(f"/{SCOUT}/cmd/manual_leader")]
    c("AC2", "scout_untouched", len(st) > 100 and drift <= SCOUT_SPAN_M and not d.scout_manual and srcs == ["HOLD"] and not pubs,
      {"start": [round(x, 2) for x in scout0[:3]], "end": [round(x, 2) for x in d.pose(SCOUT)[:3]], "max_drift_m": round(drift, 3),
       "samples": len(st), "operator_messages_to_scout": len(d.scout_manual), "active_sources": srcs, "manual_publishers": pubs})

    d.label = "land"
    for v in (LEADER, SCOUT):
        landed, detail = d.command(v, VehicleCommand.CMD_LAND, f"wp10-{v}-land", 200)
        c("LAND", f"land_{v}", landed, {"detail": detail})
    return c.summary(["AC2", "AC3", "LAND"])


def main():
    mode, out = sys.argv[1:3]
    rclpy.init(args=["--ros-args", "-p", "use_sim_time:=true"])
    d, c, rc = Driver(), Checks(), 1
    try:
        vehicles = (LEADER,) if mode == "probe" else (LEADER, SCOUT)
        if not d.ready(vehicles):
            print("CHECK READY chain FAIL " + json.dumps({"status": sorted(d.status), "active": d.active}), flush=True)
        else:
            rc = (probe if mode == "probe" else flight)(d, c)
    finally:
        with open(f"{out}/wp10_trace_{mode}.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow("sim_t vehicle step x_enu y_enu z_enu yaw_rad active_source".split())
            w.writerows(d.trace)
        with open(f"{out}/wp10_safety_events_{mode}.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow("sim_t vehicle rule_id action detail".split())
            w.writerows(d.events)
        d.destroy_node()
        rclpy.try_shutdown()
    sys.exit(rc)


if __name__ == "__main__":
    main()
