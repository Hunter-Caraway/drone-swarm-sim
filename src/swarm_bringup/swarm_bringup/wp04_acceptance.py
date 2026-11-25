#!/usr/bin/env python3
"""WP-04 in-sim acceptance driver (AC1-AC4). Run inside the sim container: `wp04_acceptance <ac1|ac2|airdisarm|ac3|ac4|land|params>`.

Acts as a stand-in for the future safety_gate: it publishes directed commands to `/uav_N/adapter/command` and position setpoints to
`/uav_N/cmd/setpoint_gated`. It observes via the adapters' `/uav_N/status` (estimator-derived) and PX4 `fmu/out/*` topics. It never reads
Gazebo truth or /sim/*. Prints `ACn_OK ...` / `ACn_FAIL ...` plus an `EVIDENCE {json}` line; exit code 0 only on OK.
Thresholds are [ENG] (not research-established): reach tolerance 1.0 m, arm/takeoff timeouts, settle windows.
"""
import json
import os
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from px4_msgs.msg import FailsafeFlags, VehicleLandDetected, VehicleStatus
from swarm_bringup import manifest as mf
from swarm_interfaces.msg import DroneStatus, Setpoint, VehicleCommand, VehicleCommandAck

TOL_M = 1.0
CMD = {"arm": VehicleCommand.CMD_ARM, "disarm": VehicleCommand.CMD_DISARM, "takeoff": VehicleCommand.CMD_TAKEOFF,
       "land": VehicleCommand.CMD_LAND, "hold": VehicleCommand.CMD_HOLD}
STAGE = {"received": VehicleCommandAck.STAGE_RECEIVED, "rejected": VehicleCommandAck.STAGE_REJECTED, "px4_ack": VehicleCommandAck.STAGE_PX4_ACK,
         "completed": VehicleCommandAck.STAGE_COMPLETED, "failed": VehicleCommandAck.STAGE_FAILED}
MANIFEST = os.environ.get("MANIFEST", "/opt/swarm_repo/config/vehicles.yaml")


class Driver(Node):
    def __init__(self, m):
        super().__init__("wp04_acceptance")
        self.m = m
        q = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST, depth=1)
        self.status, self.vstat, self.fsf, self.acks, self.landd = {}, {}, {}, {}, {}
        self.cmd_pub, self.sp_pub = {}, {}
        for v in m.vehicles:
            n = v.namespace
            self.cmd_pub[v.id] = self.create_publisher(VehicleCommand, f"{n}/adapter/command", 10)
            self.sp_pub[v.id] = self.create_publisher(Setpoint, f"{n}/cmd/setpoint_gated", 10)
            self.acks[v.id] = []
            self.create_subscription(DroneStatus, f"{n}/status", lambda msg, i=v.id: self.status.__setitem__(i, msg), 10)
            self.create_subscription(VehicleStatus, f"{n}/fmu/out/vehicle_status_v1", lambda msg, i=v.id: self.vstat.__setitem__(i, msg), q)
            self.create_subscription(FailsafeFlags, f"{n}/fmu/out/failsafe_flags", lambda msg, i=v.id: self.fsf.__setitem__(i, msg), q)
            self.create_subscription(VehicleLandDetected, f"{n}/fmu/out/vehicle_land_detected", lambda msg, i=v.id: self.landd.__setitem__(i, msg), q)
            self.create_subscription(VehicleCommandAck, f"{n}/adapter/ack", lambda msg, i=v.id: self.acks[i].append(msg), 10)

    def spin(self, secs):
        end = time.time() + secs
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait(self, pred, timeout, step=0.1):
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=step)
            if pred():
                return True
        return False

    def send(self, to_topic_vid, vehicle_id, cmd, cid, **kw):
        m = VehicleCommand()
        m.meta.vehicle_id = "wp04_acceptance"; m.meta.frame_id = "map"
        m.vehicle_id = vehicle_id; m.command = CMD[cmd]; m.command_id = cid
        m.altitude_m = float(kw.get("alt_m", 0.0))
        self.cmd_pub[to_topic_vid].publish(m)

    def ack_stage(self, vid, cid, stage):
        return [a for a in self.acks[vid] if a.command_id == cid and a.stage == STAGE[stage]]

    def detail(self, vid, cid, stage):
        a = self.ack_stage(vid, cid, stage)
        return a[-1].detail if a else None

    def offboard(self, vid):
        return self.vstat[vid].nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD

    def streaming(self, vid):
        return "offboard_stream_on" in self.status[vid].health_flags

    def command(self, vid, cmd, cid, timeout, stage="completed", **kw):
        self.send(vid, vid, cmd, cid, **kw)
        return self.wait(lambda: bool(self.ack_stage(vid, cid, stage)), timeout)

    def observe(self, vid, secs):
        """Sample a vehicle for `secs`: was it ever in Offboard / streaming / not landed / in failsafe, and how far did it climb."""
        z0 = self.status[vid].pose.position.z
        o = {"ever_offboard": False, "ever_streaming": False, "ever_not_landed": False, "ever_failsafe": False, "max_climb_m": 0.0}
        end = time.time() + secs
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            o["ever_offboard"] |= self.offboard(vid); o["ever_streaming"] |= self.streaming(vid)
            o["ever_not_landed"] |= not self.landd[vid].landed; o["ever_failsafe"] |= bool(self.vstat[vid].failsafe)
            o["max_climb_m"] = round(max(o["max_climb_m"], self.status[vid].pose.position.z - z0), 2)
        return o

    def armed(self, vid):
        return vid in self.vstat and self.vstat[vid].arming_state == VehicleStatus.ARMING_STATE_ARMED

    def ready(self, timeout=240):
        ids = [v.id for v in self.m.vehicles]
        # also wait for DDS discovery of our publishers (a command sent before the adapter's subscription matches is silently lost)
        return self.wait(lambda: all(i in self.status and i in self.vstat and i in self.fsf and i in self.landd and "no_position_estimate" not in self.status[i].health_flags
                                     and self.cmd_pub[i].get_subscription_count() > 0 and self.sp_pub[i].get_subscription_count() > 0 for i in ids), timeout)


def verdict(ac, ok, ev):
    print(f"EVIDENCE {json.dumps(ev, default=str)}")
    print(f"{ac}_{'OK' if ok else 'FAIL'}")
    return 0 if ok else 1


def topics_check(d, ids):
    names = [n for n, _ in d.get_topic_names_and_types()]
    bare = [n for n in names if n.startswith("/fmu/")]
    leak = {i: [n for n in names if n.startswith(f"/{i}/") and any(f"/{j}/" in n for j in ids if j != i)] for i in ids}
    per = {i: sum(1 for n in names if n.startswith(f"/{i}/fmu/out/")) for i in ids}
    return bare, leak, per


def ac1(d):
    ids = [v.id for v in d.m.vehicles]; ev = {"vehicles": ids, "checks": []}; ok = True
    if not d.ready():
        return verdict("AC1", False, {"error": "vehicles not ready", "have_status": list(d.status), "have_vstat": list(d.vstat)})
    d.spin(1.0)
    bare, leak, per = topics_check(d, ids)
    ev["bare_fmu_topics"] = bare; ev["cross_namespace_topics"] = leak; ev["fmu_out_topics_per_vehicle"] = per
    ok &= not bare and not any(leak.values()) and all(c > 0 for c in per.values())
    # telemetry isolation: each /uav_N/status carries its own vehicle_id and a pose near its manifest spawn; poses distinct.
    for v in d.m.vehicles:
        s = d.status[v.id]; sx, sy, sz = v.spawn_xyz
        near = abs(s.pose.position.x - sx) < 3.0 and abs(s.pose.position.y - sy) < 3.0
        good = s.meta.vehicle_id == v.id and near
        ev["checks"].append({"telemetry": v.id, "meta_vehicle_id": s.meta.vehicle_id, "pose": [round(s.pose.position.x, 2), round(s.pose.position.y, 2)], "spawn": [sx, sy], "ok": good})
        ok &= good
    for v in d.m.vehicles:
        ok &= not d.armed(v.id)
    # directed arm / disarm, one vehicle at a time; the others must stay disarmed AND receive no ack.
    for k in ids:
        cid = f"ac1-arm-{k}"
        d.send(k, k, "arm", cid)
        done = d.wait(lambda: bool(d.ack_stage(k, cid, "completed")), 30)
        # a bare arm must leave the vehicle armed and grounded (dwell kept below PX4's 10 s preflight auto-disarm)
        seen = d.observe(k, 3.0)
        others_armed = [j for j in ids if j != k and d.armed(j)]
        others_acked = [j for j in ids if j != k and any(a.command_id == cid for a in d.acks[j])]
        c = {"directed_arm": k, "completed": done, "arm_detail": d.detail(k, cid, "completed"), "addressed_armed": d.armed(k),
             "others_armed": others_armed, "others_acked": others_acked, "while_armed": seen}
        ok &= done and d.armed(k) and not others_armed and not others_acked
        ok &= c["arm_detail"] == "armed_on_ground" and not any(seen[x] for x in ("ever_offboard", "ever_streaming", "ever_not_landed", "ever_failsafe"))
        ok &= seen["max_climb_m"] < 0.5
        did = f"ac1-disarm-{k}"
        d.send(k, k, "disarm", did)
        c["disarm_completed"] = d.wait(lambda: bool(d.ack_stage(k, did, "completed")), 15)
        c["disarm_detail"] = d.detail(k, did, "completed")
        c["disarmed"] = not d.armed(k)
        c["after_disarm"] = d.observe(k, 2.0)
        ok &= c["disarm_completed"] and c["disarmed"] and c["disarm_detail"] == "disarmed"
        ok &= not c["after_disarm"]["ever_failsafe"] and not c["after_disarm"]["ever_offboard"]
        ev["checks"].append(c)
        d.spin(1.0)
    # mis-addressed: command for vehicle j delivered on vehicle i's topic must be rejected by i and must not arm j.
    for i, j in zip(ids, ids[1:] + ids[:1]):
        cid = f"ac1-mis-{j}-via-{i}"
        d.send(i, j, "arm", cid)
        rej = d.wait(lambda: bool(d.ack_stage(i, cid, "rejected")), 5)
        d.spin(2.0)
        c = {"misaddressed": f"{j} cmd on {i} topic", "rejected_by_receiver": rej, "any_vehicle_armed": [x for x in ids if d.armed(x)]}
        ok &= rej and not c["any_vehicle_armed"]
        ev["checks"].append(c)
    return verdict("AC1", ok, ev)


def band_mid(m, role):
    lo, hi = m.bands_m_agl[role]
    return (lo + hi) / 2.0


def ac2(d):
    ids = [v.id for v in d.m.vehicles]; ev = {"checks": []}; ok = True
    if not d.ready():
        return verdict("AC2", False, {"error": "not ready"})
    cids = {}
    for v in d.m.vehicles:
        alt = band_mid(d.m, v.initial_role); cids[v.id] = f"ac2-takeoff-{v.id}"
        d.send(v.id, v.id, "takeoff", cids[v.id], alt_m=alt)
    done = d.wait(lambda: all(d.ack_stage(i, cids[i], "completed") for i in ids), 120)
    d.spin(5.0)
    for v in d.m.vehicles:
        lo, hi = d.m.bands_m_agl[v.initial_role]; a = d.status[v.id].alt_agl_m
        good = lo <= a <= hi and bool(d.ack_stage(v.id, cids[v.id], "completed"))
        ev["checks"].append({"vehicle": v.id, "role": v.initial_role, "band": [lo, hi], "alt_agl_m": round(a, 2), "completed_ack": bool(d.ack_stage(v.id, cids[v.id], "completed")), "ok": good})
        ok &= good
    return verdict("AC2", ok and done, ev)


def ac3(d):
    ev = {"checks": [], "tol_m": TOL_M}; ok = True
    if not d.ready():
        return verdict("AC3", False, {"error": "not ready"})
    # open air above the pad: small lateral offsets (all within the WP-03 initial safe column, radius 8 m about (14,-22)); altitude kept.
    offs = {"uav_1": (4.0, 4.0), "uav_2": (-3.0, 5.0), "uav_3": (-2.0, -4.0)}
    tgt = {}
    for v in d.m.vehicles:
        p = d.status[v.id].pose.position; dx, dy = offs[v.id]
        tgt[v.id] = (p.x + dx, p.y + dy, p.z)
        msg = Setpoint(); msg.meta.frame_id = "map"; msg.meta.vehicle_id = "wp04_acceptance"
        msg.type = Setpoint.TYPE_POSITION; msg.yaw = float("nan")
        msg.position.x, msg.position.y, msg.position.z = tgt[v.id]
        d.sp_pub[v.id].publish(msg)
    def reached():
        for v in d.m.vehicles:
            p = d.status[v.id].pose.position; t = tgt[v.id]
            if max(abs(p.x - t[0]), abs(p.y - t[1]), abs(p.z - t[2])) > TOL_M:
                return False
        return True
    done = d.wait(reached, 60)
    d.spin(3.0)
    for v in d.m.vehicles:
        p = d.status[v.id].pose.position; t = tgt[v.id]
        err = max(abs(p.x - t[0]), abs(p.y - t[1]), abs(p.z - t[2]))
        ev["checks"].append({"vehicle": v.id, "setpoint": [round(c, 2) for c in t], "reached": [round(p.x, 2), round(p.y, 2), round(p.z, 2)], "max_err_m": round(err, 2), "ok": err <= TOL_M})
        ok &= err <= TOL_M
    return verdict("AC3", ok and done, ev)


def ac4(d, victim="uav_3", logd="/work/logs"):
    ids = [v.id for v in d.m.vehicles]; ev = {"victim": victim}
    if not d.ready():
        return verdict("AC4", False, {"error": "not ready"})
    d.spin(2.0)
    v = d.m.by_id(victim)
    nav0 = {i: d.vstat[i].nav_state for i in ids}
    ev["nav_state_before"] = nav0; ev["armed_before"] = d.armed(victim)
    pre_ok = nav0[victim] == VehicleStatus.NAVIGATION_STATE_OFFBOARD and d.armed(victim)
    # kill ONLY the victim's adapter (its Offboard heartbeat + setpoint stream stop). PX4 must react natively.
    r = subprocess.run(["pkill", "-9", "-f", f"__ns:={v.namespace}"], capture_output=True)
    ev["pkill_rc"] = r.returncode; t0 = time.time()
    left = d.wait(lambda: d.vstat[victim].nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD, 15)
    ev["offboard_left_after_s"] = round(time.time() - t0, 2) if left else None
    ev["nav_state_after"] = d.vstat[victim].nav_state; ev["failsafe_active"] = bool(d.vstat[victim].failsafe)
    d.spin(1.0)
    ev["offboard_control_signal_lost_flag"] = bool(d.fsf[victim].offboard_control_signal_lost)
    ev["others_still_offboard"] = {i: d.vstat[i].nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD for i in ids if i != victim}
    px4log = os.path.join(logd, f"px4_{v.px4_instance}.log")
    try:
        lines = [l.rstrip() for l in open(px4log, errors="replace") if any(k in l.lower() for k in ("offboard", "failsafe", "nav_state"))]
    except OSError:
        lines = []
    ev["px4_log_lines"] = lines[-15:]
    ok = pre_ok and left and ev["failsafe_active"] and ev["offboard_control_signal_lost_flag"] and all(ev["others_still_offboard"].values())
    ev["note"] = "failsafe action is PX4 native, from the configured params (ADR-7: COM_OBL_RC_ACT=5 Hold; COM_OF_LOSS_T at WP-01 default)"
    return verdict("AC4", bool(ok), ev)


def airdisarm(d):
    """F1: disarm of a flying vehicle is rejected and changes nothing (stream, Offboard, altitude)."""
    ids = [v.id for v in d.m.vehicles]; ev = {"checks": []}; ok = True
    if not d.ready():
        return verdict("AIRDISARM", False, {"error": "not ready"})
    for k in ids:
        cid = f"air-disarm-{k}"; z0 = d.status[k].pose.position.z
        rej = d.command(k, "disarm", cid, 5, stage="rejected")
        seen = d.observe(k, 4.0)
        c = {"vehicle": k, "rejected": rej, "detail": d.detail(k, cid, "rejected"), "alt_before": round(z0, 2),
             "alt_after": round(d.status[k].pose.position.z, 2), "armed": d.armed(k), "offboard": d.offboard(k), "streaming": d.streaming(k),
             "ever_failsafe": seen["ever_failsafe"]}
        c["ok"] = bool(rej and c["detail"] == "airborne_use_land" and c["armed"] and c["offboard"] and c["streaming"]
                       and not c["ever_failsafe"] and abs(c["alt_after"] - c["alt_before"]) <= TOL_M)
        ev["checks"].append(c); ok &= c["ok"]
    return verdict("AIRDISARM", ok, ev)


def land(d, flyers=("uav_1", "uav_2")):
    """Commanded land of the still-flying vehicles (no failsafe), then bare arm -> takeoff -> land on one of them. Run after ac4."""
    ev = {"checks": []}; ok = True
    if not d.wait(lambda: all(i in d.status and i in d.vstat and i in d.landd and d.cmd_pub[i].get_subscription_count() > 0 for i in flyers), 60):
        return verdict("LAND", False, {"error": "not ready"})

    def landing(k, cid):
        pre = d.offboard(k) and d.armed(k)
        d.send(k, k, "land", cid)
        failsafe = [False]

        def done():
            failsafe[0] |= bool(d.vstat[k].failsafe)
            return bool(d.ack_stage(k, cid, "completed"))
        fin = d.wait(done, 100)
        d.spin(1.0)
        c = {"land": k, "flying_before": pre, "completed": fin, "detail": d.detail(k, cid, "completed"), "armed": d.armed(k),
             "streaming": d.streaming(k), "ever_failsafe": failsafe[0]}
        c["ok"] = bool(pre and fin and not c["armed"] and not c["streaming"] and not c["ever_failsafe"])
        ev["checks"].append(c)
        return c["ok"]

    for k in flyers:
        ok &= landing(k, f"land-{k}")
    k = flyers[0]
    armed = d.command(k, "arm", "land-rearm", 30)
    seen = d.observe(k, 2.0)
    c = {"bare_arm_after_land": k, "completed": armed, "while_armed": seen}
    c["ok"] = bool(armed and not seen["ever_offboard"] and not seen["ever_streaming"] and not seen["ever_not_landed"])
    ev["checks"].append(c); ok &= c["ok"]
    up = d.command(k, "takeoff", "land-takeoff", 60, alt_m=5.0)
    ev["checks"].append({"takeoff_after_bare_arm": k, "completed": up, "detail": d.detail(k, "land-takeoff", "completed")})
    ok &= up
    d.spin(3.0)
    ok &= landing(k, f"land-again-{k}")
    return verdict("LAND", bool(ok), ev)


def params_cmd():
    """Print the REQ-SAF-11 failsafe params of every instance (read-only `px4-param show`) for comparison with the configured set."""
    m = mf.load(MANIFEST)
    keys = "NAV_DLL_ACT|COM_DL_LOSS_T|COM_OF_LOSS_T|COM_OBL_RC_ACT|COM_RC_LOSS_T|NAV_RCL_ACT|COM_POSCTL_NAVL|COM_LOW_BAT_ACT|COM_FAIL_ACT_T|GF_ACTION|MAV_SYS_ID|UXRCE_DDS_KEY"
    for v in m.vehicles:
        out = subprocess.run(["bash", "-c", f"cd /work/px4_rootfs/instance_{v.px4_instance} && /opt/PX4-Autopilot/build/px4_sitl_default/bin/px4-param --instance {v.px4_instance} show -a 2>&1 | grep -E ' ({keys}) \['"],
                             capture_output=True, text=True).stdout
        print(f"# {v.id} (instance {v.px4_instance})"); print(out.rstrip())
    return 0


def main():
    step = sys.argv[1] if len(sys.argv) > 1 else "ac1"
    if step == "params":
        sys.exit(params_cmd())
    rclpy.init(args=["--ros-args", "-p", "use_sim_time:=true"])
    d = Driver(mf.load(MANIFEST))
    try:
        rc = {"ac1": ac1, "ac2": ac2, "airdisarm": airdisarm, "ac3": ac3, "ac4": ac4, "land": land}[step](d)
    finally:
        d.destroy_node(); rclpy.try_shutdown()
    sys.exit(rc)


if __name__ == "__main__":
    main()
