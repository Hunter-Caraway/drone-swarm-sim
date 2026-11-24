#!/usr/bin/env python3
"""WP-04 in-sim acceptance driver (AC1-AC4). Run inside the sim container: `wp04_acceptance <ac1|ac2|ac3|ac4|params>`.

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

from px4_msgs.msg import FailsafeFlags, VehicleStatus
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
        self.status, self.vstat, self.fsf, self.acks = {}, {}, {}, {}
        self.cmd_pub, self.sp_pub = {}, {}
        for v in m.vehicles:
            n = v.namespace
            self.cmd_pub[v.id] = self.create_publisher(VehicleCommand, f"{n}/adapter/command", 10)
            self.sp_pub[v.id] = self.create_publisher(Setpoint, f"{n}/cmd/setpoint_gated", 10)
            self.acks[v.id] = []
            self.create_subscription(DroneStatus, f"{n}/status", lambda msg, i=v.id: self.status.__setitem__(i, msg), 10)
            self.create_subscription(VehicleStatus, f"{n}/fmu/out/vehicle_status_v1", lambda msg, i=v.id: self.vstat.__setitem__(i, msg), q)
            self.create_subscription(FailsafeFlags, f"{n}/fmu/out/failsafe_flags", lambda msg, i=v.id: self.fsf.__setitem__(i, msg), q)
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

    def armed(self, vid):
        return vid in self.vstat and self.vstat[vid].arming_state == VehicleStatus.ARMING_STATE_ARMED

    def ready(self, timeout=240):
        ids = [v.id for v in self.m.vehicles]
        # also wait for DDS discovery of our publishers (a command sent before the adapter's subscription matches is silently lost)
        return self.wait(lambda: all(i in self.status and i in self.vstat and i in self.fsf and "no_position_estimate" not in self.status[i].health_flags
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
        d.spin(2.0)
        others_armed = [j for j in ids if j != k and d.armed(j)]
        others_acked = [j for j in ids if j != k and any(a.command_id == cid for a in d.acks[j])]
        c = {"directed_arm": k, "completed": done, "addressed_armed": d.armed(k), "others_armed": others_armed, "others_acked": others_acked}
        ok &= done and d.armed(k) and not others_armed and not others_acked
        did = f"ac1-disarm-{k}"
        d.send(k, k, "disarm", did)
        c["disarm_completed"] = d.wait(lambda: bool(d.ack_stage(k, did, "completed")), 15)
        c["disarmed"] = not d.armed(k)
        ok &= c["disarm_completed"] and c["disarmed"]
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
    ev["note"] = "failsafe action observed is whatever PX4 chose from WP-01-default params (COM_OBL_RC_ACT/COM_OF_LOSS_T); not retuned"
    return verdict("AC4", bool(ok), ev)


def params_cmd():
    """Print the REQ-SAF-11 failsafe params of every instance (read-only `px4-param show`) for comparison with WP-01 defaults."""
    m = mf.load(MANIFEST)
    keys = "NAV_DLL_ACT|COM_DL_LOSS_T|COM_OF_LOSS_T|COM_OBL_RC_ACT|COM_RC_LOSS_T|NAV_RCL_ACT|COM_POSCTL_NAVL|COM_LOW_BAT_ACT|COM_FAIL_ACT_T|GF_ACTION|MAV_SYS_ID|UXRCE_DDS_KEY"
    for v in m.vehicles:
        out = subprocess.run(["bash", "-c", f"cd /work/px4_rootfs/instance_{v.px4_instance} && /opt/PX4-Autopilot/build/px4_sitl_default/bin/px4-param --instance {v.px4_instance} show -a 2>&1 | grep -E '^[x+* ] +({keys}) '"],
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
        rc = {"ac1": ac1, "ac2": ac2, "ac3": ac3, "ac4": ac4}[step](d)
    finally:
        d.destroy_node(); rclpy.try_shutdown()
    sys.exit(rc)


if __name__ == "__main__":
    main()
