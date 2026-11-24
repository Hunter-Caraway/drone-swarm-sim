#!/usr/bin/env python3
"""swarm_px4_adapter — the ONLY node that talks to PX4 (AGENTS rule 3). One instance per vehicle, run in namespace /uav_N.

Chain position: ... safety_gate -> [this adapter] -> PX4.  Accepts position setpoints ONLY on the gated input topic
`cmd/setpoint_gated` (swarm_interfaces/Setpoint, TYPE_POSITION, ENU, meta.frame_id `map`). WP-04 drives it with a test publisher;
WP-05's safety_gate owns that topic in the full chain. No simulator truth is read (REQ-TRUTH-1): state comes from PX4/EKF topics only.

Command/ack interface (typed, swarm_interfaces):
  in : `adapter/command` (swarm_interfaces/VehicleCommand: vehicle_id, command CMD_ARM/DISARM/TAKEOFF/LAND/HOLD, command_id, altitude_m)
  out: `adapter/ack`     (swarm_interfaces/VehicleCommandAck: vehicle_id, command, command_id, stage STAGE_RECEIVED/REJECTED/PX4_ACK/COMPLETED/FAILED, detail)
Directed addressing: a command whose vehicle_id differs from this node's vehicle_id is rejected (stage=rejected, detail=wrong_vehicle).
Telemetry: `status` (swarm_interfaces/DroneStatus) at 5 Hz.

Timestamps: messages TO PX4 carry wall-clock microseconds (container system clock, which the XRCE agent also uses for UXRCE_DDS_SYNCT time
sync); messages TO ROS use the node clock (sim time when use_sim_time:=true). [OPEN: behaviour under non-1.0 real-time factor not measured]
PX4 native failsafes are NOT touched: no param writes, Offboard-loss is left to PX4 (COM_OF_LOSS_T / COM_OBL_RC_ACT at WP-01 defaults).
"""
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from px4_msgs.msg import (FailsafeFlags, OffboardControlMode, TrajectorySetpoint, VehicleAttitude, VehicleCommand,
                          VehicleCommandAck, VehicleLandDetected, VehicleLocalPosition, VehicleStatus)
from swarm_interfaces.msg import DroneStatus, Setpoint
from swarm_interfaces.msg import VehicleCommand as SwarmCommand
from swarm_interfaces.msg import VehicleCommandAck as SwarmAck

from swarm_px4_adapter import frames

HARD_CEILING_M = 50.0     # [ENG] sanity reject only; the real enforcement is safety_gate (WP-05)
STREAM_HZ = 20.0          # [ENG] Offboard proof-of-life rate (PX4 requires >2 Hz)
REACH_TOL_M = 1.0         # [ENG] takeoff "reached" tolerance
ARM_TIMEOUT_S = 12.0
SCHEMA_VERSION = 1
CMD_NAMES = {SwarmCommand.CMD_ARM: "arm", SwarmCommand.CMD_DISARM: "disarm", SwarmCommand.CMD_TAKEOFF: "takeoff",
             SwarmCommand.CMD_LAND: "land", SwarmCommand.CMD_HOLD: "hold"}
STAGES = {"received": SwarmAck.STAGE_RECEIVED, "rejected": SwarmAck.STAGE_REJECTED, "px4_ack": SwarmAck.STAGE_PX4_ACK,
          "completed": SwarmAck.STAGE_COMPLETED, "failed": SwarmAck.STAGE_FAILED}


def px4_qos():
    return QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                      history=HistoryPolicy.KEEP_LAST, depth=1)


class Px4Adapter(Node):
    def __init__(self):
        super().__init__("px4_adapter")
        self.vid = self.declare_parameter("vehicle_id", "uav_1").value
        self.sysid = int(self.declare_parameter("mav_system_id", 1).value)
        so = self.declare_parameter("spawn_enu", [0.0, 0.0, 0.0]).value
        self.origin = tuple(float(c) for c in so)
        self.role = int(self.declare_parameter("role", 1).value)        # DroneStatus.ROLE_*
        q = px4_qos()
        self.pub_ocm = self.create_publisher(OffboardControlMode, "fmu/in/offboard_control_mode", q)
        self.pub_sp = self.create_publisher(TrajectorySetpoint, "fmu/in/trajectory_setpoint", q)
        self.pub_cmd = self.create_publisher(VehicleCommand, "fmu/in/vehicle_command", 10)
        self.pub_ack = self.create_publisher(SwarmAck, "adapter/ack", 10)
        self.pub_status = self.create_publisher(DroneStatus, "status", 10)
        self.create_subscription(VehicleLocalPosition, "fmu/out/vehicle_local_position", self._on_lpos, q)
        self.create_subscription(VehicleAttitude, "fmu/out/vehicle_attitude", self._on_att, q)
        self.create_subscription(VehicleStatus, "fmu/out/vehicle_status_v1", self._on_vstatus, q)
        self.create_subscription(FailsafeFlags, "fmu/out/failsafe_flags", self._on_fsf, q)
        self.create_subscription(VehicleCommandAck, "fmu/out/vehicle_command_ack", self._on_px4_ack, q)
        self.create_subscription(VehicleLandDetected, "fmu/out/vehicle_land_detected", self._on_land, q)
        self.create_subscription(SwarmCommand, "adapter/command", self._on_command, 10)
        self.create_subscription(Setpoint, "cmd/setpoint_gated", self._on_setpoint, 10)
        self.lpos = self.att = self.vstatus = self.fsf = self.landd = None
        self.streaming = False          # Offboard proof-of-life on?
        self.goal = None              # (x, y, z, yaw) in map ENU
        self.pending = None             # in-flight directed command {cmd,id,t0,...}
        self.seq = 0
        self.ack_seq = 0
        self._stream_cycles = 0
        self.create_timer(1.0 / STREAM_HZ, self._stream)
        self.create_timer(0.2, self._publish_status)
        self.create_timer(0.1, self._progress)
        self.get_logger().info(f"adapter up vehicle={self.vid} sysid={self.sysid} origin_enu={self.origin}")

    # ---- PX4 subscriptions ------------------------------------------------------------------------------------------------
    def _on_lpos(self, m): self.lpos = m
    def _on_att(self, m): self.att = m
    def _on_vstatus(self, m): self.vstatus = m
    def _on_fsf(self, m): self.fsf = m
    def _on_land(self, m): self.landd = m

    def _on_px4_ack(self, m):
        if self.pending:
            self._ack(self.pending, "px4_ack", f"px4_command={m.command} result={m.result}")

    # ---- helpers ------------------------------------------------------------------------------------------------------------
    def _now_us(self):
        return int(time.time() * 1e6)

    def pose_enu(self):
        if self.lpos is None or not (self.lpos.xy_valid and self.lpos.z_valid):
            return None
        x, y, z = frames.local_ned_to_map_enu(float(self.lpos.x), float(self.lpos.y), float(self.lpos.z), self.origin)
        yaw = frames.yaw_ned_to_enu(float(self.lpos.heading)) if self.lpos.heading_good_for_control else 0.0
        return x, y, z, yaw

    def armed(self):
        return self.vstatus is not None and self.vstatus.arming_state == VehicleStatus.ARMING_STATE_ARMED

    def in_offboard(self):
        return self.vstatus is not None and self.vstatus.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD

    def _meta(self, meta, seq, frame_id="map"):
        now = self.get_clock().now().to_msg()
        meta.schema_version = SCHEMA_VERSION; meta.vehicle_id = self.vid; meta.frame_id = frame_id
        meta.measurement_time = now; meta.publication_time = now; meta.sequence = seq

    def _ack(self, cmd, stage, detail=""):
        m = SwarmAck()
        self.ack_seq += 1
        self._meta(m.meta, self.ack_seq)
        m.vehicle_id = self.vid
        m.command = int(cmd.get("command", 0)); m.command_id = cmd.get("id") or ""
        m.stage = STAGES[stage]; m.detail = detail
        self.pub_ack.publish(m)
        self.get_logger().info(f"ack cmd={cmd.get('cmd')} id={m.command_id} stage={stage} detail={detail}")

    def _vcmd(self, command, p1=0.0, p2=0.0):
        m = VehicleCommand()
        m.command = command; m.param1 = float(p1); m.param2 = float(p2)
        m.target_system = self.sysid; m.target_component = 1     # standard MAVLink/px4_msgs addressing fields
        m.source_system = 255; m.source_component = 190; m.from_external = True
        m.timestamp = self._now_us()
        self.pub_cmd.publish(m)

    # ---- directed commands --------------------------------------------------------------------------------------------------
    def _on_command(self, msg):
        c = {"vehicle_id": msg.vehicle_id, "command": int(msg.command), "cmd": CMD_NAMES.get(int(msg.command)),
             "id": msg.command_id, "alt_m": float(msg.altitude_m)}
        if c.get("vehicle_id") != self.vid:
            return self._ack(c, "rejected", f"wrong_vehicle(addressed={c.get('vehicle_id')},me={self.vid})")
        cmd = c.get("cmd")
        if self.pending and cmd != "land":
            return self._ack(c, "rejected", f"busy_with={self.pending['cmd']}")
        self._ack(c, "received")
        if cmd == "arm":
            self._begin_offboard(c)
        elif cmd == "takeoff":
            alt = c["alt_m"]
            if not (1.0 <= alt <= HARD_CEILING_M):
                return self._ack(c, "rejected", f"alt_out_of_range({alt})")
            c["alt_m"] = alt
            self._begin_offboard(c)
        elif cmd == "hold":
            p = self.pose_enu()
            if p is None or not self.streaming:
                return self._ack(c, "rejected", "not_in_offboard")
            self.goal = p
            self._ack(c, "completed", f"holding at {p[0]:.2f},{p[1]:.2f},{p[2]:.2f}")
        elif cmd == "land":
            self.streaming = False; self.goal = None
            self.pending = c; c["t0"] = time.time()
            self._vcmd(VehicleCommand.VEHICLE_CMD_NAV_LAND)
        elif cmd == "disarm":
            if self.pose_enu() and self.pose_enu()[2] - self.origin[2] > 0.5 and not (self.landd and self.landd.landed):
                return self._ack(c, "rejected", "airborne")
            self.streaming = False; self.goal = None
            self._vcmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0)
            self.pending = c; c["t0"] = time.time()
        else:
            self._ack(c, "rejected", f"unknown_cmd({cmd})")

    def _begin_offboard(self, c):
        p = self.pose_enu()
        if p is None:
            return self._ack(c, "rejected", "no_position_estimate")
        self.pending = c; c["t0"] = time.time(); c["sent"] = False
        self.goal = p                    # hold current position until armed in Offboard
        self.streaming = True; self._stream_cycles = 0

    def _progress(self):
        c = self.pending
        if not c:
            return
        cmd = c["cmd"]; el = time.time() - c["t0"]
        if cmd in ("arm", "takeoff"):
            if not c.get("sent") and self._stream_cycles >= int(0.5 * STREAM_HZ):
                self._vcmd(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)      # custom mode, main mode 6 = Offboard
                self._vcmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
                c["sent"] = True; c["last_send"] = time.time()
            if c.get("sent") and not (self.armed() and self.in_offboard()) and time.time() - c["last_send"] > 2.0:
                self._vcmd(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
                self._vcmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
                c["last_send"] = time.time()
            if self.armed() and self.in_offboard():
                if cmd == "arm":
                    self.pending = None; return self._ack(c, "completed", "armed_in_offboard")
                if not c.get("climbing"):
                    c["climbing"] = True
                    p = self.pose_enu()
                    self.goal = (p[0], p[1], c["alt_m"], p[3])
                p = self.pose_enu()
                if p and abs(p[2] - c["alt_m"]) <= REACH_TOL_M:
                    self.pending = None; return self._ack(c, "completed", f"alt={p[2]:.2f}")
            if el > ARM_TIMEOUT_S + (60.0 if c.get("climbing") else 0.0):
                self.streaming = bool(self.armed() and self.in_offboard()); self.pending = None
                self._ack(c, "failed", "timeout")
        elif cmd == "land":
            if self.vstatus is not None and not self.armed():
                self.pending = None; self._ack(c, "completed", "disarmed_after_land")
            elif el > 90.0:
                self.pending = None; self._ack(c, "failed", "timeout")
        elif cmd == "disarm":
            if not self.armed():
                self.pending = None; self._ack(c, "completed", "disarmed")
            elif el > 5.0:
                self.pending = None; self._ack(c, "failed", "timeout")

    # ---- gated setpoint input -----------------------------------------------------------------------------------------------
    def _on_setpoint(self, m):
        if not (self.streaming and self.armed() and self.in_offboard()):
            return self.get_logger().warn("setpoint ignored: not armed in Offboard")
        if m.meta.frame_id not in ("map", ""):
            return self.get_logger().warn(f"setpoint ignored: frame {m.meta.frame_id}")
        if m.type != Setpoint.TYPE_POSITION:
            return self.get_logger().warn(f"setpoint ignored: unsupported type {m.type}")
        x, y, z = m.position.x, m.position.y, m.position.z
        if not (0.0 <= z <= HARD_CEILING_M) or not (math.isfinite(x) and math.isfinite(y)):
            return self.get_logger().warn(f"setpoint ignored: position ({x},{y},{z}) invalid / z outside [0,{HARD_CEILING_M}]")
        yaw = float(m.yaw)
        if not math.isfinite(yaw):
            yaw = self.goal[3] if self.goal is not None else 0.0      # NaN = unset: keep current yaw
        self.goal = (x, y, z, yaw)

    # ---- Offboard proof-of-life ---------------------------------------------------------------------------------------------
    def _stream(self):
        if not self.streaming or self.goal is None:
            return
        self._stream_cycles += 1
        ts = self._now_us()
        o = OffboardControlMode(); o.timestamp = ts; o.position = True
        o.velocity = o.acceleration = o.attitude = o.body_rate = False
        self.pub_ocm.publish(o)
        n, e, d = frames.map_enu_to_local_ned(self.goal[0], self.goal[1], self.goal[2], self.origin)
        s = TrajectorySetpoint(); s.timestamp = ts
        s.position = [float(n), float(e), float(d)]
        nan = float("nan")
        s.velocity = [nan, nan, nan]; s.acceleration = [nan, nan, nan]; s.jerk = [nan, nan, nan]
        s.yaw = float(frames.yaw_enu_to_ned(self.goal[3])); s.yawspeed = nan
        self.pub_sp.publish(s)

    # ---- status -------------------------------------------------------------------------------------------------------------
    def _publish_status(self):
        now = self.get_clock().now().to_msg()
        m = DroneStatus()
        self.seq += 1
        self._meta(m.meta, self.seq)
        vt = self.get_clock().now().nanoseconds + 1_000_000_000
        m.meta.valid_until.sec = vt // 1_000_000_000; m.meta.valid_until.nanosec = vt % 1_000_000_000
        m.meta.provenance = ["px4_ekf2"]
        m.role = self.role
        m.control_mode = DroneStatus.CONTROL_AUTO
        p = self.pose_enu(); flags = []
        if p:
            m.pose.position.x, m.pose.position.y, m.pose.position.z = float(p[0]), float(p[1]), float(p[2])
            qz = math.sin(p[3] / 2); qw = math.cos(p[3] / 2)
            if self.att is not None:
                qw, qx, qy, qz = (float(c) for c in frames.quat_ned_frd_to_enu_flu(tuple(float(c) for c in self.att.q)))
                m.pose.orientation.x, m.pose.orientation.y = qx, qy
            m.pose.orientation.z, m.pose.orientation.w = qz, qw
            m.alt_agl_m = float(max(0.0, p[2]))     # estimator-derived; ground plane datum z=0 (REQ-W-8); not Gazebo truth
        else:
            flags.append("no_position_estimate")
        if self.vstatus is None:
            flags.append("no_px4_status")
        else:
            flags.append("armed" if self.armed() else "disarmed")
            flags.append(f"px4_nav_state={self.vstatus.nav_state}")
            if self.vstatus.failsafe:
                flags.append("px4_failsafe_active")
        if self.fsf is not None and self.fsf.offboard_control_signal_lost:
            flags.append("px4_offboard_signal_lost")
        if self.streaming:
            flags.append("offboard_stream_on")
        m.health_flags = flags
        m.health = DroneStatus.HEALTH_OK if p and not any(f.startswith("px4_failsafe") or f == "px4_offboard_signal_lost" for f in flags) \
            else DroneStatus.HEALTH_DEGRADED
        m.phase = DroneStatus.PHASE_TAKEOFF
        self.pub_status.publish(m)


def main():
    rclpy.init()
    n = Px4Adapter()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
