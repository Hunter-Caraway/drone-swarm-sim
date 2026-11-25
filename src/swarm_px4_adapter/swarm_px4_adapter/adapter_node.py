#!/usr/bin/env python3
"""swarm_px4_adapter — the ONLY node that talks to PX4 (AGENTS rule 3). One instance per vehicle, run in namespace /uav_N.

Chain position: ... safety_gate -> [this adapter] -> PX4.  Accepts position setpoints ONLY on the gated input topic
`cmd/setpoint_gated` (swarm_interfaces/Setpoint, TYPE_POSITION, ENU, meta.frame_id `map`). WP-04 drives it with a test publisher;
WP-05's safety_gate owns that topic in the full chain. No simulator truth is read (REQ-TRUTH-1): state comes from PX4/EKF topics only.

Command/ack interface (typed, swarm_interfaces):
  in : `adapter/command` (swarm_interfaces/VehicleCommand: vehicle_id, command CMD_ARM/DISARM/TAKEOFF/LAND/HOLD, command_id, altitude_m)
  out: `adapter/ack`     (swarm_interfaces/VehicleCommandAck: vehicle_id, command, command_id, stage STAGE_RECEIVED/REJECTED/PX4_ACK/COMPLETED/FAILED, detail)
Command semantics (state machine in `flight_logic.py`): `arm` arms only (vehicle stays grounded, no Offboard); `takeoff` is the only
command that enters Offboard; `disarm` is accepted only while PX4 reports landed, else REJECTED `airborne_use_land`.
Directed addressing: a command whose vehicle_id differs from this node's vehicle_id is rejected (stage=rejected, detail=wrong_vehicle).
Telemetry: `status` (swarm_interfaces/DroneStatus) at 5 Hz.

Safety closure (REQ-SAF-10/12, ADR-7 Option A; state machine in `flight_logic.py`): while following the gated input, setpoint data older
than GATED_TIMEOUT_S [ENG] on the node (sim) clock (Meta.measurement_time / valid_until) stops the PX4 stream; so does
`safety/fallback_request` (std_msgs/Bool) true. PX4's native failsafe then acts. The latched state shows in `status` (health CRITICAL,
flags `fallback_active`, `fallback_reason=...`) and as one `adapter/ack` with command CMD_HOLD, stage FAILED (a failed hold).

Timestamps: messages TO PX4 carry wall-clock microseconds (container system clock, which the XRCE agent also uses for UXRCE_DDS_SYNCT time
sync); messages TO ROS use the node clock (sim time when use_sim_time:=true). [OPEN: behaviour under non-1.0 real-time factor not measured]
The adapter writes no PX4 params. Offboard loss is left to PX4 as configured by bringup (ADR-7: COM_OBL_RC_ACT=5 Hold, COM_OF_LOSS_T 1.0 s).
"""
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

from px4_msgs.msg import (FailsafeFlags, OffboardControlMode, TrajectorySetpoint, VehicleAttitude, VehicleCommand,
                          VehicleCommandAck, VehicleLandDetected, VehicleLocalPosition, VehicleStatus)
from swarm_interfaces.msg import DroneStatus, Setpoint
from swarm_interfaces.msg import VehicleCommand as SwarmCommand
from swarm_interfaces.msg import VehicleCommandAck as SwarmAck

from swarm_px4_adapter import frames
from swarm_px4_adapter.flight_logic import HARD_CEILING_M, STREAM_HZ, FlightLogic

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
        self.create_subscription(Bool, "safety/fallback_request", self._on_fallback_request, 10)
        self.lpos = self.att = self.vstatus = self.fsf = None
        self.logic = FlightLogic(self, time.monotonic, self._ros_now_s)
        self.seq = 0
        self.ack_seq = 0
        self.fallback_count = 0
        self.create_timer(1.0 / STREAM_HZ, self._stream)
        self.create_timer(0.2, self._publish_status)
        self.create_timer(0.1, self.logic.tick)
        self.get_logger().info(f"adapter up vehicle={self.vid} sysid={self.sysid} origin_enu={self.origin}")

    # ---- PX4 subscriptions ------------------------------------------------------------------------------------------------
    def _on_lpos(self, m):
        self.lpos = m
        self.logic.on_pose(self.pose_enu())

    def _on_att(self, m): self.att = m

    def _on_vstatus(self, m):
        self.vstatus = m
        self.logic.on_status(self.armed(), m.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD,
                             m.nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_LOITER)

    def _on_fsf(self, m): self.fsf = m
    def _on_land(self, m): self.logic.on_land_detected(m.landed)

    def _on_px4_ack(self, m):
        if self.logic.pending:
            self.ack(self.logic.pending, "px4_ack", f"px4_command={m.command} result={m.result}")

    # ---- helpers ------------------------------------------------------------------------------------------------------------
    def _now_us(self):
        return int(time.time() * 1e6)

    def _ros_now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def pose_enu(self):
        if self.lpos is None or not (self.lpos.xy_valid and self.lpos.z_valid):
            return None
        x, y, z = frames.local_ned_to_map_enu(float(self.lpos.x), float(self.lpos.y), float(self.lpos.z), self.origin)
        yaw = frames.yaw_ned_to_enu(float(self.lpos.heading)) if self.lpos.heading_good_for_control else 0.0
        return x, y, z, yaw

    def armed(self):
        return self.vstatus is not None and self.vstatus.arming_state == VehicleStatus.ARMING_STATE_ARMED

    def _meta(self, meta, seq, frame_id="map"):
        now = self.get_clock().now().to_msg()
        meta.schema_version = SCHEMA_VERSION; meta.vehicle_id = self.vid; meta.frame_id = frame_id
        meta.measurement_time = now; meta.publication_time = now; meta.sequence = seq

    def ack(self, cmd, stage, detail=""):
        m = SwarmAck()
        self.ack_seq += 1
        self._meta(m.meta, self.ack_seq)
        m.vehicle_id = self.vid
        m.command = int(cmd.get("command", 0)); m.command_id = cmd.get("id") or ""
        m.stage = STAGES[stage]; m.detail = detail
        self.pub_ack.publish(m)
        self.get_logger().info(f"ack cmd={cmd.get('cmd')} id={m.command_id} stage={stage} detail={detail}")

    def _vcmd(self, command, p1=0.0, p2=0.0, p3=0.0):
        m = VehicleCommand()
        m.command = command; m.param1 = float(p1); m.param2 = float(p2); m.param3 = float(p3)
        m.target_system = self.sysid; m.target_component = 1     # standard MAVLink/px4_msgs addressing fields
        m.source_system = 255; m.source_component = 190; m.from_external = True
        m.timestamp = self._now_us()
        self.pub_cmd.publish(m)

    # ---- PX4 outputs used by FlightLogic ------------------------------------------------------------------------------------
    def set_mode_hold(self):
        self._vcmd(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 4.0, 3.0)   # custom mode, main 4 = Auto, sub 3 = Loiter (Hold)

    def set_mode_offboard(self):
        self._vcmd(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)        # custom mode, main mode 6 = Offboard

    def arm(self):
        self._vcmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)

    def disarm(self):
        self._vcmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0)    # never forced: PX4 may still deny it

    def nav_land(self):
        self._vcmd(VehicleCommand.VEHICLE_CMD_NAV_LAND)

    def fallback_latched(self, reason):
        self.fallback_count += 1
        self.get_logger().error(f"fallback active ({reason}): PX4 stream stopped, native failsafe takes over (REQ-SAF-10/12)")
        self.ack({"command": SwarmCommand.CMD_HOLD, "cmd": "hold", "id": f"fallback-{self.vid}-{self.fallback_count}"},
                 "failed", f"fallback_active reason={reason}")
        self._publish_status()

    # ---- directed commands --------------------------------------------------------------------------------------------------
    def _on_command(self, msg):
        c = {"vehicle_id": msg.vehicle_id, "command": int(msg.command), "cmd": CMD_NAMES.get(int(msg.command)),
             "id": msg.command_id, "alt_m": float(msg.altitude_m)}
        if c.get("vehicle_id") != self.vid:
            return self.ack(c, "rejected", f"wrong_vehicle(addressed={c.get('vehicle_id')},me={self.vid})")
        self.logic.command(c)

    # ---- gated setpoint input -----------------------------------------------------------------------------------------------
    def _ignore(self, why):
        self.get_logger().warn(f"setpoint ignored: {why}", throttle_duration_sec=2.0)

    def _on_setpoint(self, m):
        if m.meta.frame_id not in ("map", ""):
            return self._ignore(f"frame {m.meta.frame_id}")
        if m.type != Setpoint.TYPE_POSITION:
            return self._ignore(f"unsupported type {m.type}")
        x, y, z = m.position.x, m.position.y, m.position.z
        if not (0.0 <= z <= HARD_CEILING_M) or not (math.isfinite(x) and math.isfinite(y)):
            return self._ignore(f"position ({x},{y},{z}) invalid / z outside [0,{HARD_CEILING_M}]")
        measured = m.meta.measurement_time.sec + m.meta.measurement_time.nanosec * 1e-9
        if measured <= 0.0:
            return self._ignore("unstamped (meta.measurement_time is zero)")
        until = m.meta.valid_until.sec + m.meta.valid_until.nanosec * 1e-9
        now = self.logic.data_clock()
        yaw = float(m.yaw)
        if not math.isfinite(yaw):                                    # NaN = unset: keep current yaw
            held = self.logic.goal or self.logic.pose
            yaw = held[3] if held is not None else 0.0
        why = self.logic.on_gated_setpoint((x, y, z, yaw), now - measured, until - now if until > 0.0 else math.inf)
        if why:
            self._ignore(why)

    def _on_fallback_request(self, m):
        self.logic.on_fallback_request(bool(m.data))

    # ---- Offboard proof-of-life ---------------------------------------------------------------------------------------------
    def _stream(self):
        goal = self.logic.stream_goal()
        if goal is None:
            return
        ts = self._now_us()
        o = OffboardControlMode(); o.timestamp = ts; o.position = True
        o.velocity = o.acceleration = o.attitude = o.body_rate = False
        self.pub_ocm.publish(o)
        n, e, d = frames.map_enu_to_local_ned(goal[0], goal[1], goal[2], self.origin)
        s = TrajectorySetpoint(); s.timestamp = ts
        s.position = [float(n), float(e), float(d)]
        nan = float("nan")
        s.velocity = [nan, nan, nan]; s.acceleration = [nan, nan, nan]; s.jerk = [nan, nan, nan]
        s.yaw = float(frames.yaw_enu_to_ned(goal[3])); s.yawspeed = nan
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
        if self.logic.streaming:
            flags.append("offboard_stream_on")
        if self.logic.following:
            flags.append("gated_follow")
            if self.logic.goal is None:
                flags.append("gated_setpoint_stale")
        if self.logic.fault:
            flags += ["fallback_active", f"fallback_reason={self.logic.fault}"]
        m.health_flags = flags
        m.health = DroneStatus.HEALTH_OK if p and not any(f.startswith("px4_failsafe") or f == "px4_offboard_signal_lost" for f in flags) \
            else DroneStatus.HEALTH_DEGRADED
        if self.logic.fault:
            m.health = DroneStatus.HEALTH_CRITICAL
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
