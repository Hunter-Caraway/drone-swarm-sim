"""swarm_agent — per-vehicle supervisor + PROTOTYPE patrol (sim only). Run inside /uav_N; every topic is relative, so it sees only its
own vehicle (AGENTS rule 4). No simulator truth (rule 3a) and no PX4 topic (rule 3).

  in : status (adapter DroneStatus: PX4 estimator), adapter/ack, cmd/mode (String, published by the operator gateway),
       cmd/active_source (arbiter heartbeat, readiness only), agent/command (VehicleCommand; CMD_LAND ends the mission)
  out: adapter/command (VehicleCommand: arm / takeoff / land), cmd/autonomy (Setpoint TYPE_POSITION -> command_arbiter -> safety_gate),
       agent/phase (UInt8, DroneStatus.PHASE_*; applied to the gate's status feed by phase_relay), agent/state (String, for people/tests)
"""
import math
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from std_msgs.msg import String, UInt8
from swarm_interfaces.msg import DroneStatus, Setpoint, VehicleCommand, VehicleCommandAck

from .msgs import seconds, stamp
from .patrol import load_fence, load_plan, plan_errors  # noqa: F401  (plan_errors re-exported for tooling)
from .supervisor import Supervisor

RATE_HZ = 20.0              # [ENG] well inside the 0.5 s arbiter / gate timeout
STATUS_TIMEOUT_S = 1.0      # [ENG] same bound as the gate's own-pose staleness
SETPOINT_VALID_S = 0.5      # [ENG]


class AgentNode(Node):
    def __init__(self):
        super().__init__('swarm_agent')
        P = self.declare_parameter
        self.vid = P('vehicle_id', 'uav_1').value
        plan_path = P('patrol_yaml', '').value or get_package_share_directory('swarm_agent') + '/config/p0_patrol.yaml'
        boundary = P('boundary_yaml', '').value
        if not boundary:
            raise RuntimeError('boundary_yaml is required: no patrol without the geofence')
        plan = load_plan(plan_path)
        if self.vid not in plan.vehicles:
            raise RuntimeError(f'no patrol for {self.vid} in {plan_path}')
        self.sup = Supervisor(plan.vehicles[self.vid], plan.lookahead_m, load_fence(boundary), run_id=str(int(time.time())))
        self.status = None
        self.arbiter_seen = None
        self.seq = 0
        self._logged = None
        self.pub_cmd = self.create_publisher(VehicleCommand, 'adapter/command', 10)
        self.pub_sp = self.create_publisher(Setpoint, 'cmd/autonomy', 10)
        self.pub_phase = self.create_publisher(UInt8, 'agent/phase', 10)
        self.pub_state = self.create_publisher(String, 'agent/state', 10)
        self.create_subscription(DroneStatus, 'status', lambda m: setattr(self, 'status', m), 10)
        self.create_subscription(VehicleCommandAck, 'adapter/ack', self._ack, 50)
        self.create_subscription(String, 'cmd/mode', self._mode, 10)
        self.create_subscription(String, 'cmd/active_source', lambda m: setattr(self, 'arbiter_seen', self._now()), 10)
        self.create_subscription(VehicleCommand, 'agent/command', self._command, 10)
        self.create_timer(1.0 / RATE_HZ, self._tick)
        self.get_logger().info(f'PROTOTYPE patrol agent (sim only) vehicle={self.vid} role={self.sup.plan.role} plan={plan_path}')

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _ack(self, m):
        if m.vehicle_id == self.vid:
            self.sup.on_ack(m.command_id, int(m.stage), m.detail, self._now())

    def _mode(self, m):
        before = self.sup.mode
        self.sup.set_mode(m.data)
        if self.sup.mode != before:
            self.get_logger().info(f'mode {before} -> {self.sup.mode}: patrol {"paused" if self.sup.manual else "resumes"}')

    def _command(self, m):
        if m.vehicle_id != self.vid or m.command != VehicleCommand.CMD_LAND:
            self.get_logger().warn(f'agent/command ignored: vehicle_id={m.vehicle_id!r} command={m.command} (only CMD_LAND, own vehicle)')
            return
        self.sup.request_land()

    def _pose(self, now):
        s = self.status
        if s is None or 'no_position_estimate' in s.health_flags or now - seconds(s.meta.measurement_time) > STATUS_TIMEOUT_S:
            return None
        p = s.pose.position
        return (p.x, p.y, p.z) if all(math.isfinite(c) for c in (p.x, p.y, p.z)) else None

    def _chain_ready(self, now):
        """Adapter listening, arbiter alive, and the gate already subscribed to adapter acks (it must hear the takeoff to stand down)."""
        if now <= 0.0 or self.arbiter_seen is None or now - self.arbiter_seen > STATUS_TIMEOUT_S:
            return False
        if self.pub_cmd.get_subscription_count() < 1:
            return False
        subs = self.get_subscriptions_info_by_topic(self.resolve_topic_name('adapter/ack'))
        return 'safety_gate' in [i.node_name for i in subs]

    def _tick(self):
        now = self._now()
        pose = self._pose(now)
        # the graph query is only needed until the vehicle has been commanded
        ready = pose is not None and (self._chain_ready(now) if self.sup.state in ('WAIT', 'ARMING', 'TAKEOFF') else True)
        commands, point = self.sup.tick(now, ready, pose)
        if self.sup.phase is not None:
            self.pub_phase.publish(UInt8(data=self.sup.phase))      # before the command, so the phase is never behind the action
        for c in commands:
            m = VehicleCommand()
            self.seq += 1
            stamp(m.meta, self, self.vid, self.seq)
            m.vehicle_id, m.command, m.command_id, m.altitude_m = self.vid, c.command, c.command_id, float(c.altitude_m)
            self.pub_cmd.publish(m)
        if point is not None:
            m = Setpoint()
            self.seq += 1
            stamp(m.meta, self, self.vid, self.seq, SETPOINT_VALID_S)
            # measurement time = the pose the setpoint was derived from: a stale estimate cannot look fresh downstream (REQ-ENV-4)
            m.meta.measurement_time = self.status.meta.measurement_time
            m.meta.mission_id = 'p0_patrol'
            m.meta.provenance = ['swarm_agent']
            m.type = Setpoint.TYPE_POSITION
            m.position.x, m.position.y, m.position.z = (float(c) for c in point)
            m.yaw = m.yaw_rate = math.nan                           # keep heading
            self.pub_sp.publish(m)
        state = f'{self.sup.state}{" MANUAL_PAUSED" if self.sup.manual else ""}'
        self.pub_state.publish(String(data=state))
        if (state, self.sup.reason) != self._logged:
            self._logged = (state, self.sup.reason)
            self.get_logger().info(f'state={state} {self.sup.reason}'.rstrip())


def main():
    rclpy.init()
    n = AgentNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()
