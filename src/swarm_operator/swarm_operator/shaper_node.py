"""velocity_shaper — runs in the leader's namespace (/uav_N); topics are relative (own vehicle only, rule 4).

  in : cmd/manual_velocity (Setpoint TYPE_VELOCITY from the gateway), status (own DroneStatus, estimator; no simulator truth)
  out: cmd/manual_leader (Setpoint TYPE_POSITION, ENU map) -> command_arbiter -> safety_gate -> adapter
Event driven: exactly one output per fresh input, so silence upstream stays silence. measurement_time and valid_until are passed
through unchanged (REQ-ENV-4).
"""
import copy

import rclpy
from rclpy.node import Node
from swarm_interfaces.msg import DroneStatus, Setpoint

from .msgs import seconds
from .shaping import LEAD_XY_S, LEAD_YAW_S, LEAD_Z_S, Shaper, yaw_from_quat

STATUS_TIMEOUT_S = 1.0     # [ENG] same bound as the gate's own-pose staleness


class ShaperNode(Node):
    def __init__(self):
        super().__init__('velocity_shaper')
        P = self.declare_parameter
        self.shaper = Shaper(P('lead_xy_s', LEAD_XY_S).value, P('lead_z_s', LEAD_Z_S).value, P('lead_yaw_s', LEAD_YAW_S).value)
        self.status = None
        self.create_subscription(DroneStatus, 'status', lambda m: setattr(self, 'status', m), 10)
        self.create_subscription(Setpoint, 'cmd/manual_velocity', self._velocity, 10)
        self.pub = self.create_publisher(Setpoint, 'cmd/manual_leader', 10)

    def _drop(self, why):
        self.shaper.reset()
        self.get_logger().warn(f'manual velocity dropped: {why}', throttle_duration_sec=1.0)

    def _velocity(self, m):
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9
        if m.type != Setpoint.TYPE_VELOCITY:
            return self._drop(f'setpoint type {m.type} is not TYPE_VELOCITY')
        measured, until = seconds(m.meta.measurement_time), seconds(m.meta.valid_until)
        if measured <= 0.0 or until <= 0.0 or t > until:
            return self._drop('unstamped or expired command')
        s = self.status
        if s is None or 'no_position_estimate' in s.health_flags or t - seconds(s.meta.measurement_time) > STATUS_TIMEOUT_S:
            return self._drop('no fresh own position estimate')
        p, q = s.pose.position, s.pose.orientation
        x, y, z, yaw = self.shaper.shape((m.velocity.x, m.velocity.y, m.velocity.z, m.yaw_rate),
                                         (p.x, p.y, p.z, yaw_from_quat(q.x, q.y, q.z, q.w)), t)
        out = copy.deepcopy(m)
        out.meta.publication_time = now.to_msg()
        out.meta.frame_id = 'map'
        out.meta.provenance = list(m.meta.provenance) + ['velocity_shaper']
        out.type = Setpoint.TYPE_POSITION
        out.position.x, out.position.y, out.position.z = x, y, z
        out.yaw = yaw
        out.velocity.x = out.velocity.y = out.velocity.z = 0.0
        out.yaw_rate = float('nan')
        self.pub.publish(out)


def main():
    rclpy.init()
    n = ShaperNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()
