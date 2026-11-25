"""operator_gateway — the one entry point for operator input (REQ-HUD-10). Global node; commands the current leader only.

  in : /operator/request (swarm_interfaces/OperatorRequest), /<leader>/cmd/active_source (read-back for acks)
  out: /operator/ack (OperatorAck), /<leader>/cmd/mode (String), /<leader>/cmd/supervisor_hold (Bool),
       /<leader>/<velocity_topic> (Setpoint TYPE_VELOCITY, heading-relative; velocity.z = climb rate)
It publishes no PX4 topic and no gated setpoint. `velocity_topic` defaults to cmd/manual_velocity (consumed by velocity_shaper, which
feeds cmd/manual_leader); a chain that can envelope-check velocity setpoints would set it to cmd/manual_leader.
"""
import math
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
from swarm_interfaces.msg import OperatorAck, OperatorRequest, Setpoint

from . import core
from .msgs import SCHEMA_VERSION, time_msg, to_request


class GatewayNode(Node):
    def __init__(self):
        super().__init__('operator_gateway')
        P = self.declare_parameter
        leader = P('leader_id', 'uav_1').value
        topic = P('velocity_topic', 'cmd/manual_velocity').value
        self.gw = core.Gateway(
            leader, deadman_timeout_s=P('deadman_timeout_s', core.DEADMAN_TIMEOUT_S).value,
            rearm_gap_s=P('rearm_gap_s', core.REARM_GAP_S).value,
            max_horizontal=P('max_horizontal_mps', core.MAX_HORIZONTAL_MPS).value,
            max_climb=P('max_climb_mps', core.MAX_CLIMB_MPS).value,
            max_yaw_rate=P('max_yaw_rate_rps', core.MAX_YAW_RATE_RPS).value)
        ns = f'/{leader}'
        self.seq = 0
        self.active_source = 'unknown'
        self.was_active = False
        self.pub_ack = self.create_publisher(OperatorAck, '/operator/ack', 50)
        self.pub_mode = self.create_publisher(String, f'{ns}/cmd/mode', 10)
        self.pub_hold = self.create_publisher(Bool, f'{ns}/cmd/supervisor_hold', 10)
        self.pub_vel = self.create_publisher(Setpoint, f'{ns}/{topic}', 10)
        self.create_subscription(OperatorRequest, '/operator/request', self._request, 10)
        self.create_subscription(String, f'{ns}/cmd/active_source', lambda m: setattr(self, 'active_source', m.data), 10)
        self.create_timer(0.05, self._watch_deadman)

    def _linked(self):
        return all(p.get_subscription_count() > 0 for p in (self.pub_mode, self.pub_hold, self.pub_vel))

    def _request(self, m):
        r = to_request(m)
        res = self.gw.handle(r, time.monotonic(), self._linked())
        for kind, value in res.actions:
            if kind == 'mode':
                self.pub_mode.publish(String(data=value))
            elif kind == 'hold':
                self.pub_hold.publish(Bool(data=value))
            else:
                self.pub_vel.publish(self._velocity(value))
        reason = res.reason
        if r.type != core.MANUAL_VELOCITY:
            reason += f' (active_source at request: {self.active_source})'
            self.get_logger().info(f'request seq={r.seq} type={r.type} accepted={res.accepted}: {reason}')
        elif not res.accepted:
            self.get_logger().warn(f'velocity rejected: {reason}', throttle_duration_sec=1.0)
        self.pub_ack.publish(OperatorAck(seq=r.seq, accepted=res.accepted, reason=reason))

    def _velocity(self, value):
        fwd, left, climb, yaw_rate = value
        now = self.get_clock().now()
        m = Setpoint()
        self.seq += 1
        m.meta.schema_version, m.meta.vehicle_id, m.meta.frame_id = SCHEMA_VERSION, 'operator', 'map'
        m.meta.measurement_time = m.meta.publication_time = now.to_msg()
        m.meta.valid_until = time_msg(now.nanoseconds + int(self.gw.deadman_timeout_s * 1e9))
        m.meta.sequence = self.seq
        m.meta.provenance = ['operator_gateway']
        m.meta.quality = 1.0
        m.type = Setpoint.TYPE_VELOCITY
        m.velocity.x, m.velocity.y, m.velocity.z = float(fwd), float(left), float(climb)
        m.yaw, m.yaw_rate = math.nan, float(yaw_rate)
        m.max_speed_mps = float(self.gw.max_horizontal)
        return m

    def _watch_deadman(self):
        active = self.gw.deadman_active(time.monotonic())
        if self.was_active and not active:
            self.get_logger().info('deadman inactive: no further manual commands')
        self.was_active = active


def main():
    rclpy.init()
    n = GatewayNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()
