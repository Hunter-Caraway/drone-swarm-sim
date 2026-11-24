import copy

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
from swarm_interfaces.msg import Setpoint

from .arbiter import Arbiter, AUTONOMY, MANUAL_LEADER
from .common import SCHEMA_VERSION, effective_time, expiry_time, time_msg


class CommandArbiterNode(Node):
    """Run inside the vehicle namespace (/uav_N). Topics are relative."""

    def __init__(self):
        super().__init__('command_arbiter')
        self.declare_parameter('vehicle_id', 'uav_1')
        self.declare_parameter('role', 'scout')
        self.declare_parameter('timeout_s', 0.5)      # [ENG] REQ-SAF-10
        self.declare_parameter('rate_hz', 20.0)       # [ENG]
        self.arb = Arbiter(is_leader=self.get_parameter('role').value == 'leader',
                           timeout_s=self.get_parameter('timeout_s').value)
        self.vid = self.get_parameter('vehicle_id').value
        self.seq = 0
        self.create_subscription(Setpoint, 'cmd/autonomy', lambda m: self._push(AUTONOMY, m), 10)
        self.create_subscription(Setpoint, 'cmd/manual_leader', lambda m: self._push(MANUAL_LEADER, m), 10)
        self.create_subscription(Bool, 'cmd/supervisor_hold', self._hold, 10)
        self.create_subscription(String, 'cmd/mode', self._mode, 10)
        self.pub_sp = self.create_publisher(Setpoint, 'cmd/arbitrated', 10)
        self.pub_src = self.create_publisher(String, 'cmd/active_source', 10)
        self.create_timer(1.0 / self.get_parameter('rate_hz').value, self._tick)

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _push(self, src, m):
        self.arb.push(src, effective_time(m.meta, self._now()), (src, m), expiry_time(m.meta))

    def _hold(self, m):
        self.arb.supervisor_hold = bool(m.data)

    def _mode(self, m):
        if not self.arb.set_mode(m.data):
            self.get_logger().warn(self.arb.notes[-1])

    def _tick(self):
        src, got = self.arb.select(self._now())
        self.pub_src.publish(String(data=src))        # heartbeat: its absence => gate HOLD (REQ-SAF-10)
        if got is not None:
            self.pub_sp.publish(self._relay(*got))

    def _relay(self, src, m):
        """Forward the selected Setpoint. measurement_time is NEVER changed (REQ-ENV-4), so the gate sees the source's real age."""
        out = copy.deepcopy(m)
        self.seq += 1
        out.meta.schema_version = SCHEMA_VERSION
        out.meta.vehicle_id = self.vid
        out.meta.publication_time = self.get_clock().now().to_msg()
        out.meta.sequence = self.seq
        # a source may shorten validity, never extend it past the arbiter's own timeout
        measured = out.meta.measurement_time.sec + out.meta.measurement_time.nanosec * 1e-9
        out.meta.valid_until = time_msg(min(expiry_time(m.meta), measured + self.arb.timeout_s))
        origin = [m.meta.vehicle_id] if m.meta.vehicle_id else []
        out.meta.provenance = list(m.meta.provenance) + origin + [src]
        return out


def main():
    rclpy.init()
    n = CommandArbiterNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()
