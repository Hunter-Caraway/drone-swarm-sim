import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import Bool, String

from .arbiter import Arbiter, AUTONOMY, MANUAL_LEADER


class CommandArbiterNode(Node):
    """Run inside the vehicle namespace (/uav_N). Topics are relative."""

    def __init__(self):
        super().__init__('command_arbiter')
        self.declare_parameter('role', 'scout')
        self.declare_parameter('timeout_s', 0.5)      # [ENG] REQ-SAF-10
        self.declare_parameter('rate_hz', 20.0)       # [ENG]
        self.arb = Arbiter(is_leader=self.get_parameter('role').value == 'leader',
                           timeout_s=self.get_parameter('timeout_s').value)
        self.create_subscription(PoseStamped, 'cmd/autonomy', lambda m: self._push(AUTONOMY, m), 10)
        self.create_subscription(PoseStamped, 'cmd/manual_leader', lambda m: self._push(MANUAL_LEADER, m), 10)
        self.create_subscription(Bool, 'cmd/supervisor_hold', self._hold, 10)
        self.create_subscription(String, 'cmd/mode', self._mode, 10)
        self.pub_sp = self.create_publisher(PoseStamped, 'cmd/arbitrated', 10)
        self.pub_src = self.create_publisher(String, 'cmd/active_source', 10)
        self.create_timer(1.0 / self.get_parameter('rate_hz').value, self._tick)

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _push(self, src, m):
        p = m.pose.position
        self.arb.push(src, self._now(), (p.x, p.y, p.z))

    def _hold(self, m):
        self.arb.supervisor_hold = bool(m.data)

    def _mode(self, m):
        if not self.arb.set_mode(m.data):
            self.get_logger().warn(self.arb.notes[-1])

    def _tick(self):
        src, sp = self.arb.select(self._now())
        self.pub_src.publish(String(data=src))        # heartbeat: its absence => gate HOLD (REQ-SAF-10)
        if sp is not None:
            out = PoseStamped()
            out.header.stamp = self.get_clock().now().to_msg()
            out.header.frame_id = 'map'
            out.pose.position.x, out.pose.position.y, out.pose.position.z = sp
            out.pose.orientation.w = 1.0
            self.pub_sp.publish(out)


def main():
    rclpy.init()
    n = CommandArbiterNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()
