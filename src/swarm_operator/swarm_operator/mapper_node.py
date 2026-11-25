"""gamepad_mapper — joy (from joy/game_controller_node) -> /operator/request. Same path as any other operator input; no vehicle topics.

Timing uses the monotonic clock: the controller is an operator-side device and does not follow sim time.
"""
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from swarm_interfaces.msg import OperatorAck, OperatorRequest

from .mapping import Mapper
from .msgs import to_msg


class MapperNode(Node):
    def __init__(self):
        super().__init__('gamepad_mapper')
        self.mapper = Mapper()
        self.pub = self.create_publisher(OperatorRequest, '/operator/request', 10)
        self.create_subscription(Joy, 'joy', self._joy, 10)
        self.create_subscription(OperatorAck, '/operator/ack', lambda a: self.mapper.on_ack(int(a.seq), a.accepted), 50)
        self.create_timer(0.05, lambda: self._send(self.mapper.on_timer(time.monotonic())))

    def _joy(self, m):
        self._send(self.mapper.on_joy(list(m.axes), list(m.buttons), time.monotonic()))

    def _send(self, requests):
        for r in requests:
            self.pub.publish(to_msg(r))


def main():
    rclpy.init()
    n = MapperNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()
