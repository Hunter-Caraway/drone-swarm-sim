"""Live SLAM accuracy readout (evaluation only).

Compares each drone's SLAM estimate (/<name>/pose) and its raw dead-reckoned odometry
(/<name>/odom) against ground truth (/<name>/pose_true), and publishes the swarm-mean error of each
on /swarm/slam_eval so the viewer can show how far odometry has drifted vs how well SLAM holds.

This is an evaluation node — it reads ground truth on purpose. slam_node never does.
"""
from __future__ import annotations

import json
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import String


class SlamEval(Node):
    def __init__(self) -> None:
        super().__init__("slam_eval_node")
        self.declare_parameter("drones", ["uav_1", "uav_2", "uav_3"])
        drones = list(self.get_parameter("drones").value)
        self.truth: dict[str, tuple[float, float]] = {}
        self.est: dict[str, tuple[float, float]] = {}
        self.odom: dict[str, tuple[float, float]] = {}
        for d in drones:
            self.create_subscription(PoseStamped, f"/{d}/pose_true", self._cb(self.truth, d), 10)
            self.create_subscription(PoseStamped, f"/{d}/pose", self._cb(self.est, d), 10)
            self.create_subscription(PoseStamped, f"/{d}/odom", self._cb(self.odom, d), 10)
        self.pub = self.create_publisher(String, "/swarm/slam_eval", 10)
        self.create_timer(0.5, self._tick)

    def _cb(self, store, name):
        def cb(m: PoseStamped):
            store[name] = (m.pose.position.x, m.pose.position.y)
        return cb

    def _tick(self):
        def mean_err(a):
            errs = [math.dist(a[d], self.truth[d]) for d in self.truth if d in a]
            return sum(errs) / len(errs) if errs else None
        se, oe = mean_err(self.est), mean_err(self.odom)
        if se is None or oe is None:
            return
        self.pub.publish(String(data=json.dumps({"slam": round(se, 2), "odom": round(oe, 2)})))


def main() -> None:
    rclpy.init()
    node = SlamEval()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
