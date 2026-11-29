"""Simulated drifting odometry for SLAM.

Turns each drone's true motion (from Gazebo) into a dead-reckoned odometry estimate that DRIFTS:
translation gets Gaussian noise proportional to distance travelled, and a heading error accumulates
with distance so the odometry path slowly curves away from truth — the realistic error that SLAM
(`slam_node`) has to correct by scan-matching. This node is the only part of the SLAM pipeline that
reads ground-truth pose; `slam_node` sees only this noisy odometry and the lidar.

Publishes /<name>/odom (geometry_msgs/PoseStamped, yaw encodes the drifted heading).
"""
from __future__ import annotations

import math
import random

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node


class OdomSim(Node):
    def __init__(self) -> None:
        super().__init__("odom_sim_node")
        self.declare_parameter("drones", ["uav_1", "uav_2", "uav_3"])
        # noise std-devs, per metre travelled (realistic dead-reckoning drift that SLAM must correct)
        self.declare_parameter("trans_noise", 0.04)     # m of position noise per m moved
        self.declare_parameter("heading_drift", 0.025)  # rad of heading error per m moved
        self.declare_parameter("seed", 0)
        drones = list(self.get_parameter("drones").value)
        self.kt = float(self.get_parameter("trans_noise").value)
        self.kh = float(self.get_parameter("heading_drift").value)
        self.rng = random.Random(int(self.get_parameter("seed").value) or None)

        self.last_true: dict[str, tuple[float, float]] = {}
        self.odom: dict[str, list[float]] = {}        # [x, y, yaw]
        self.herr: dict[str, float] = {}              # accumulated heading error

        self.pubs = {}
        for d in drones:
            self.pubs[d] = self.create_publisher(PoseStamped, f"/{d}/odom", 10)
            self.create_subscription(PoseStamped, f"/{d}/pose_true", self._cb(d), 10)
        self.get_logger().info(f"odom sim: drones={drones} trans={self.kt}/m heading={self.kh}/m")

    def _cb(self, name):
        def cb(msg: PoseStamped) -> None:
            tx, ty = msg.pose.position.x, msg.pose.position.y
            if name not in self.last_true:
                self.last_true[name] = (tx, ty)
                self.odom[name] = [tx, ty, 0.0]       # odom starts aligned with truth
                self.herr[name] = 0.0
                self._publish(name)
                return
            lx, ly = self.last_true[name]
            dx, dy = tx - lx, ty - ly
            dist = math.hypot(dx, dy)
            self.last_true[name] = (tx, ty)
            if dist < 1e-6:
                self._publish(name)
                return
            # accumulate heading error, rotate the true delta into the drifted odom frame, add noise
            self.herr[name] += self.rng.gauss(0.0, self.kh * dist)
            c, s = math.cos(self.herr[name]), math.sin(self.herr[name])
            odx = c * dx - s * dy + self.rng.gauss(0.0, self.kt * dist)
            ody = s * dx + c * dy + self.rng.gauss(0.0, self.kt * dist)
            o = self.odom[name]
            o[0] += odx
            o[1] += ody
            o[2] = self.herr[name]
            self._publish(name)
        return cb

    def _publish(self, name):
        o = self.odom[name]
        m = PoseStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "map"
        m.pose.position.x, m.pose.position.y, m.pose.position.z = o[0], o[1], 1.0
        m.pose.orientation.z = math.sin(o[2] / 2.0)
        m.pose.orientation.w = math.cos(o[2] / 2.0)
        self.pubs[name].publish(m)


def main() -> None:
    rclpy.init()
    node = OdomSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
