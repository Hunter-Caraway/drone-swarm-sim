"""Shared 2-D occupancy-grid mapping from the swarm's lidars.

Each drone publishes a 2-D LaserScan (/<name>/scan) and its ground-truth world pose
(/<name>/pose). This node ray-casts every scan into one shared occupancy grid (log-odds),
publishes it as nav_msgs/OccupancyGrid on /map (frame `map`), and publishes the explored
fraction on /swarm/coverage. The drones never yaw, so a beam's angle is already a world angle.

Proof project: ground-truth pose is used directly (no localization/SLAM) — the focus is the
multi-robot search + coverage, not state estimation.
"""
from __future__ import annotations

import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32

# Occupied is made "sticky" so grazing beams can't erode thin walls: a strong occupied cell needs
# many free votes to flip, and once a cell is a confirmed wall (>= WALL_LOCK, ~2 hits) free votes
# can no longer lower it at all.
L_FREE, L_OCC, L_MIN, L_MAX, L_THRESH = -0.25, 1.0, -2.0, 5.0, 0.0
WALL_LOCK = 2.0


class MappingNode(Node):
    def __init__(self) -> None:
        super().__init__("mapping_node")
        self.declare_parameter("drones", ["uav_1", "uav_2", "uav_3"])
        self.declare_parameter("resolution", 0.5)
        self.declare_parameter("half_extent", 22.0)
        self.declare_parameter("publish_rate", 4.0)
        # A lidar beam ending within this radius of another drone is a teammate hit, not a wall: the
        # GPU lidar renders the other drones' bodies. Ignore it (don't map teammates).
        self.declare_parameter("drone_mask_radius", 1.2)
        # Building footprint [xmin, xmax, ymin, ymax]; cells outside are permanent wall (bounded
        # exploration — no exterior frontiers). All-zero disables the bound.
        self.declare_parameter("footprint", [0.0, 0.0, 0.0, 0.0])
        drones = list(self.get_parameter("drones").value)
        self.mask_r = float(self.get_parameter("drone_mask_radius").value)
        self.res = float(self.get_parameter("resolution").value)
        self.half = float(self.get_parameter("half_extent").value)
        self.ox = self.oy = -self.half
        self.W = int(round(2 * self.half / self.res))

        self.logodds = np.zeros((self.W, self.W), dtype=np.float32)
        self.touched = np.zeros((self.W, self.W), dtype=bool)
        self.pose: dict[str, tuple[float, float]] = {}
        self.n_drones = len(drones)
        self._t0 = time.monotonic()      # startup grace for the teammate mask

        # Interior mask from the footprint bound.
        coords = (np.arange(self.W) + 0.5) * self.res + self.ox
        X, Y = np.meshgrid(coords, coords)      # row index -> y, col -> x
        fp = list(self.get_parameter("footprint").value)
        if fp and any(abs(v) > 1e-6 for v in fp):
            xmin, xmax, ymin, ymax = fp
            self.interior = (X >= xmin) & (X <= xmax) & (Y >= ymin) & (Y <= ymax)
        else:
            self.interior = np.ones((self.W, self.W), dtype=bool)

        # Latched map so RViz/late subscribers get the current grid immediately.
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGrid, "/map", latched)
        self.cov_pub = self.create_publisher(Float32, "/swarm/coverage", 10)

        sensor_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        for name in drones:
            self.create_subscription(PoseStamped, f"/{name}/pose",
                                     self._make_pose_cb(name), 10)
            self.create_subscription(LaserScan, f"/{name}/scan",
                                     self._make_scan_cb(name), sensor_qos)
        self.create_timer(1.0 / float(self.get_parameter("publish_rate").value), self._publish)
        self.get_logger().info(
            f"mapping {self.W}x{self.W} @ {self.res} m, drones={drones}")

    def _make_pose_cb(self, name):
        def cb(msg: PoseStamped) -> None:
            self.pose[name] = (msg.pose.position.x, msg.pose.position.y)
        return cb

    def _make_scan_cb(self, name):
        def cb(msg: LaserScan) -> None:
            # Wait for every drone's pose before mapping, so teammates are always masked (otherwise a
            # drone's body gets painted as a wall at startup). Fall back after a grace period.
            if name not in self.pose:
                return
            if len(self.pose) < self.n_drones and (time.monotonic() - self._t0) < 8.0:
                return
            others = [self.pose[o] for o in self.pose if o != name]
            self._integrate(self.pose[name], msg, others)
        return cb

    def _integrate(self, pos, scan: LaserScan, others=()) -> None:
        px, py = pos
        n = len(scan.ranges)
        if n == 0:
            return
        angles = scan.angle_min + np.arange(n, dtype=np.float32) * scan.angle_increment
        r = np.asarray(scan.ranges, dtype=np.float32)
        rmax = float(scan.range_max)
        finite = np.isfinite(r)
        hit = finite & (r < rmax * 0.995)
        r = np.where(finite, np.clip(r, 0.0, rmax), rmax).astype(np.float32)

        # Teammate mask: a beam whose endpoint lands near another drone hit that drone, not a wall.
        # Drop the occupied mark and only clear free space up to just short of the teammate.
        if others:
            ex = px + r * np.cos(angles)
            ey = py + r * np.sin(angles)
            dmin = np.full(n, np.inf, dtype=np.float32)
            for ox, oy in others:
                np.minimum(dmin, np.hypot(ex - ox, ey - oy), out=dmin)
            masked = dmin < self.mask_r
            hit = hit & ~masked
            r = np.where(masked, np.maximum(r - self.mask_r, 0.0), r).astype(np.float32)

        # Free space: sample each beam from the sensor out to just short of its hit.
        step = self.res * 0.5
        maxk = int(np.ceil(rmax / step)) + 1
        D = (np.arange(maxk, dtype=np.float32) * step)[None, :]          # (1, maxk)
        cosA, sinA = np.cos(angles)[:, None], np.sin(angles)[:, None]    # (n, 1)
        X = px + D * cosA
        Y = py + D * sinA
        freemask = D < (r[:, None] - step)
        cx = ((X - self.ox) / self.res).astype(np.int32)
        cy = ((Y - self.oy) / self.res).astype(np.int32)
        inb = (cx >= 0) & (cx < self.W) & (cy >= 0) & (cy < self.W) & freemask
        self._apply(cy[inb], cx[inb], L_FREE)

        # Occupied: the endpoint cell of beams that actually struck something.
        hx = px + r * np.cos(angles)
        hy = py + r * np.sin(angles)
        ocx = ((hx - self.ox) / self.res).astype(np.int32)
        ocy = ((hy - self.oy) / self.res).astype(np.int32)
        ok = hit & (ocx >= 0) & (ocx < self.W) & (ocy >= 0) & (ocy < self.W)
        self._apply(ocy[ok], ocx[ok], L_OCC)

    def _apply(self, rows, cols, delta) -> None:
        if rows.size == 0:
            return
        keep = self.interior[rows, cols]          # never update exterior (bounded)
        if delta < 0:                             # free vote: never erode a confirmed wall
            keep &= self.logodds[rows, cols] < WALL_LOCK
        rows, cols = rows[keep], cols[keep]
        if rows.size == 0:
            return
        np.add.at(self.logodds, (rows, cols), delta)
        self.touched[rows, cols] = True
        np.clip(self.logodds, L_MIN, L_MAX, out=self.logodds)

    def _publish(self) -> None:
        data = np.full((self.W, self.W), -1, dtype=np.int8)
        free = self.touched & (self.logodds <= L_THRESH) & self.interior
        occ = self.touched & (self.logodds > L_THRESH) & self.interior
        data[free] = 0
        data[occ] = 100
        data[~self.interior] = 100          # outside the building = permanent wall

        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.info.resolution = self.res
        msg.info.width = self.W
        msg.info.height = self.W
        msg.info.origin.position.x = self.ox
        msg.info.origin.position.y = self.oy
        msg.info.origin.orientation.w = 1.0
        msg.data = data.reshape(-1).tolist()
        self.map_pub.publish(msg)

        interior_n = max(1, int(self.interior.sum()))
        cov = float((self.touched & self.interior).sum()) / interior_n * 100.0
        self.cov_pub.publish(Float32(data=cov))


def main() -> None:
    rclpy.init()
    node = MappingNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
