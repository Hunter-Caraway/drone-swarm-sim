"""Cooperative 2-D SLAM for the swarm (correlative scan matching + shared occupancy map).

Each drone:
  1. predicts its pose from the drifting odometry (`odom_sim_node`), then
  2. corrects it by CORRELATIVE SCAN MATCHING its lidar against a shared, fine-resolution likelihood
     field of the walls seen so far (search a small x/y/yaw window for the pose that best lines the
     scan up with known walls), then
  3. integrates the scan into the shared occupancy grid at the corrected pose.

Matching uses a finer grid (`match_res`, ~0.15 m) than the coarse exploration map (`resolution`,
0.5 m) — scan matching on the coarse grid can't localize better than the odometry it's correcting.

It never reads ground-truth pose — only odometry and lidar. The drones start in one common frame
(known relative poses), so the cooperative map merge is just overlay. Drop-in for `mapping_node`:
publishes /map, /swarm/coverage, and each drone's estimated /<name>/pose (what explore_node uses).
"""
from __future__ import annotations

import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32

L_FREE, L_OCC, L_MIN, L_MAX, L_THRESH, WALL_LOCK = -0.25, 1.0, -2.0, 5.0, 0.0, 2.0


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class SlamNode(Node):
    def __init__(self) -> None:
        super().__init__("slam_node")
        self.declare_parameter("drones", ["uav_1", "uav_2", "uav_3"])
        self.declare_parameter("resolution", 0.5)
        self.declare_parameter("match_res", 0.15)
        self.declare_parameter("half_extent", 24.0)
        self.declare_parameter("publish_rate", 4.0)
        self.declare_parameter("drone_mask_radius", 1.2)
        self.declare_parameter("footprint", [0.0, 0.0, 0.0, 0.0])
        self.declare_parameter("csm_xy", 0.45)
        self.declare_parameter("csm_xy_step", 0.075)
        self.declare_parameter("csm_yaw", 0.09)
        self.declare_parameter("csm_yaw_step", 0.02)
        self.declare_parameter("match_rate", 10.0)
        # Only accept a scan-match if at least this fraction of scan points land on known walls —
        # early, with a sparse map, matches are unreliable, so we trust odometry instead of diverging.
        self.declare_parameter("csm_gate", 0.45)
        self.declare_parameter("min_map_cells", 120)   # don't match until the drone's map has structure
        self.declare_parameter("max_step", 0.22)       # trust region: cap one match's correction (m)
        self.declare_parameter("max_dyaw", 0.05)       # and its heading correction (rad)
        self.declare_parameter("csm_gain", 0.6)       # apply only this fraction of each scan-match
        self.declare_parameter("csm_prior", 0.12)     # odometry-prior strength (resists ambiguous drift)
        drones = list(self.get_parameter("drones").value)
        self.drones = drones
        self.res = float(self.get_parameter("resolution").value)
        self.mres = float(self.get_parameter("match_res").value)
        self.half = float(self.get_parameter("half_extent").value)
        self.ox = self.oy = -self.half
        self.W = int(round(2 * self.half / self.res))
        self.Wf = int(round(2 * self.half / self.mres))
        self.mask_r = float(self.get_parameter("drone_mask_radius").value)

        self.logodds = np.zeros((self.W, self.W), dtype=np.float32)   # coarse SHARED exploration map
        self.touched = np.zeros((self.W, self.W), dtype=bool)
        # Each drone localizes against its OWN fine map (single-drone SLAM is robust; a shared fine
        # map couples drones and makes multi-robot localization unstable). The coarse map stays shared.
        self.fine_occ = {d: np.zeros((self.Wf, self.Wf), dtype=np.float32) for d in drones}
        self.lf = {d: np.zeros((self.Wf, self.Wf), dtype=np.float32) for d in drones}

        coords = (np.arange(self.W) + 0.5) * self.res + self.ox
        X, Y = np.meshgrid(coords, coords)
        fp = list(self.get_parameter("footprint").value)
        if fp and any(abs(v) > 1e-6 for v in fp):
            xmin, xmax, ymin, ymax = fp
            self.interior = (X >= xmin) & (X <= xmax) & (Y >= ymin) & (Y <= ymax)
        else:
            self.interior = np.ones((self.W, self.W), dtype=bool)

        self.odom: dict[str, tuple[float, float, float]] = {}
        self.last_odom: dict[str, tuple[float, float, float]] = {}
        self.est: dict[str, list[float]] = {}
        self.last_match = {d: 0.0 for d in drones}

        w = float(self.get_parameter("csm_xy").value)
        st = float(self.get_parameter("csm_xy_step").value)
        offs = np.arange(-w, w + 1e-9, st)
        gx, gy = np.meshgrid(offs, offs)
        self.off_x = gx.ravel().astype(np.float32)
        self.off_y = gy.ravel().astype(np.float32)
        yw = float(self.get_parameter("csm_yaw").value)
        yst = float(self.get_parameter("csm_yaw_step").value)
        self.off_yaw = np.arange(-yw, yw + 1e-9, yst).astype(np.float32)
        self.yaw_w = yw
        # Odometry-prior penalty: candidates farther from the prediction (offset 0) are penalised, so
        # an ambiguous (flat) match keeps the odometry estimate instead of drifting to an arbitrary
        # cell. Normalised by the window so the penalty is ~prior_w*npoints at the window edge.
        self.xy_pen_base = ((self.off_x ** 2 + self.off_y ** 2) / (w * w + 1e-9)).astype(np.float32)
        self.match_dt = 1.0 / float(self.get_parameter("match_rate").value)
        self.gate = float(self.get_parameter("csm_gate").value)
        self.min_map_cells = int(self.get_parameter("min_map_cells").value)
        self.max_step = float(self.get_parameter("max_step").value)
        self.max_dyaw = float(self.get_parameter("max_dyaw").value)
        self.gain = float(self.get_parameter("csm_gain").value)
        self.prior_w = float(self.get_parameter("csm_prior").value)

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGrid, "/map", latched)
        self.cov_pub = self.create_publisher(Float32, "/swarm/coverage", 10)
        self.pose_pub = {d: self.create_publisher(PoseStamped, f"/{d}/pose", 10) for d in drones}

        sensor_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        for d in drones:
            self.create_subscription(PoseStamped, f"/{d}/odom", self._odom_cb(d), 10)
            self.create_subscription(LaserScan, f"/{d}/scan", self._scan_cb(d), sensor_qos)
        self.create_timer(1.0 / float(self.get_parameter("publish_rate").value), self._publish_map)
        self.create_timer(0.2, self._rebuild_lf)
        self.get_logger().info(
            f"SLAM: map {self.W}x{self.W}@{self.res}m, match {self.Wf}x{self.Wf}@{self.mres}m, drones={drones}")

    def _odom_cb(self, name):
        def cb(m: PoseStamped):
            self.odom[name] = (m.pose.position.x, m.pose.position.y, _yaw(m.pose.orientation))
        return cb

    def _scan_cb(self, name):
        def cb(scan: LaserScan):
            if name not in self.odom:
                return
            od = self.odom[name]
            if name not in self.est:
                self.est[name] = [od[0], od[1], od[2]]
                self.last_odom[name] = od
                return
            if len(self.est) < len(self.drones):
                return
            now = self.get_clock().now().nanoseconds * 1e-9
            if now - self.last_match[name] < self.match_dt:
                return
            self.last_match[name] = now
            self._predict(name, od)
            bx, by = self._scan_points(scan)
            if bx.size >= 8:
                self._scan_match(name, bx, by)
            self._integrate(name, scan)
            e = self.est[name]
            p = PoseStamped()
            p.header.frame_id = "map"
            p.pose.position.x, p.pose.position.y, p.pose.position.z = e[0], e[1], 1.0
            p.pose.orientation.z = math.sin(e[2] / 2); p.pose.orientation.w = math.cos(e[2] / 2)
            self.pose_pub[name].publish(p)
        return cb

    def _predict(self, name, od):
        lx, ly, lyaw = self.last_odom[name]
        ox, oy, oyaw = od
        self.last_odom[name] = od
        cl, sl = math.cos(-lyaw), math.sin(-lyaw)
        ldx = cl * (ox - lx) - sl * (oy - ly)
        ldy = sl * (ox - lx) + cl * (oy - ly)
        dyaw = oyaw - lyaw
        e = self.est[name]
        ce, se = math.cos(e[2]), math.sin(e[2])
        e[0] += ce * ldx - se * ldy
        e[1] += se * ldx + ce * ldy
        e[2] += dyaw

    def _scan_points(self, scan: LaserScan):
        n = len(scan.ranges)
        ang = scan.angle_min + np.arange(n, dtype=np.float32) * scan.angle_increment
        r = np.asarray(scan.ranges, dtype=np.float32)
        hit = np.isfinite(r) & (r < scan.range_max * 0.995) & (r > scan.range_min)
        r = r[hit]; ang = ang[hit]
        if r.size > 100:
            idx = np.linspace(0, r.size - 1, 100).astype(int)
            r = r[idx]; ang = ang[idx]
        return (r * np.cos(ang)).astype(np.float32), (r * np.sin(ang)).astype(np.float32)

    def _scan_match(self, name, bx, by):
        e = self.est[name]
        lf = self.lf[name]
        if int((self.fine_occ[name] > 1.5).sum()) < self.min_map_cells:
            return                        # map too sparse to match reliably -> trust odometry
        best = (0.0, e[0], e[1], e[2])      # (raw match score, x, y, yaw)
        best_scored = -1e18
        ox_cand = e[0] + self.off_x
        oy_cand = e[1] + self.off_y
        pen_xy = self.prior_w * bx.size * self.xy_pen_base
        for dyaw in self.off_yaw:
            yaw = e[2] + float(dyaw)
            c, s = math.cos(yaw), math.sin(yaw)
            rx = bx * c - by * s
            ry = bx * s + by * c
            wx = ox_cand[:, None] + rx[None, :]
            wy = oy_cand[:, None] + ry[None, :]
            cx = ((wx - self.ox) / self.mres).astype(np.int32)
            cy = ((wy - self.oy) / self.mres).astype(np.int32)
            inb = (cx >= 0) & (cx < self.Wf) & (cy >= 0) & (cy < self.Wf)
            np.clip(cx, 0, self.Wf - 1, out=cx)
            np.clip(cy, 0, self.Wf - 1, out=cy)
            raw = np.where(inb, lf[cy, cx], 0.0).sum(axis=1)
            yaw_pen = self.prior_w * bx.size * (float(dyaw) / (self.yaw_w + 1e-9)) ** 2
            scored = raw - pen_xy - yaw_pen          # odometry prior: prefer the prediction on ties
            k = int(np.argmax(scored))
            if scored[k] > best_scored:
                best_scored = float(scored[k])
                best = (float(raw[k]), float(ox_cand[k]), float(oy_cand[k]), yaw)
        # Accept only if enough scan points landed on known walls (else trust odometry). Apply a
        # fraction (gain) of the correction, capped by a trust region, so one ambiguous match can't
        # hijack the estimate; consistent matches still accumulate to track the true pose.
        if best[0] >= self.gate * bx.size:
            dx, dy = best[1] - e[0], best[2] - e[1]
            d = math.hypot(dx, dy)
            if d > self.max_step:
                f = self.max_step / d
                dx, dy = dx * f, dy * f
            dyaw = max(-self.max_dyaw, min(self.max_dyaw, best[3] - e[2]))
            e[0] += self.gain * dx
            e[1] += self.gain * dy
            e[2] += self.gain * dyaw

    def _integrate(self, name, scan: LaserScan):
        px, py, yaw = self.est[name]
        n = len(scan.ranges)
        if n == 0:
            return
        angles = yaw + scan.angle_min + np.arange(n, dtype=np.float32) * scan.angle_increment
        r = np.asarray(scan.ranges, dtype=np.float32)
        rmax = float(scan.range_max)
        finite = np.isfinite(r)
        hit = finite & (r < rmax * 0.995)
        r = np.where(finite, np.clip(r, 0.0, rmax), rmax).astype(np.float32)
        others = [(self.est[o][0], self.est[o][1]) for o in self.est if o != name]
        if others:
            ex = px + r * np.cos(angles); ey = py + r * np.sin(angles)
            dmin = np.full(n, np.inf, dtype=np.float32)
            for oxx, oyy in others:
                np.minimum(dmin, np.hypot(ex - oxx, ey - oyy), out=dmin)
            masked = dmin < self.mask_r
            hit = hit & ~masked
            r = np.where(masked, np.maximum(r - self.mask_r, 0.0), r).astype(np.float32)

        step = self.res * 0.5
        maxk = int(np.ceil(rmax / step)) + 1
        D = (np.arange(maxk, dtype=np.float32) * step)[None, :]
        cosA, sinA = np.cos(angles)[:, None], np.sin(angles)[:, None]
        X = px + D * cosA; Y = py + D * sinA
        freemask = D < (r[:, None] - step)
        cx = ((X - self.ox) / self.res).astype(np.int32)
        cy = ((Y - self.oy) / self.res).astype(np.int32)
        inb = (cx >= 0) & (cx < self.W) & (cy >= 0) & (cy < self.W) & freemask
        self._apply(cy[inb], cx[inb], L_FREE)

        hx = px + r * np.cos(angles); hy = py + r * np.sin(angles)
        ocx = ((hx - self.ox) / self.res).astype(np.int32)
        ocy = ((hy - self.oy) / self.res).astype(np.int32)
        ok = hit & (ocx >= 0) & (ocx < self.W) & (ocy >= 0) & (ocy < self.W)
        self._apply(ocy[ok], ocx[ok], L_OCC)
        # fine wall-hit accumulator (for matching)
        fx = ((hx - self.ox) / self.mres).astype(np.int32)
        fy = ((hy - self.oy) / self.mres).astype(np.int32)
        okf = hit & (fx >= 0) & (fx < self.Wf) & (fy >= 0) & (fy < self.Wf)
        if np.any(okf):
            np.add.at(self.fine_occ[name], (fy[okf], fx[okf]), 1.0)

    def _apply(self, rows, cols, delta):
        if rows.size == 0:
            return
        keep = self.interior[rows, cols]
        if delta < 0:
            keep &= self.logodds[rows, cols] < WALL_LOCK
        rows, cols = rows[keep], cols[keep]
        if rows.size == 0:
            return
        np.add.at(self.logodds, (rows, cols), delta)
        self.touched[rows, cols] = True
        np.clip(self.logodds, L_MIN, L_MAX, out=self.logodds)

    def _rebuild_lf(self):
        for name in self.drones:
            fo = self.fine_occ[name]
            fo *= 0.99                              # slowly forget stray hits; walls stay saturated
            np.clip(fo, 0.0, 30.0, out=fo)
            lf = (fo > 1.5).astype(np.float32)
            for _ in range(3):                      # decaying dilation -> smooth basin of attraction
                sh = np.zeros_like(lf)
                sh[:-1, :] = np.maximum(sh[:-1, :], lf[1:, :])
                sh[1:, :] = np.maximum(sh[1:, :], lf[:-1, :])
                sh[:, :-1] = np.maximum(sh[:, :-1], lf[:, 1:])
                sh[:, 1:] = np.maximum(sh[:, 1:], lf[:, :-1])
                lf = np.maximum(lf, sh * 0.65)
            self.lf[name] = lf

    def _publish_map(self):
        data = np.full((self.W, self.W), -1, dtype=np.int8)
        free = self.touched & (self.logodds <= L_THRESH) & self.interior
        occ = self.touched & (self.logodds > L_THRESH) & self.interior
        data[free] = 0; data[occ] = 100
        data[~self.interior] = 100
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.info.resolution = self.res
        msg.info.width = self.W; msg.info.height = self.W
        msg.info.origin.position.x = self.ox; msg.info.origin.position.y = self.oy
        msg.info.origin.orientation.w = 1.0
        msg.data = data.reshape(-1).tolist()
        self.map_pub.publish(msg)
        interior_n = max(1, int(self.interior.sum()))
        self.cov_pub.publish(Float32(data=float((self.touched & self.interior).sum()) / interior_n * 100.0))


def main() -> None:
    rclpy.init()
    node = SlamNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
