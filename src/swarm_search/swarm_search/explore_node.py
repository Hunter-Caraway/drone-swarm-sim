"""Frontier-based multi-robot exploration + local control.

The swarm-search algorithm, in one node:

  1. Frontier detection  - on the shared /map, a frontier is a known-free cell touching unknown
                           space. Frontier cells are clustered; each cluster's centroid is a goal.
  2. Assignment          - goals are handed out greedily so drones spread out (nearest pairs first,
                           with stickiness so a drone keeps its goal until reached or stale).
  3. Local control       - a potential field drives each drone to its goal: attraction to the goal,
                           repulsion from lidar hits (obstacle avoidance) and from the other drones
                           (keeps the swarm spread). No yaw, so everything is in world axes.

Publishes /<name>/cmd_vel (geometry_msgs/Twist) and /swarm/markers (RViz: drones, frontier cells,
cluster centroids, and each drone's assigned goal).
"""
from __future__ import annotations

import json
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

from swarm_search.dstar_lite import DStarLite

# Distinct colours per drone (r, g, b).
PALETTE = [(1.0, 0.85, 0.1), (0.1, 0.6, 1.0), (0.3, 1.0, 0.4),
           (1.0, 0.4, 0.8), (0.9, 0.5, 0.2), (0.6, 0.6, 1.0)]


class ExploreNode(Node):
    def __init__(self) -> None:
        super().__init__("explore_node")
        self.declare_parameter("drones", ["uav_1", "uav_2", "uav_3"])
        self.declare_parameter("max_speed", 1.5)
        self.declare_parameter("goal_tol", 0.9)
        self.declare_parameter("obstacle_dist", 2.5)
        self.declare_parameter("separation_dist", 2.5)
        self.declare_parameter("min_cluster_cells", 2)
        # Assignment weights: reward big frontiers (info-gain), penalise picking a target close to one
        # another drone already claimed (dispersion -> drones spread to distinct regions, less overlap).
        self.declare_parameter("gain_weight", 0.6)
        self.declare_parameter("dispersion_weight", 9.0)
        self.declare_parameter("dispersion_scale", 9.0)
        # Extra D* cost to route a path through an unknown cell: keeps drones on known-free routes
        # (corridors/doorways) instead of shortcutting through unmapped walls.
        self.declare_parameter("unknown_cost", 2.5)
        # Room-claiming: segment revealed free-space into rooms (erode to pinch doorways, then label)
        # and give at most one drone per room — drones peel off to the next unclaimed room.
        self.declare_parameter("room_erode_iters", 3)
        self.declare_parameter("min_room_cells", 12)
        self.declare_parameter("room_penalty", 14.0)   # cost added for a frontier in a claimed room
        self.drones = list(self.get_parameter("drones").value)
        self.vmax = float(self.get_parameter("max_speed").value)
        self.goal_tol = float(self.get_parameter("goal_tol").value)
        self.d_obs = float(self.get_parameter("obstacle_dist").value)
        self.d_sep = float(self.get_parameter("separation_dist").value)
        self.min_cluster = int(self.get_parameter("min_cluster_cells").value)
        self.gain_w = float(self.get_parameter("gain_weight").value)
        self.disp_w = float(self.get_parameter("dispersion_weight").value)
        self.disp_scale = float(self.get_parameter("dispersion_scale").value)
        self.unknown_cost = float(self.get_parameter("unknown_cost").value)
        self.erode_iters = int(self.get_parameter("room_erode_iters").value)
        self.min_room_cells = int(self.get_parameter("min_room_cells").value)
        self.room_penalty = float(self.get_parameter("room_penalty").value)

        self.grid: np.ndarray | None = None
        self.meta = None  # (res, w, h, ox, oy)
        self.pose: dict[str, tuple[float, float]] = {}
        self.scan: dict[str, LaserScan] = {}
        self.goal: dict[str, tuple[float, float] | None] = {d: None for d in self.drones}
        self.path: dict[str, list[tuple[float, float]]] = {d: [] for d in self.drones}
        self.planner: dict[str, DStarLite | None] = {d: None for d in self.drones}
        self.planner_goal: dict[str, tuple | None] = {d: None for d in self.drones}
        self._prev_blocked: np.ndarray | None = None
        self._prev_cost: np.ndarray | None = None
        self.centroids: list[tuple[float, float]] = []
        self.centroid_sizes: list[int] = []
        self.frontier_pts: list[tuple[float, float]] = []
        self._done_logged = False

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, "/map", self._on_map, latched)
        sensor_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.cmd = {}
        for d in self.drones:
            self.create_subscription(PoseStamped, f"/{d}/pose", self._pose_cb(d), 10)
            self.create_subscription(LaserScan, f"/{d}/scan", self._scan_cb(d), sensor_qos)
            self.cmd[d] = self.create_publisher(Twist, f"/{d}/cmd_vel", 10)
        self.markers = self.create_publisher(MarkerArray, "/swarm/markers", 10)
        self.state_pub = self.create_publisher(String, "/swarm/state", 10)

        self.create_timer(0.5, self._plan)      # 2 Hz: frontiers + assignment
        self.create_timer(0.1, self._control)   # 10 Hz: drive toward goals
        self.create_timer(0.25, self._viz)
        self.get_logger().info(f"explore: drones={self.drones}")

    # ---- inputs ----
    def _pose_cb(self, d):
        def cb(m: PoseStamped):
            self.pose[d] = (m.pose.position.x, m.pose.position.y)
        return cb

    def _scan_cb(self, d):
        def cb(m: LaserScan):
            self.scan[d] = m
        return cb

    def _on_map(self, m: OccupancyGrid):
        self.meta = (m.info.resolution, m.info.width, m.info.height,
                     m.info.origin.position.x, m.info.origin.position.y)
        self.grid = np.asarray(m.data, dtype=np.int8).reshape(m.info.height, m.info.width)

    def _cell_to_world(self, r, c):
        res, _, _, ox, oy = self.meta
        return (ox + (c + 0.5) * res, oy + (r + 0.5) * res)

    def _world_to_cell(self, x, y):
        res, w, h, ox, oy = self.meta
        c = int((x - ox) / res)
        r = int((y - oy) / res)
        return (min(max(r, 0), h - 1), min(max(c, 0), w - 1))

    # ---- 1 + 2: frontiers and assignment ----
    def _plan(self):
        if self.grid is None:
            return
        cells = frontier_cells(self.grid)
        self.frontier_pts = [self._cell_to_world(r, c) for r, c in cells]

        clusters = _cluster(cells)
        cents = []
        for comp in clusters:
            if len(comp) < self.min_cluster:
                continue
            rs = sum(p[0] for p in comp) / len(comp)
            cs = sum(p[1] for p in comp) / len(comp)
            cents.append((self._cell_to_world(rs, cs), len(comp)))
        cents.sort(key=lambda x: -x[1])              # biggest frontiers first
        self.centroids = [c for c, _ in cents[:24]]
        self.centroid_sizes = [s for _, s in cents[:24]]

        if not self.centroids:
            for d in self.drones:
                self.goal[d] = None
                self.path[d] = []
            if not self._done_logged and self.pose:
                self.get_logger().info("no frontiers left — area explored")
                self._done_logged = True
            return
        self._done_logged = False
        self._assign()
        self._plan_paths()

    # ---- D* Lite path planning on the occupancy grid (routes around walls, prefers known space) ----
    def _nav_grids(self):
        """(blocked, cost): occupied cells inflated by one ring are impassable; unknown cells are
        traversable but carry an extra entry cost so paths prefer known-free routes (doorways)."""
        occ = self.grid == 100
        b = occ.copy()
        b[:-1, :] |= occ[1:, :]
        b[1:, :] |= occ[:-1, :]
        b[:, :-1] |= occ[:, 1:]
        b[:, 1:] |= occ[:, :-1]
        cost = np.where(self.grid == -1, self.unknown_cost, 0.0).astype(np.float32)
        return b, cost

    def _plan_paths(self):
        """Per-drone D* Lite: build a planner when the goal changes, else repair it incrementally as
        the drone moves and the revealed map changes."""
        blocked, cost = self._nav_grids()
        if self._prev_blocked is None:
            changed = []
        else:
            diff = (blocked != self._prev_blocked) | (cost != self._prev_cost)
            changed = [tuple(x) for x in np.argwhere(diff)]
        for d in self.drones:
            p = self.pose.get(d)
            g = self.goal.get(d)
            if p is None or g is None:
                self.path[d] = []
                self.planner[d] = None
                self.planner_goal[d] = None
                continue
            start = self._world_to_cell(*p)
            goalc = self._world_to_cell(*g)
            pl = self.planner.get(d)
            if pl is None or self.planner_goal.get(d) != goalc:
                pl = DStarLite(blocked, start, goalc, cost)   # new goal -> fresh search
                self.planner[d] = pl
                self.planner_goal[d] = goalc
            else:
                pl.update_start(start)                         # robot moved
                if changed:
                    pl.set_blocked(blocked, changed, cost)     # map/cost changed -> incremental repair
            pl.compute()
            cells = pl.extract_path()
            self.path[d] = [self._cell_to_world(r, c) for r, c in cells] if cells else [g]
        self._prev_blocked = blocked
        self._prev_cost = cost

    def _carrot(self, d, p):
        """Look-ahead target along the planned path (routes around walls); falls back to the goal."""
        wps = self.path.get(d) or ([self.goal[d]] if self.goal.get(d) else [])
        if not wps:
            return None
        i0 = min(range(len(wps)), key=lambda i: math.dist(p, wps[i]))
        return wps[min(i0 + 3, len(wps) - 1)]

    def _segment_rooms(self):
        """Segment the revealed free-space into rooms: erode the free mask to pinch off narrow
        doorways, then 4-connected label the cores. Returns a list of room centroids (world)."""
        free = self.grid == 0
        er = free
        for _ in range(self.erode_iters):
            e = er.copy()
            e[:-1, :] &= er[1:, :]
            e[1:, :] &= er[:-1, :]
            e[:, :-1] &= er[:, 1:]
            e[:, 1:] &= er[:, :-1]
            er = e
        H, W = er.shape
        labels = np.zeros((H, W), dtype=np.int32)
        rooms = []
        rid = 0
        for r0 in range(H):
            for c0 in range(W):
                if not er[r0, c0] or labels[r0, c0]:
                    continue
                rid += 1
                stack = [(r0, c0)]
                labels[r0, c0] = rid
                comp = []
                while stack:
                    r, c = stack.pop()
                    comp.append((r, c))
                    for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                        nr, nc = r + dr, c + dc
                        if 0 <= nr < H and 0 <= nc < W and er[nr, nc] and not labels[nr, nc]:
                            labels[nr, nc] = rid
                            stack.append((nr, nc))
                if len(comp) >= self.min_room_cells:
                    rr = sum(p[0] for p in comp) / len(comp)
                    cc = sum(p[1] for p in comp) / len(comp)
                    rooms.append(self._cell_to_world(rr, cc))
        return rooms

    def _assign(self):
        """Room-aware frontier assignment. For each (drone, frontier) the score is
            travel_cost - gain_weight*sqrt(size) + dispersion_penalty + room_penalty
        where room_penalty applies when that frontier's room is already claimed by another drone.
        The room penalty yields one-drone-per-room (the "chain": a drone enters a room, the next drone
        takes the next room) when rooms are plentiful, while the distance/gain terms keep every drone
        productive — no clumping — when drones outnumber rooms. Hysteresis keeps a drone on its
        current target while it is still valid."""
        cents, sizes = self.centroids, self.centroid_sizes
        rooms = self._segment_rooms()
        owner = [(_nearest(c, rooms) if rooms else -1) for c in cents]   # room index per frontier
        drones = [d for d in self.drones if self.pose.get(d) is not None]
        claimed: set[int] = set()
        claimed_rooms: set[int] = set()
        assigned: dict[str, int] = {}

        def claim(d, j):
            assigned[d] = j
            claimed.add(j)
            if owner[j] >= 0:
                claimed_rooms.add(owner[j])

        for d in drones:                       # hysteresis
            g = self.goal.get(d)
            if g is None:
                continue
            j = _nearest(g, cents)
            if (j is not None and j not in claimed and math.dist(g, cents[j]) < 2.0
                    and math.dist(self.pose[d], cents[j]) > self.goal_tol):
                claim(d, j)

        remaining = [d for d in drones if d not in assigned]
        while remaining and len(claimed) < len(cents):
            best = None
            for d in remaining:
                px, py = self.pose[d]
                for j in range(len(cents)):
                    if j in claimed:
                        continue
                    dist = math.hypot(cents[j][0] - px, cents[j][1] - py)
                    gain = self.gain_w * math.sqrt(sizes[j])
                    disp = 0.0
                    if claimed:
                        near = min(math.dist(cents[j], cents[k]) for k in claimed)
                        disp = self.disp_w * math.exp(-near / self.disp_scale)
                    room_pen = (self.room_penalty
                                if (owner[j] >= 0 and owner[j] in claimed_rooms) else 0.0)
                    score = dist - gain + disp + room_pen
                    if best is None or score < best[0]:
                        best = (score, d, j)
            _, d, j = best
            claim(d, j)
            remaining.remove(d)

        for d in remaining:                    # fewer frontiers than drones: share the nearest
            j = _nearest(self.pose[d], cents)
            if j is not None:
                assigned[d] = j

        for d in self.drones:
            self.goal[d] = cents[assigned[d]] if d in assigned else None

    # ---- 3: potential-field control ----
    def _control(self):
        for d in self.drones:
            p = self.pose.get(d)
            tw = Twist()
            if p is None:
                self.cmd[d].publish(tw)
                continue
            g = self.goal.get(d)
            vx = vy = 0.0
            if g is not None:
                gd = math.hypot(g[0] - p[0], g[1] - p[1])
                if gd < self.goal_tol:
                    self.goal[d] = None          # reached → reassign next plan tick
                    self.path[d] = []
                else:
                    carrot = self._carrot(d, p) or g      # waypoint along the A* path
                    cdx, cdy = carrot[0] - p[0], carrot[1] - p[1]
                    cdist = math.hypot(cdx, cdy) or 1e-6
                    ax, ay = cdx / cdist, cdy / cdist         # attraction to the carrot
                    rx, ry = self._obstacle_repulsion(d)      # lidar avoidance
                    sx, sy = self._separation(d, p)           # keep off other drones
                    vx, vy = ax + rx + sx, ay + ry + sy
                    # Escape shallow local minima: nudge sideways if nearly stalled.
                    sp = math.hypot(vx, vy)
                    if sp < 0.25:
                        vx += -ay * 0.6
                        vy += ax * 0.6
                        sp = math.hypot(vx, vy)
                    if sp > 1e-6:
                        scale = min(self.vmax, self.vmax * min(1.0, gd / 2.0)) / sp
                        vx, vy = vx * scale, vy * scale
            tw.linear.x, tw.linear.y = float(vx), float(vy)
            self.cmd[d].publish(tw)

    def _obstacle_repulsion(self, d):
        s = self.scan.get(d)
        if s is None:
            return 0.0, 0.0
        r = np.asarray(s.ranges, dtype=np.float32)
        n = len(r)
        if n == 0:
            return 0.0, 0.0
        ang = s.angle_min + np.arange(n) * s.angle_increment
        m = np.isfinite(r) & (r < self.d_obs) & (r > s.range_min)
        if not np.any(m):
            return 0.0, 0.0
        w = (1.0 / r[m] - 1.0 / self.d_obs)                  # stronger when closer
        rx = -np.sum(w * np.cos(ang[m]))
        ry = -np.sum(w * np.sin(ang[m]))
        k = 0.9 / max(1, np.count_nonzero(m))
        return float(rx * k), float(ry * k)

    def _separation(self, d, p):
        sx = sy = 0.0
        for other, q in self.pose.items():
            if other == d:
                continue
            dx, dy = p[0] - q[0], p[1] - q[1]
            dd = math.hypot(dx, dy)
            if 1e-3 < dd < self.d_sep:
                w = (1.0 / dd - 1.0 / self.d_sep) * 0.8
                sx += w * dx / dd
                sy += w * dy / dd
        return sx, sy

    # ---- RViz ----
    def _viz(self):
        arr = MarkerArray()
        now = self.get_clock().now().to_msg()

        def base(ns, mid, mtype):
            mk = Marker()
            mk.header.frame_id = "map"
            mk.header.stamp = now
            mk.ns, mk.id, mk.type, mk.action = ns, mid, mtype, Marker.ADD
            mk.pose.orientation.w = 1.0
            return mk

        # frontier cells (cyan points)
        fp = base("frontier", 0, Marker.POINTS)
        fp.scale.x = fp.scale.y = 0.25
        fp.color = ColorRGBA(r=0.1, g=0.9, b=0.9, a=0.8)
        fp.points = [Point(x=x, y=y, z=0.1) for x, y in self.frontier_pts]
        arr.markers.append(fp)

        # cluster centroids (white spheres)
        cs = base("centroids", 0, Marker.SPHERE_LIST)
        cs.scale.x = cs.scale.y = cs.scale.z = 0.7
        cs.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=0.9)
        cs.points = [Point(x=x, y=y, z=0.2) for x, y in self.centroids]
        arr.markers.append(cs)

        for i, d in enumerate(self.drones):
            col = PALETTE[i % len(PALETTE)]
            p = self.pose.get(d)
            if p is None:
                continue
            dm = base("drones", i, Marker.CYLINDER)
            dm.pose.position.x, dm.pose.position.y, dm.pose.position.z = p[0], p[1], 1.0
            dm.scale.x = dm.scale.y = 1.0
            dm.scale.z = 0.3
            dm.color = ColorRGBA(r=col[0], g=col[1], b=col[2], a=1.0)
            arr.markers.append(dm)

            line = base("path", i, Marker.LINE_STRIP)
            line.scale.x = 0.12
            line.color = ColorRGBA(r=col[0], g=col[1], b=col[2], a=0.9)
            wps = self.path.get(d) or []
            line.points = [Point(x=p[0], y=p[1], z=0.3)] + [Point(x=x, y=y, z=0.3) for x, y in wps]
            arr.markers.append(line)
        self.markers.publish(arr)
        self._publish_state()

    def _publish_state(self):
        rnd = lambda v: round(float(v), 2)
        state = {
            "drones": [{"name": d, "pos": [rnd(p[0]), rnd(p[1])],
                        "goal": ([rnd(self.goal[d][0]), rnd(self.goal[d][1])]
                                 if self.goal.get(d) else None),
                        "path": [[rnd(x), rnd(y)] for x, y in (self.path.get(d) or [])]}
                       for i, d in enumerate(self.drones) for p in [self.pose.get(d)] if p],
            "frontiers": [[rnd(x), rnd(y)] for x, y in self.frontier_pts],
            "centroids": [[rnd(x), rnd(y)] for x, y in self.centroids],
            "done": self._done_logged,
        }
        self.state_pub.publish(String(data=json.dumps(state)))


def frontier_cells(grid) -> set:
    """Frontier cells of an occupancy grid: known-free (0) cells with a 4-neighbour that is
    unknown (-1). Returns a set of (row, col)."""
    free = grid == 0
    unknown = grid == -1
    nbr = np.zeros_like(unknown)
    nbr[:-1, :] |= unknown[1:, :]
    nbr[1:, :] |= unknown[:-1, :]
    nbr[:, :-1] |= unknown[:, 1:]
    nbr[:, 1:] |= unknown[:, :-1]
    rows, cols = np.where(free & nbr)
    return set(zip(rows.tolist(), cols.tolist()))


def _cluster(cells: set) -> list:
    seen, out = set(), []
    nbrs = ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1))
    for start in cells:
        if start in seen:
            continue
        stack, comp = [start], []
        seen.add(start)
        while stack:
            r, c = stack.pop()
            comp.append((r, c))
            for dr, dc in nbrs:
                nb = (r + dr, c + dc)
                if nb in cells and nb not in seen:
                    seen.add(nb)
                    stack.append(nb)
        out.append(comp)
    return out


def _nearest(pt, pts):
    if not pts:
        return None
    return min(range(len(pts)), key=lambda i: math.dist(pt, pts[i]))


def main() -> None:
    rclpy.init()
    node = ExploreNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
