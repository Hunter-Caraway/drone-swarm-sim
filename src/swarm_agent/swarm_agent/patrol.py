"""PROTOTYPE patrol geometry and path following (sim only). No ROS, no simulator access (AGENTS rule 3a).

Inputs are declared mission geometry (the patrol plan and the geofence) and the vehicle's own pose estimate. Frame: `map` ENU, z = AGL.
A route is an open lead-in followed by a closed loop that repeats. All defaults are [ENG].
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, List, Sequence, Tuple

import yaml
from swarm_safety import rules

Vec3 = Tuple[float, float, float]
ROLES = ("leader", "scout")
FENCE_INSET_M = 5.0          # [ENG] planned points keep this far inside the fence (the gate's own inset is 2 m)
SAMPLE_M = 0.25              # [ENG] path sampling pitch (progress search, validation)
ORBIT_SEGMENTS = 72


class PlanError(ValueError):
    pass


@dataclass(frozen=True)
class VehiclePlan:
    vehicle_id: str
    role: str
    start_delay_s: float
    takeoff_alt_m: float
    patrol_alt_m: float
    pattern: dict


@dataclass(frozen=True)
class Plan:
    lookahead_m: float
    vehicles: Dict[str, VehiclePlan]


def parse_plan(doc: dict) -> Plan:
    try:
        vehicles = {vid: VehiclePlan(vid, v["role"], float(v["start_delay_s"]), float(v["takeoff_alt_m"]),
                                     float(v["patrol_alt_m"]), dict(v["pattern"])) for vid, v in doc["vehicles"].items()}
        plan = Plan(float(doc["lookahead_m"]), vehicles)
    except (KeyError, TypeError, AttributeError) as e:
        raise PlanError(f"malformed patrol plan: {e!r}")
    if not 0.0 < plan.lookahead_m <= 5.0:
        raise PlanError(f"lookahead_m {plan.lookahead_m} outside (0, 5]")
    for v in plan.vehicles.values():
        if v.role not in ROLES:
            raise PlanError(f"{v.vehicle_id}: role must be one of {ROLES}")
        loop_points(v)
    return plan


def load_plan(path: str) -> Plan:
    with open(path) as f:
        return parse_plan(yaml.safe_load(f))


def load_fence(boundary_yaml: str) -> rules.Config:
    """Gate rule Config carrying the geofence of boundary.yaml (a fence, not world truth)."""
    with open(boundary_yaml) as f:
        b = yaml.safe_load(f)
    return rules.Config(r_bound_m=float(b["r_bound_m"]), district_polygon=[tuple(map(float, p)) for p in b["district_polygon"]])


def loop_points(v: VehiclePlan) -> List[Vec3]:
    """Vertices of the closed patrol loop at patrol altitude (the last vertex connects back to the first)."""
    p, z = v.pattern, v.patrol_alt_m
    kind = p.get("type")
    if kind == "orbit":
        (cx, cy), r = p["center"], float(p["radius_m"])
        if r <= 0.0:
            raise PlanError(f"{v.vehicle_id}: orbit radius must be positive")
        return [(cx + r * math.cos(2 * math.pi * k / ORBIT_SEGMENTS), cy + r * math.sin(2 * math.pi * k / ORBIT_SEGMENTS), z)
                for k in range(ORBIT_SEGMENTS)]            # counter-clockwise
    if kind == "lawnmower":
        (x0, x1), (y0, y1), lane = p["x"], p["y"], float(p["lane_m"])
        if not (x1 > x0 and y1 > y0 and lane > 0.0):
            raise PlanError(f"{v.vehicle_id}: lawnmower needs x[0]<x[1], y[0]<y[1], lane_m>0")
        n = int(math.floor((x1 - x0) / lane + 1e-9)) + 1
        pts: List[Vec3] = []
        for i in range(n):
            x = x0 + i * lane
            a, b = (y0, y1) if i % 2 == 0 else (y1, y0)
            pts += [(x, a, z), (x, b, z)]
        if n % 2:                                          # odd lane count ends at the far side: come back down first
            pts.append((pts[-1][0], y0, z))
        return pts
    raise PlanError(f"{v.vehicle_id}: unknown pattern type {kind!r}")


def _nearest_on_loop(loop: Sequence[Vec3], x: float, y: float) -> Tuple[int, Vec3]:
    """(segment index, point) of the loop horizontally nearest to (x, y)."""
    best = None
    for i, a in enumerate(loop):
        b = loop[(i + 1) % len(loop)]
        dx, dy = b[0] - a[0], b[1] - a[1]
        l2 = dx * dx + dy * dy
        t = 0.0 if l2 == 0 else max(0.0, min(1.0, ((x - a[0]) * dx + (y - a[1]) * dy) / l2))
        q = (a[0] + t * dx, a[1] + t * dy, a[2])
        d = math.hypot(x - q[0], y - q[1])
        if best is None or d < best[0]:
            best = (d, i, q)
    return best[1], best[2]


def build_route(v: VehiclePlan, start: Vec3, climb_first: bool = False) -> Tuple[List[Vec3], List[Vec3]]:
    """(lead, loop) from the vehicle's own estimated position. The loop is rotated to begin where the lead ends.

    Initial transit: horizontal at the current (takeoff) altitude, then change altitude over the loop entry, inside the own sector.
    Rejoin after a manual excursion (`climb_first`): change to patrol altitude in place, then fly horizontally to the loop.
    """
    loop = loop_points(v)
    i, entry = _nearest_on_loop(loop, start[0], start[1])
    rotated = [entry] + loop[i + 1:] + loop[:i + 1]
    rotated = [p for k, p in enumerate(rotated) if k == 0 or math.dist(p, rotated[k - 1]) > 1e-6]
    mid = (start[0], start[1], v.patrol_alt_m) if climb_first else (entry[0], entry[1], start[2])
    return [tuple(start), mid, entry], rotated


class Polyline:
    def __init__(self, pts: Sequence[Vec3], closed: bool):
        self.pts = list(pts) + ([pts[0]] if closed else [])
        self.cum = [0.0]
        for a, b in zip(self.pts, self.pts[1:]):
            self.cum.append(self.cum[-1] + math.dist(a, b))
        self.length = self.cum[-1]

    def at(self, s: float) -> Vec3:
        s = max(0.0, min(s, self.length))
        for i in range(1, len(self.cum)):
            if s <= self.cum[i]:
                a, b, seg = self.pts[i - 1], self.pts[i], self.cum[i] - self.cum[i - 1]
                t = 0.0 if seg == 0 else (s - self.cum[i - 1]) / seg
                return tuple(a[k] + t * (b[k] - a[k]) for k in range(3))
        return self.pts[-1]

    def samples(self, step: float = SAMPLE_M) -> List[Vec3]:
        n = max(1, math.ceil(self.length / step))
        return [self.at(self.length * k / n) for k in range(n + 1)]


class PathFollower:
    """Carrot follower. Progress only moves forward and is taken from the vehicle's own position, so a vehicle that is held does not
    leave its setpoint behind. The returned setpoint is never farther than `lookahead` from the vehicle (bounds commanded speed)."""

    def __init__(self, lead: Sequence[Vec3], loop: Sequence[Vec3], lookahead: float):
        self.lead, self.loop = Polyline(lead, False), Polyline(loop, True)
        if self.loop.length <= 2.0 * lookahead:
            raise PlanError("patrol loop shorter than twice the lookahead")
        self.lookahead = lookahead
        self.s = 0.0                      # arc length: [0, lead) on the lead-in, then lead.length + distance flown along the loop

    @property
    def on_loop(self) -> bool:
        return self.s >= self.lead.length

    @property
    def laps(self) -> float:
        return max(0.0, self.s - self.lead.length) / self.loop.length

    def point(self, s: float) -> Vec3:
        if s < self.lead.length:
            return self.lead.at(s)
        return self.loop.at((s - self.lead.length) % self.loop.length)

    def update(self, pos: Vec3) -> Vec3:
        n = int(math.ceil(2.0 * self.lookahead / SAMPLE_M))
        candidates = [self.s + k * SAMPLE_M for k in range(n + 1)]
        self.s = min(candidates, key=lambda s: math.dist(pos, self.point(s)))
        c = self.point(self.s + self.lookahead)
        d = math.dist(pos, c)
        if d <= self.lookahead:
            return c
        return tuple(pos[k] + (c[k] - pos[k]) * self.lookahead / d for k in range(3))


def band(role: str, cfg: rules.Config) -> Tuple[float, float]:
    return cfg.leader_band if role == "leader" else cfg.scout_band


def route_errors(v: VehiclePlan, lead: Sequence[Vec3], loop: Sequence[Vec3], fence: rules.Config) -> List[str]:
    """Fence, band and ceiling check of a whole route. A rejoin may start outside them (the gate judges the actual setpoints), so the
    lead-in's first point is not judged."""
    lo, hi = band(v.role, fence)
    errors = []
    for name, pts in (("lead", Polyline(lead, False).samples()[1:]), ("loop", Polyline(loop, True).samples())):
        for p in pts:
            if not rules.inside_geofence(fence, p[0], p[1], FENCE_INSET_M):
                errors.append(f"{v.vehicle_id} {name}: ({p[0]:.1f},{p[1]:.1f}) closer than {FENCE_INSET_M} m to the geofence or outside it")
                break
        for p in pts:
            if not (lo - 1e-6 <= p[2] <= min(hi, fence.ceiling_agl_m) + 1e-6):
                errors.append(f"{v.vehicle_id} {name}: z {p[2]:.1f} outside {v.role} band [{lo:.0f},{hi:.0f}] m AGL")
                break
    return errors


def plan_errors(plan: Plan, starts: Dict[str, Tuple[float, float]], fence: rules.Config) -> List[str]:
    """Whole-plan check from the declared start points: every route in fence and band, and >= 8 m between any point of one vehicle's
    route (including its takeoff column) and any point of another's airborne route. Time is ignored, which is stricter, except that two
    takeoff columns are not compared with each other: the start delays keep those apart (see `column_errors`)."""
    errors, routes = [], {}
    for vid, v in plan.vehicles.items():
        sx, sy = starts[vid]
        lead, loop = build_route(v, (sx, sy, v.takeoff_alt_m))
        errors += route_errors(v, lead, loop, fence)
        routes[vid] = Polyline(lead, False).samples() + Polyline(loop, True).samples()
    ids = sorted(routes)
    for i, a in enumerate(ids):
        for b in ids[i + 1:]:
            d = min(math.dist(p, q) for p in routes[a] for q in routes[b])
            if d < fence.min_separation_m:
                errors.append(f"routes of {a} and {b} come within {d:.2f} m (< {fence.min_separation_m} m)")
    return errors + column_errors(plan, starts, routes, fence)


def column_errors(plan, starts, routes, fence) -> List[str]:
    """A later-starting vehicle's takeoff column must stay >= 8 m from every earlier vehicle's airborne route."""
    errors = []
    order = sorted(plan.vehicles.values(), key=lambda v: v.start_delay_s)
    for i, later in enumerate(order):
        sx, sy = starts[later.vehicle_id]
        column = Polyline([(sx, sy, 0.0), (sx, sy, later.takeoff_alt_m)], False).samples()
        for earlier in order[:i]:
            if earlier.start_delay_s >= later.start_delay_s:
                errors.append(f"{earlier.vehicle_id} and {later.vehicle_id} start together")
            d = min(math.dist(p, q) for p in column for q in routes[earlier.vehicle_id])
            if d < fence.min_separation_m:
                errors.append(f"takeoff column of {later.vehicle_id} comes within {d:.2f} m of {earlier.vehicle_id}")
    return errors
