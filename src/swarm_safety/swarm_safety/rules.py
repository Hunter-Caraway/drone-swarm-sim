"""REQ-SAF rule library: pure python, no ROS, no simulator access (REQ-TRUTH-1 / rule 3a).

Frame: `map` ENU metres. The terrain ground plane is z = 0 (REQ-W-8), so AGL == z.
Obstacles and unknown space come ONLY from an injected `ClearanceProvider` (map input, WP-11).

Basis tags: every default below is [ENG] or [OPEN] (doc 01 rule 3b); none is research-established
except where a REQ id in doc 01 §6 gives the number (50 m ceiling, 5 m clearance, bands, 8 m [OPEN]).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum
from typing import List, Optional, Protocol, Sequence, Tuple

Vec3 = Tuple[float, float, float]

# Phases / roles / loc states mirror swarm_interfaces enums (values duplicated to keep this module ROS-free;
# test_rules.py::test_enum_values_match_interfaces checks them against the generated msgs when available).
PHASE_TAKEOFF, PHASE_MISSION, PHASE_ROLE_TRANSITION, PHASE_RECOVERY, PHASE_LANDING = 0, 1, 2, 3, 4
ROLE_LEADER, ROLE_SCOUT = 0, 1
LOC_NOMINAL, LOC_DEGRADED, LOC_UNRELIABLE, LOC_RECOVERING = 0, 1, 2, 3

# SafetyEvent.action values
ACT_REJECT, ACT_CLAMP, ACT_HOLD, ACT_HOLD_FAILED = 0, 1, 2, 3
PASS = -1  # decision with no event


class Verdict(Enum):
    PASS = "PASS"            # forward (possibly clamped) setpoint
    REJECT = "REJECT"        # drop this setpoint; caller holds
    HOLD = "HOLD"            # publish hold at current pose
    HOLD_FAILED = "HOLD_FAILED"  # hold unsupported: no setpoint, fallback requested


@dataclass
class Config:
    # Hard limits (doc 01 §6) -------------------------------------------------
    ceiling_agl_m: float = 50.0            # REQ-SAF-3
    min_clearance_m: float = 5.0           # REQ-SAF-4
    leader_band: Tuple[float, float] = (30.0, 40.0)   # REQ-SAF-1 (preferred)
    scout_band: Tuple[float, float] = (10.0, 20.0)    # REQ-SAF-2 (preferred)
    min_separation_m: float = 8.0          # REQ-SAF-6 [OPEN]
    leader_margin_m: float = 5.0           # REQ-SAF-7
    # Geofence (REQ-SAF-5): values come from world config boundary.yaml (a fence, not truth)
    r_bound_m: float = 120.0
    district_polygon: Sequence[Tuple[float, float]] = ((-80, -85), (80, -85), (80, 85), (-80, 85))
    geofence_inset_m: float = 2.0          # [ENG] keep outputs this far inside the fence
    # Engineering parameters (all [ENG] unless noted) ---------------------------
    vehicle_radius_m: float = 0.5          # [ENG] x500-class half-extent incl. props; [VALIDATE model] (REQ-S-5)
    sigma_k: float = 2.0                   # [ENG] pose-uncertainty margin = k * 1-sigma (REQ-SAF-4 "pose-uncertainty margin")
    sweep_step_m: float = 0.5              # [ENG] swept-volume sampling pitch along the segment
    enforce_bands: bool = True             # [ENG] preferred bands clamped in MISSION phase only
    terrain_exempt_phases: Tuple[int, ...] = (PHASE_TAKEOFF, PHASE_LANDING)  # [ENG] ground clearance n/a when leaving/reaching ground
    require_map: bool = True               # [ENG] no clearance provider => cannot prove REQ-SAF-4/8 => REJECT (fail safe)
    cmd_timeout_s: float = 0.5             # [ENG] REQ-SAF-10 command/arbiter staleness
    status_timeout_s: float = 1.0          # [ENG] REQ-SAF-10 own-pose / localization staleness
    peer_timeout_s: float = 2.0            # [ENG] peer poses older than this are dropped (comms-lag handling is WP-comms scope)
    enforce_leader_admissible: bool = True  # REQ-SAF-7


class ClearanceProvider(Protocol):
    """Map input (WP-11). Returns signed distance (m) from point p to the nearest OCCUPIED OR UNKNOWN space.
    Negative / zero = inside occupied-or-unknown. REQ-SAF-8: unknown space is occupied, so providers must
    treat unobserved cells as occupied."""
    def clearance(self, p: Vec3) -> float: ...


class AdmissibleVolume(Protocol):
    """Leader-admissible volume input (REQ-SAF-7). `fresh` False => stale/missing."""
    fresh: bool
    def contains_with_margin(self, x: float, y: float, z_agl: float, margin_m: float) -> bool: ...


@dataclass
class Peer:
    vehicle_id: str
    pos: Vec3


@dataclass
class VehicleCtx:
    pos: Vec3                      # current estimated position (from DroneStatus, estimator not truth)
    role: int
    phase: int
    loc_state: int = LOC_NOMINAL
    sigma_h: float = 0.0           # LocalizationState.position_sigma_m
    sigma_v: float = 0.0           # LocalizationState.vertical_sigma_m
    peers: List[Peer] = field(default_factory=list)
    clearance: Optional[ClearanceProvider] = None
    admissible: Optional[AdmissibleVolume] = None


@dataclass
class Event:
    rule_id: str
    action: int
    detail: str


@dataclass
class Decision:
    verdict: Verdict
    setpoint: Optional[Vec3]
    events: List[Event] = field(default_factory=list)


# ---------------------------------------------------------------------------------------------------------
# Geometry helpers
# ---------------------------------------------------------------------------------------------------------
def _finite(p: Vec3) -> bool:
    return all(math.isfinite(c) for c in p)


def point_in_polygon(x: float, y: float, poly: Sequence[Tuple[float, float]]) -> bool:
    inside = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            inside = not inside
    return inside


def dist_to_polygon_edge(x: float, y: float, poly: Sequence[Tuple[float, float]]) -> float:
    best = math.inf
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        dx, dy = x2 - x1, y2 - y1
        L2 = dx * dx + dy * dy
        t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((x - x1) * dx + (y - y1) * dy) / L2))
        best = min(best, math.hypot(x - (x1 + t * dx), y - (y1 + t * dy)))
    return best


def inside_geofence(cfg: Config, x: float, y: float, inset: Optional[float] = None) -> bool:
    inset = cfg.geofence_inset_m if inset is None else inset
    if math.hypot(x, y) > cfg.r_bound_m - inset:
        return False
    if not point_in_polygon(x, y, cfg.district_polygon):
        return False
    return dist_to_polygon_edge(x, y, cfg.district_polygon) >= inset


def sweep_points(a: Vec3, b: Vec3, step: float) -> List[Vec3]:
    """Samples from a to b inclusive, pitch <= step."""
    d = math.dist(a, b)
    n = max(1, math.ceil(d / step))
    return [tuple(a[i] + (b[i] - a[i]) * k / n for i in range(3)) for k in range(n + 1)]


# ---------------------------------------------------------------------------------------------------------
# Reference clearance provider (used for tests and as a stub until WP-11 supplies the real map adapter)
# ---------------------------------------------------------------------------------------------------------
@dataclass
class Box:
    lo: Vec3
    hi: Vec3

    def distance(self, p: Vec3) -> float:
        """Signed: >0 outside (euclidean distance to box), <=0 inside (negative penetration depth)."""
        d = [max(self.lo[i] - p[i], 0.0, p[i] - self.hi[i]) for i in range(3)]
        out = math.sqrt(sum(c * c for c in d))
        if out > 0:
            return out
        return -min(min(p[i] - self.lo[i], self.hi[i] - p[i]) for i in range(3))


@dataclass
class BoxMap:
    """Occupied boxes + a KNOWN region. Anything outside `known` is unknown => occupied (REQ-SAF-8).
    `known=None` means nothing has been observed: every point is unknown => clearance <= 0."""
    obstacles: List[Box] = field(default_factory=list)
    known: Optional[Box] = None

    def clearance(self, p: Vec3) -> float:
        if self.known is None:
            return -1.0
        # distance to the boundary of known space (inside known: positive margin; outside: negative)
        kd = -self.known.distance(p)
        best = kd
        for b in self.obstacles:
            best = min(best, b.distance(p))
        return best


@dataclass
class GridAdmissible:
    """Stub adapter for swarm_interfaces/LeaderAdmissibleSpace (REQ-SAF-7).
    [OPEN] volumes[] -> cell mapping is not specified in the frozen msg; assumed row-major, one VolumeStatus per cell
    (index = iy*size_x + ix), ADMISSIBLE==0. WP-09/envelope owner must confirm."""
    origin_xy: Tuple[float, float]
    cell: float
    size_x: int
    size_y: int
    z_min: float
    z_max: float
    admissible: List[bool]
    fresh: bool = True

    def _cell_ok(self, ix: int, iy: int) -> bool:
        return 0 <= ix < self.size_x and 0 <= iy < self.size_y and self.admissible[iy * self.size_x + ix]

    def contains_with_margin(self, x: float, y: float, z_agl: float, margin_m: float) -> bool:
        if not self.fresh or not (self.z_min <= z_agl <= self.z_max):
            return False
        ix = math.floor((x - self.origin_xy[0]) / self.cell)
        iy = math.floor((y - self.origin_xy[1]) / self.cell)
        r = math.ceil(margin_m / self.cell)
        return all(self._cell_ok(ix + dx, iy + dy) for dx in range(-r, r + 1) for dy in range(-r, r + 1))


# ---------------------------------------------------------------------------------------------------------
# Individual rules. Each returns (possibly modified setpoint, events) or a REJECT sentinel.
# ---------------------------------------------------------------------------------------------------------
def required_clearance(cfg: Config, ctx: VehicleCtx, terrain: bool = False) -> float:
    """5 m hard clearance + vehicle radius + pose-uncertainty margin (REQ-SAF-4)."""
    sigma = ctx.sigma_v if terrain else max(ctx.sigma_h, ctx.sigma_v)
    return cfg.min_clearance_m + cfg.vehicle_radius_m + cfg.sigma_k * sigma + cfg.sweep_step_m / 2.0


def check_clearance(cfg: Config, ctx: VehicleCtx, sp: Vec3) -> Optional[Event]:
    """REQ-SAF-4/8 on the swept volume start->sp; terrain via ground plane (REQ-W-8)."""
    pts = sweep_points(ctx.pos, sp, cfg.sweep_step_m)
    # terrain (ground plane z=0): independent of the map; exempt in takeoff/landing
    if ctx.phase not in cfg.terrain_exempt_phases:
        req_t = required_clearance(cfg, ctx, terrain=True)
        c0 = ctx.pos[2]
        floor = req_t if c0 >= req_t else c0     # already too low: only allow not descending further
        for p in pts:
            if p[2] < floor:
                return Event("REQ-SAF-4", ACT_REJECT,
                             f"terrain clearance: z={p[2]:.2f} m < required {floor:.2f} m (5 m + radius + {cfg.sigma_k}*sigma_v)")
    # obstacles + unknown space via map
    if ctx.clearance is None:
        if cfg.require_map:
            return Event("REQ-SAF-8", ACT_REJECT, "no occupancy input: space is unknown => occupied; clearance cannot be proven")
        return None
    req = required_clearance(cfg, ctx)
    c0 = ctx.clearance.clearance(ctx.pos)
    floor = req if c0 >= req else c0              # escaping an existing violation: never get closer
    for p in pts:
        c = ctx.clearance.clearance(p)
        if c < floor - 1e-9 or c <= 0.0:
            kind = "unknown/occupied space" if c <= 0.0 else "obstacle"
            return Event("REQ-SAF-4", ACT_REJECT,
                         f"swept-volume clearance {c:.2f} m < required {floor:.2f} m at ({p[0]:.1f},{p[1]:.1f},{p[2]:.1f}) [{kind}]")
    return None


def check_separation(cfg: Config, ctx: VehicleCtx, sp: Vec3) -> Optional[Event]:
    for peer in ctx.peers:
        d0 = math.dist(ctx.pos, peer.pos)
        floor = cfg.min_separation_m if d0 >= cfg.min_separation_m else d0
        for p in sweep_points(ctx.pos, sp, cfg.sweep_step_m):
            if math.dist(p, peer.pos) < floor - 1e-9:
                return Event("REQ-SAF-6", ACT_REJECT,
                             f"separation to {peer.vehicle_id} {math.dist(p, peer.pos):.2f} m < {floor:.2f} m [OPEN 8 m]")
    return None


def check_leader_admissible(cfg: Config, ctx: VehicleCtx, sp: Vec3) -> Optional[Event]:
    if ctx.role != ROLE_LEADER or not cfg.enforce_leader_admissible:
        return None
    if math.hypot(sp[0] - ctx.pos[0], sp[1] - ctx.pos[1]) < 1e-3:
        return None  # purely vertical motion is not "horizontal motion"
    adm = ctx.admissible
    if adm is None or not adm.fresh:
        return Event("REQ-SAF-7", ACT_REJECT, "leader horizontal motion without a fresh leader-admissible volume")
    for p in sweep_points(ctx.pos, sp, max(cfg.sweep_step_m, 1.0)):
        if not adm.contains_with_margin(p[0], p[1], p[2], cfg.leader_margin_m):
            return Event("REQ-SAF-7", ACT_REJECT,
                         f"leader path leaves admissible volume (>= {cfg.leader_margin_m} m margin) at ({p[0]:.1f},{p[1]:.1f},{p[2]:.1f})")
    return None


# ---------------------------------------------------------------------------------------------------------
# The gate decision. Order matters: validity -> localization -> ceiling -> band -> geofence -> leader volume ->
# separation -> clearance. Clamps are applied before the REJECT-type checks so checks see the final point.
# ---------------------------------------------------------------------------------------------------------
def evaluate(cfg: Config, ctx: VehicleCtx, sp: Vec3) -> Decision:
    ev: List[Event] = []
    if ctx.loc_state == LOC_UNRELIABLE:
        # REQ-SAF-12: a HOLD cannot be supported without a trustworthy estimate. Never reported as success.
        return Decision(Verdict.HOLD_FAILED, None, [Event(
            "REQ-SAF-12", ACT_HOLD_FAILED, "localization UNRELIABLE: HOLD unsupported; fallback requested (ADR-7 [OPEN])")])
    if not _finite(sp) or not _finite(ctx.pos):
        return Decision(Verdict.REJECT, None, [Event("REQ-SAF-9", ACT_REJECT, "non-finite setpoint or pose")])
    x, y, z = sp

    if z > cfg.ceiling_agl_m:                                  # REQ-SAF-3 (all phases/modes)
        ev.append(Event("REQ-SAF-3", ACT_CLAMP, f"z {z:.2f} m clamped to ceiling {cfg.ceiling_agl_m:.1f} m AGL"))
        z = cfg.ceiling_agl_m

    if cfg.enforce_bands and ctx.phase == PHASE_MISSION:       # REQ-SAF-1/2 preferred bands, mission phases
        lo, hi = cfg.leader_band if ctx.role == ROLE_LEADER else cfg.scout_band
        rid = "REQ-SAF-1" if ctx.role == ROLE_LEADER else "REQ-SAF-2"
        zc = min(max(z, lo), min(hi, cfg.ceiling_agl_m))
        if zc != z:
            ev.append(Event(rid, ACT_CLAMP, f"z {z:.2f} m clamped into preferred band [{lo:.0f},{hi:.0f}] m AGL"))
            z = zc

    sp2 = (x, y, z)
    if not inside_geofence(cfg, x, y):                          # REQ-SAF-5 (rejected, not projected)
        ev.append(Event("REQ-SAF-5", ACT_REJECT, f"({x:.1f},{y:.1f}) outside geofence (R_bound/district polygon, inset {cfg.geofence_inset_m} m)"))
        return Decision(Verdict.REJECT, None, ev)
    for chk in (check_leader_admissible, check_separation, check_clearance):
        e = chk(cfg, ctx, sp2)
        if e:
            ev.append(e)
            return Decision(Verdict.REJECT, None, ev)
    # swept path must also stay inside the fence (non-convex polygons)
    for p in sweep_points(ctx.pos, sp2, max(cfg.sweep_step_m, 1.0)):
        if not inside_geofence(cfg, p[0], p[1], inset=0.0) and inside_geofence(cfg, ctx.pos[0], ctx.pos[1], inset=0.0):
            ev.append(Event("REQ-SAF-5", ACT_REJECT, "path leaves geofence"))
            return Decision(Verdict.REJECT, None, ev)
    return Decision(Verdict.PASS, sp2, ev)


def hold_decision(cfg: Config, ctx: Optional[VehicleCtx], rule_id: str, reason: str) -> Decision:
    """REQ-SAF-10/12: HOLD at the current estimated position; HOLD_FAILED when it cannot be supported."""
    if ctx is None or not _finite(ctx.pos):
        return Decision(Verdict.HOLD_FAILED, None, [Event("REQ-SAF-12", ACT_HOLD_FAILED, f"{reason}; no valid pose: HOLD unsupported")])
    if ctx.loc_state == LOC_UNRELIABLE:
        return Decision(Verdict.HOLD_FAILED, None, [Event("REQ-SAF-12", ACT_HOLD_FAILED, f"{reason}; localization UNRELIABLE: HOLD unsupported; fallback requested")])
    x, y, z = ctx.pos
    return Decision(Verdict.HOLD, (x, y, min(z, cfg.ceiling_agl_m)), [Event(rule_id, ACT_HOLD, reason)])


def check_route(cfg: Config, ctx: VehicleCtx, waypoints: Sequence[Vec3]) -> Decision:
    """REQ-SAF-13: a route is accepted whole or rejected whole with a reason; never truncated/approximated."""
    cur = ctx
    for i, w in enumerate(waypoints):
        d = evaluate(cfg, cur, w)
        if d.verdict is not Verdict.PASS or d.events:
            why = "; ".join(e.detail for e in d.events) or d.verdict.value
            return Decision(Verdict.REJECT, None, [Event("REQ-SAF-13", ACT_REJECT, f"route infeasible at waypoint {i}: {why}")])
        cur = VehicleCtx(pos=d.setpoint, role=ctx.role, phase=ctx.phase, loc_state=ctx.loc_state,
                         sigma_h=ctx.sigma_h, sigma_v=ctx.sigma_v, peers=ctx.peers,
                         clearance=ctx.clearance, admissible=ctx.admissible)
    return Decision(Verdict.PASS, tuple(waypoints[-1]) if waypoints else None, [])
