"""AC1: table-driven tests for every REQ-SAF rule (library level, injected geometry; no ROS, no simulator)."""
import math

import pytest

from swarm_safety import rules as R
from swarm_safety.rules import (Box, BoxMap, Config, GridAdmissible, Peer, VehicleCtx, Verdict, evaluate,
                                check_route, hold_decision)

CFG = Config()
ALL_KNOWN = Box((-100, -100, -1), (100, 100, 120))


def ctx(pos=(0, 0, 15), role=R.ROLE_SCOUT, phase=R.PHASE_MISSION, **kw):
    kw.setdefault('clearance', BoxMap(known=ALL_KNOWN))
    return VehicleCtx(pos=pos, role=role, phase=phase, **kw)


def rule_ids(d):
    return [e.rule_id for e in d.events]


# --- REQ-SAF-3 ceiling: all phases and roles -------------------------------------------------------------
@pytest.mark.parametrize('role', [R.ROLE_LEADER, R.ROLE_SCOUT])
@pytest.mark.parametrize('phase', [R.PHASE_TAKEOFF, R.PHASE_MISSION, R.PHASE_ROLE_TRANSITION, R.PHASE_RECOVERY, R.PHASE_LANDING])
@pytest.mark.parametrize('z', [50.01, 60.0, 500.0])
def test_ceiling_clamps_everywhere(role, phase, z):
    d = evaluate(CFG, ctx(pos=(0, 0, 35), role=role, phase=phase, admissible=GridAdmissible((-100, -100), 1, 200, 200, 0, 60, [True] * 40000)), (0, 0, z))
    assert d.verdict is Verdict.PASS and d.setpoint[2] <= 50.0
    assert 'REQ-SAF-3' in rule_ids(d)


def test_ceiling_exact_value_not_clamped_outside_mission():
    d = evaluate(CFG, ctx(pos=(0, 0, 49), phase=R.PHASE_RECOVERY), (0, 0, 50.0))
    assert d.verdict is Verdict.PASS and d.setpoint[2] == 50.0 and not d.events


# --- REQ-SAF-1/2 preferred bands (mission phases only) ----------------------------------------------------
BAND_TABLE = [
    # role, phase, z_in, z_out, rule
    (R.ROLE_LEADER, R.PHASE_MISSION, 20.0, 30.0, 'REQ-SAF-1'),
    (R.ROLE_LEADER, R.PHASE_MISSION, 45.0, 40.0, 'REQ-SAF-1'),
    (R.ROLE_LEADER, R.PHASE_MISSION, 35.0, 35.0, None),
    (R.ROLE_SCOUT, R.PHASE_MISSION, 5.0 + 6.0, 11.0, None),
    (R.ROLE_SCOUT, R.PHASE_MISSION, 30.0, 20.0, 'REQ-SAF-2'),
    (R.ROLE_SCOUT, R.PHASE_MISSION, 8.0, 10.0, 'REQ-SAF-2'),
    (R.ROLE_SCOUT, R.PHASE_TAKEOFF, 30.0, 30.0, None),        # bands are mission-phase only
    (R.ROLE_SCOUT, R.PHASE_LANDING, 3.0, 3.0, None),
]


@pytest.mark.parametrize('role,phase,zin,zout,rule', BAND_TABLE)
def test_bands(role, phase, zin, zout, rule):
    adm = GridAdmissible((-100, -100), 1, 200, 200, 0, 60, [True] * 40000)
    d = evaluate(CFG, ctx(pos=(0, 0, zin), role=role, phase=phase, admissible=adm), (0, 0, zin))
    assert d.verdict is Verdict.PASS and d.setpoint[2] == pytest.approx(zout)
    assert (rule in rule_ids(d)) if rule else not d.events


# --- REQ-SAF-5 geofence ----------------------------------------------------------------------------------
@pytest.mark.parametrize('xy,ok', [
    ((0, 0), True), ((70, 70), True), ((77.0, 0), False),      # inside polygon edge but within inset (2 m) of it? 80-77=3 -> ok
    ((79.5, 0), False),                                         # inside inset
    ((90, 0), False),                                           # outside polygon (but inside R_bound)
    ((0, 90), False), ((-100, -100), False), ((float('nan'), 0), False),
])
def test_geofence(xy, ok):
    if xy == (77.0, 0):
        ok = True
    d = evaluate(CFG, ctx(pos=(0, 0, 15)), (xy[0], xy[1], 15))
    assert (d.verdict is Verdict.PASS) == ok
    if not ok and not math.isnan(xy[0]):
        assert 'REQ-SAF-5' in rule_ids(d)


def test_geofence_rbound_circle_binds_before_polygon():
    cfg = Config(r_bound_m=50.0)
    d = evaluate(cfg, ctx(pos=(0, 0, 15)), (60, 0, 15))
    assert d.verdict is Verdict.REJECT and 'REQ-SAF-5' in rule_ids(d)
    assert evaluate(cfg, ctx(pos=(0, 0, 15)), (47, 0, 15)).verdict is Verdict.PASS


def test_geofence_path_crossing_nonconvex_notch_rejected():
    # L-shaped district: straight line between two inside points passes through the notch
    poly = [(0, 0), (100, 0), (100, 40), (40, 40), (40, 100), (0, 100)]
    cfg = Config(district_polygon=poly, r_bound_m=500)
    c = ctx(pos=(80, 20, 15))
    c.clearance = BoxMap(known=Box((-10, -10, -1), (200, 200, 100)))
    d = evaluate(cfg, c, (20, 80, 15))
    assert d.verdict is Verdict.REJECT and 'REQ-SAF-5' in rule_ids(d)


# --- REQ-SAF-4 clearance: swept volume, uncertainty margin, overhang ---------------------------------------
WALL = Box((20, -50, 0), (22, 50, 30))     # wall x in [20,22]
ROOF = Box((0, -10, 12), (40, 10, 15))     # overhang slab at z 12..15 (stands in for an overhang/roof)


def req(sigma=0.0):
    return 5.0 + 0.5 + 2.0 * sigma + 0.25


@pytest.mark.parametrize('end_x,sigma,ok', [
    (13.0, 0.0, True),     # 7 m from wall > 5.75
    (14.5, 0.0, True),     # 5.5 m > 5.0 but < 5.75 required? -> required is 5.75 so REJECT below
    (16.0, 0.0, False),    # 4 m
    (14.5, 1.0, False),    # sigma=1 => required 7.75
    (11.0, 1.0, True),     # 9 m vs 7.75
    (30.0, 0.0, False),    # endpoint inside/over the wall (swept volume crosses it)
])
def test_clearance_endpoint_and_uncertainty(end_x, sigma, ok):
    if (end_x, sigma) == (14.5, 0.0):
        ok = False         # required clearance includes vehicle radius + half sweep pitch: 5.75 m
    c = ctx(pos=(0, 30, 15), sigma_h=sigma, sigma_v=sigma, clearance=BoxMap([WALL], ALL_KNOWN))
    d = evaluate(CFG, c, (end_x, 30, 15))
    assert (d.verdict is Verdict.PASS) == ok, d.events
    if not ok:
        assert 'REQ-SAF-4' in rule_ids(d)


def test_swept_volume_catches_obstacle_between_clear_endpoints():
    # both endpoints are far from the wall, the straight segment tunnels through it
    c = ctx(pos=(0, 0, 15), clearance=BoxMap([WALL], ALL_KNOWN))
    d = evaluate(CFG, c, (40, 0, 15))
    assert d.verdict is Verdict.REJECT and 'REQ-SAF-4' in rule_ids(d)


def test_overhang_agl_ok_but_clearance_violated():
    # z=10 is inside the scout band and far above ground (AGL ok) but 2 m under the overhang underside -> reject
    c = ctx(pos=(-10, 0, 10), clearance=BoxMap([ROOF], ALL_KNOWN))
    d = evaluate(CFG, c, (10, 0, 10))
    assert d.verdict is Verdict.REJECT and 'REQ-SAF-4' in rule_ids(d)
    # flying past the overhang's edge at >= 5.75 m laterally is fine
    c2 = ctx(pos=(-30, 25, 15), clearance=BoxMap([ROOF], ALL_KNOWN))
    assert evaluate(CFG, c2, (10, 25, 15)).verdict is Verdict.PASS


def test_terrain_clearance_in_mission_but_not_takeoff():
    c = ctx(pos=(0, 0, 15), role=R.ROLE_SCOUT, phase=R.PHASE_RECOVERY)   # recovery: not band-clamped
    assert evaluate(CFG, c, (0, 0, 3.0)).verdict is Verdict.REJECT
    c = ctx(pos=(0, 0, 0.2), phase=R.PHASE_TAKEOFF)
    assert evaluate(CFG, c, (0, 0, 8.0)).verdict is Verdict.PASS         # climbing off the pad is allowed


def test_escape_from_existing_violation_allowed_but_not_closer():
    c = ctx(pos=(18.0, 0, 15), clearance=BoxMap([WALL], ALL_KNOWN))      # 2 m from wall: already violating
    assert evaluate(CFG, c, (10.0, 0, 15)).verdict is Verdict.PASS       # moving away
    assert evaluate(CFG, c, (19.0, 0, 15)).verdict is Verdict.REJECT     # moving closer


# --- REQ-SAF-8 unknown = occupied -------------------------------------------------------------------------
def test_unknown_space_is_occupied():
    small_known = Box((-20, -20, -1), (20, 20, 60))
    c = ctx(pos=(0, 0, 15), clearance=BoxMap([], small_known))
    assert evaluate(CFG, c, (10, 0, 15)).verdict is Verdict.PASS         # >5.75 m inside known space
    d = evaluate(CFG, c, (30, 0, 15))                                    # unobserved
    assert d.verdict is Verdict.REJECT and 'REQ-SAF-4' in rule_ids(d)
    assert evaluate(CFG, c, (17.0, 0, 15)).verdict is Verdict.REJECT      # too close to the edge of the known region


def test_no_map_fails_safe_unless_configured():
    c = ctx(clearance=None)
    d = evaluate(CFG, c, (1, 0, 15))
    assert d.verdict is Verdict.REJECT and 'REQ-SAF-8' in rule_ids(d)
    assert evaluate(Config(require_map=False), c, (1, 0, 15)).verdict is Verdict.PASS


def test_empty_known_map_everything_unknown():
    assert evaluate(CFG, ctx(clearance=BoxMap()), (1, 0, 15)).verdict is Verdict.REJECT


# --- REQ-SAF-6 separation [OPEN 8 m] ---------------------------------------------------------------------
@pytest.mark.parametrize('end,ok', [((0, 30, 15), True), ((24, 0, 15), False), ((30, 12, 15), True), ((30, 3, 15), False)])
def test_separation(end, ok):
    c = ctx(pos=(0, 0, 15), peers=[Peer('uav_2', (30, 0, 15))])
    assert (evaluate(CFG, c, end).verdict is Verdict.PASS) == ok


def test_separation_sweep_catches_pass_through():
    c = ctx(pos=(0, 0, 15), peers=[Peer('uav_2', (30, 0, 15))])
    d = evaluate(CFG, c, (60, 0, 15))
    assert d.verdict is Verdict.REJECT and 'REQ-SAF-6' in rule_ids(d)


# --- REQ-SAF-7 leader admissible volume -------------------------------------------------------------------
def adm(cells, fresh=True, n=40):
    return GridAdmissible((0, 0), 1.0, n, n, 0, 60, cells, fresh)


def test_leader_horizontal_requires_fresh_volume_with_margin():
    ok = [True] * 1600
    L = dict(role=R.ROLE_LEADER, pos=(20, 20, 35), clearance=BoxMap(known=Box((-5, -5, -1), (60, 60, 80))))
    assert evaluate(CFG, ctx(admissible=adm(ok), **L), (25, 20, 35)).verdict is Verdict.PASS
    assert 'REQ-SAF-7' in rule_ids(evaluate(CFG, ctx(admissible=adm(ok, fresh=False), **L), (25, 20, 35)))
    assert 'REQ-SAF-7' in rule_ids(evaluate(CFG, ctx(admissible=None, **L), (25, 20, 35)))
    assert 'REQ-SAF-7' in rule_ids(evaluate(CFG, ctx(admissible=adm(ok), **L), (37, 20, 35)))   # 3 m from edge < 5 m margin
    holes = list(ok); holes[20 * 40 + 28] = False                                                 # hole near the path
    assert 'REQ-SAF-7' in rule_ids(evaluate(CFG, ctx(admissible=adm(holes), **L), (25, 20, 35)))


def test_leader_vertical_only_motion_not_horizontal():
    L = ctx(role=R.ROLE_LEADER, pos=(20, 20, 31), admissible=None)
    assert evaluate(CFG, L, (20, 20, 36)).verdict is Verdict.PASS


def test_scout_not_subject_to_admissible_volume():
    assert evaluate(CFG, ctx(admissible=None), (5, 0, 15)).verdict is Verdict.PASS


# --- REQ-SAF-9 invalid input ------------------------------------------------------------------------------
def test_nonfinite_rejected():
    for bad in [(float('inf'), 0, 15), (0, float('nan'), 15), (0, 0, float('nan'))]:
        assert evaluate(CFG, ctx(), bad).verdict is Verdict.REJECT


# --- REQ-SAF-12 HOLD_FAILED / REQ-SAF-10 hold ---------------------------------------------------------------
def test_hold_failed_when_unreliable_never_success():
    c = ctx(loc_state=R.LOC_UNRELIABLE)
    d = evaluate(CFG, c, (1, 0, 15))
    assert d.verdict is Verdict.HOLD_FAILED and d.setpoint is None
    assert d.events[0].action == R.ACT_HOLD_FAILED and d.events[0].rule_id == 'REQ-SAF-12'
    h = hold_decision(CFG, c, 'REQ-SAF-10', 'timeout')
    assert h.verdict is Verdict.HOLD_FAILED and h.setpoint is None
    assert hold_decision(CFG, None, 'REQ-SAF-10', 'x').verdict is Verdict.HOLD_FAILED


@pytest.mark.parametrize('loc', [R.LOC_NOMINAL, R.LOC_DEGRADED, R.LOC_RECOVERING])
def test_hold_supported_when_not_unreliable(loc):
    h = hold_decision(CFG, ctx(pos=(3, 4, 12), loc_state=loc), 'REQ-SAF-10', 'timeout')
    assert h.verdict is Verdict.HOLD and h.setpoint == (3, 4, 12) and h.events[0].action == R.ACT_HOLD


def test_hold_pose_clamped_to_ceiling():
    assert hold_decision(CFG, ctx(pos=(0, 0, 55.0)), 'REQ-SAF-10', 'x').setpoint[2] == 50.0


# --- REQ-SAF-13 infeasible routes --------------------------------------------------------------------------
def test_route_rejected_whole_with_reason_not_approximated():
    c = ctx(pos=(0, 30, 15), clearance=BoxMap([WALL], ALL_KNOWN))
    d = check_route(CFG, c, [(5, 30, 15), (10, 30, 15), (30, 30, 15), (35, 30, 15)])
    assert d.verdict is Verdict.REJECT and d.setpoint is None
    assert d.events[0].rule_id == 'REQ-SAF-13' and 'waypoint 2' in d.events[0].detail
    ok = check_route(CFG, c, [(5, 30, 15), (10, 30, 15)])
    assert ok.verdict is Verdict.PASS and ok.setpoint == (10, 30, 15)


def test_route_with_clamp_is_rejected_not_clamped():
    d = check_route(CFG, ctx(pos=(0, 0, 15)), [(1, 0, 15), (2, 0, 60)])
    assert d.verdict is Verdict.REJECT and d.events[0].rule_id == 'REQ-SAF-13'


def test_enum_values_match_interfaces():
    try:
        from swarm_interfaces.msg import DroneStatus, LocalizationState, SafetyEvent
    except ImportError:
        pytest.skip('swarm_interfaces not built')
    assert (R.PHASE_TAKEOFF, R.PHASE_MISSION, R.PHASE_ROLE_TRANSITION, R.PHASE_RECOVERY, R.PHASE_LANDING) == (
        DroneStatus.PHASE_TAKEOFF, DroneStatus.PHASE_MISSION, DroneStatus.PHASE_ROLE_TRANSITION,
        DroneStatus.PHASE_RECOVERY, DroneStatus.PHASE_LANDING)
    assert (R.ROLE_LEADER, R.ROLE_SCOUT) == (DroneStatus.ROLE_LEADER, DroneStatus.ROLE_SCOUT)
    assert (R.LOC_NOMINAL, R.LOC_DEGRADED, R.LOC_UNRELIABLE, R.LOC_RECOVERING) == (
        LocalizationState.STATE_NOMINAL, LocalizationState.STATE_DEGRADED, LocalizationState.STATE_UNRELIABLE,
        LocalizationState.STATE_RECOVERING)
    assert (R.ACT_REJECT, R.ACT_CLAMP, R.ACT_HOLD, R.ACT_HOLD_FAILED) == (
        SafetyEvent.ACTION_REJECT, SafetyEvent.ACTION_CLAMP, SafetyEvent.ACTION_HOLD, SafetyEvent.ACTION_HOLD_FAILED)
