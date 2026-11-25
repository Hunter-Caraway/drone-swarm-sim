"""AC1: patrol geometry (fence, ceiling, role band, separation), the path follower, and a cross-check against the real gate rules."""
import copy
import math
import unittest

import _paths  # noqa: F401
import yaml
from swarm_agent import patrol as pt
from swarm_bringup import manifest as mf
from swarm_safety import rules

PLAN = pt.load_plan(_paths.PLAN)
FENCE = pt.load_fence(_paths.BOUNDARY)
MANIFEST = mf.load(_paths.MANIFEST)
SPAWN = {v.id: v.spawn_xyz[:2] for v in MANIFEST.vehicles}
ROLE = {'leader': rules.ROLE_LEADER, 'scout': rules.ROLE_SCOUT}


def route(vid):
    v = PLAN.vehicles[vid]
    return pt.build_route(v, (*SPAWN[vid], v.takeoff_alt_m))


def points(vid):
    lead, loop = route(vid)
    return pt.Polyline(lead, False).samples() + pt.Polyline(loop, True).samples()


def altered(**changes):
    with open(_paths.PLAN) as f:
        doc = yaml.safe_load(f)
    for vid, fields in changes.items():
        doc['vehicles'][vid].update(copy.deepcopy(fields))
    return pt.parse_plan(doc)


class Geometry(unittest.TestCase):
    def test_plan_matches_manifest_roles(self):
        self.assertEqual({v.id: v.initial_role for v in MANIFEST.vehicles}, {k: v.role for k, v in PLAN.vehicles.items()})

    def test_whole_plan_is_valid(self):
        self.assertEqual(pt.plan_errors(PLAN, SPAWN, FENCE), [])

    def test_inside_r_bound_and_polygon(self):
        for vid in PLAN.vehicles:
            for p in points(vid):
                self.assertLessEqual(math.hypot(p[0], p[1]), FENCE.r_bound_m - pt.FENCE_INSET_M, (vid, p))
                self.assertTrue(rules.point_in_polygon(p[0], p[1], FENCE.district_polygon), (vid, p))
                self.assertGreaterEqual(rules.dist_to_polygon_edge(p[0], p[1], FENCE.district_polygon), pt.FENCE_INSET_M, (vid, p))

    def test_band_per_role_and_nominal_altitude(self):
        for vid, v in PLAN.vehicles.items():
            lo, hi, nominal = (30.0, 40.0, 35.0) if v.role == 'leader' else (10.0, 20.0, 15.0)
            self.assertTrue(all(lo <= p[2] <= hi <= FENCE.ceiling_agl_m for p in points(vid)), vid)
            self.assertTrue(all(abs(p[2] - nominal) < 1e-9 for p in route(vid)[1]), vid)
            self.assertTrue(lo <= v.takeoff_alt_m <= hi, vid)

    def test_pairwise_separation_at_least_8_m(self):
        ids = sorted(PLAN.vehicles)
        for i, a in enumerate(ids):
            for b in ids[i + 1:]:
                self.assertGreaterEqual(min(math.dist(p, q) for p in points(a) for q in points(b)), 8.0, (a, b))

    def test_distinct_scout_sectors(self):
        xs = {vid: [p[0] for p in route(vid)[1]] for vid in ('uav_2', 'uav_3')}
        self.assertLess(max(xs['uav_3']), -20.0)
        self.assertGreater(min(xs['uav_2']), 20.0)

    def test_deterministic(self):
        self.assertEqual(points('uav_2'), points('uav_2'))

    def test_validator_rejects_bad_plans(self):
        def errors(**c):
            return ' '.join(pt.plan_errors(altered(**c), SPAWN, FENCE))
        self.assertIn('geofence', errors(uav_3={'pattern': {'type': 'orbit', 'center': [-75.0, 0.0], 'radius_m': 12.0}}))
        self.assertIn('band', errors(uav_2={'patrol_alt_m': 25.0}))
        self.assertIn('come within', errors(uav_3={'pattern': {'type': 'orbit', 'center': [40.0, 0.0], 'radius_m': 12.0}}))
        self.assertIn('takeoff column', errors(uav_2={'takeoff_alt_m': 17.0}))
        self.assertIn('start together', errors(uav_2={'start_delay_s': 20.0}))
        with self.assertRaises(pt.PlanError):
            altered(uav_2={'pattern': {'type': 'spiral'}})
        with self.assertRaises(pt.PlanError):
            altered(uav_2={'role': 'observer'})

    def test_rejoin_climbs_before_translating(self):
        v = PLAN.vehicles['uav_1']
        lead, loop = pt.build_route(v, (40.0, -5.0, 31.0), climb_first=True)
        self.assertEqual(lead[1], (40.0, -5.0, 35.0))
        self.assertEqual(lead[2], loop[0])
        self.assertEqual(pt.route_errors(v, lead, loop, FENCE), [])


class Follower(unittest.TestCase):
    DT, GAIN = 0.05, 0.95      # kinematic stand-in for the PX4 position loop (velocity = gain * error)

    def fly(self, vid, seconds=150.0, pos=None):
        v = PLAN.vehicles[vid]
        pos = pos or (*SPAWN[vid], v.takeoff_alt_m)
        lead, loop = pt.build_route(v, pos)
        f = pt.PathFollower(lead, loop, PLAN.lookahead_m)
        track = []
        for _ in range(int(seconds / self.DT)):
            sp = f.update(pos)
            track.append((pos, sp, f.on_loop))
            pos = tuple(pos[k] + self.GAIN * (sp[k] - pos[k]) * self.DT for k in range(3))
        return f, track, loop

    def test_flies_laps_close_to_the_path_at_bounded_setpoint_distance(self):
        for vid in PLAN.vehicles:
            f, track, loop = self.fly(vid)
            path = pt.Polyline(loop, True).samples()
            self.assertGreater(f.laps, 1.0, vid)
            self.assertTrue(all(math.dist(p, sp) <= PLAN.lookahead_m + 1e-6 for p, sp, _ in track), vid)
            on = [p for p, _, on_loop in track if on_loop][200:]
            self.assertLess(max(min(math.dist(p, q) for q in path) for p in on), 2.0, vid)

    def test_every_setpoint_passes_the_real_gate_rules_in_mission(self):
        cfg = pt.load_fence(_paths.BOUNDARY)
        cfg.require_map = cfg.enforce_leader_admissible = False       # the P0 demo setting
        for vid, v in PLAN.vehicles.items():
            for pos, sp, _ in self.fly(vid)[1]:
                d = rules.evaluate(cfg, rules.VehicleCtx(pos=pos, role=ROLE[v.role], phase=rules.PHASE_MISSION), sp)
                self.assertEqual((d.verdict, d.events), (rules.Verdict.PASS, []), (vid, pos, sp, d.events))

    def test_safe_default_gate_rejects_the_patrol_without_a_map(self):
        pos, sp, _ = self.fly('uav_2', 5.0)[1][-1]
        d = rules.evaluate(pt.load_fence(_paths.BOUNDARY), rules.VehicleCtx(pos=pos, role=rules.ROLE_SCOUT, phase=rules.PHASE_MISSION), sp)
        self.assertEqual((d.verdict, d.events[0].rule_id), (rules.Verdict.REJECT, 'REQ-SAF-8'))

    def test_a_held_vehicle_does_not_advance_progress(self):
        f, track, _ = self.fly('uav_1', 20.0)
        pos, s = track[-1][0], f.s
        for _ in range(500):
            f.update(pos)
        self.assertLess(f.s - s, 2.0 * PLAN.lookahead_m)


if __name__ == '__main__':
    unittest.main()
