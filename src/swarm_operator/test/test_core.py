"""AC1: OperatorRequest validation, mapping to leader commands, deadman (REQ-PAD-3/4/7). Pure python."""
import math
import unittest

from swarm_operator import core
from swarm_operator.core import (APPOINT_LEADER, AUTONOMY, HOLD, MANUAL, MANUAL_VELOCITY, RELEASE_DRONE, SET_INTENT,
                                 TOGGLE_MODE, Gateway, Request)


def kinds(res):
    return [k for k, _ in res.actions]


def manual(gw, t=0.0):
    gw.handle(Request(1, TOGGLE_MODE), t)
    return gw


def vel(seq=2, **kw):
    return Request(seq, MANUAL_VELOCITY, **(kw or {'vx': 1.0}))


class Toggle(unittest.TestCase):
    def test_toggle_maps_to_mode_strings(self):
        gw = Gateway('uav_1')
        a = gw.handle(Request(1, TOGGLE_MODE), 0.0)
        b = gw.handle(Request(2, TOGGLE_MODE), 1.0)
        self.assertEqual((a.accepted, a.actions), (True, (('mode', MANUAL),)))
        self.assertEqual((b.accepted, b.actions), (True, (('mode', AUTONOMY),)))
        self.assertIn('requested=MANUAL_LEADER', a.reason)

    def test_mode_strings_match_arbiter(self):
        self.assertEqual((AUTONOMY, MANUAL), ('AUTONOMY', 'MANUAL_LEADER'))


class Velocity(unittest.TestCase):
    def test_accepted_velocity_maps_payload(self):
        gw = manual(Gateway('uav_1'))
        r = gw.handle(vel(vx=2.0, vy=-1.0, climb_rate=0.5, yaw_rate=0.2), 1.0)
        self.assertEqual(r.actions, (('velocity', (2.0, -1.0, 0.5, 0.2)),))

    def test_rejected_in_autonomy(self):
        r = Gateway('uav_1').handle(vel(), 0.0)
        self.assertFalse(r.accepted)
        self.assertEqual(r.actions, ())
        self.assertIn('not in MANUAL_LEADER', r.reason)

    def test_bad_payloads_rejected_without_action(self):
        for bad, why in [(dict(vx=math.nan), 'non-finite'), (dict(yaw_rate=math.inf), 'non-finite'),
                         (dict(vz=1.0), 'climb_rate'), (dict(vx=3.0, vy=3.0), 'horizontal speed'),
                         (dict(vx=20.0), 'horizontal speed'), (dict(climb_rate=-4.0), 'climb rate'),
                         (dict(yaw_rate=3.0), 'yaw rate')]:
            gw = manual(Gateway('uav_1'))
            r = gw.handle(vel(**bad), 1.0)
            self.assertFalse(r.accepted, bad)
            self.assertEqual(r.actions, (), bad)
            self.assertIn(why, r.reason)
            self.assertFalse(gw.deadman_active(1.0))

    def test_full_deflection_float32_roundoff_accepted(self):
        gw = manual(Gateway('uav_1'))
        self.assertTrue(gw.handle(vel(vx=3.0000001), 1.0).accepted)

    def test_leader_only(self):
        for kind in (TOGGLE_MODE, MANUAL_VELOCITY, HOLD):
            r = Gateway('uav_1').handle(Request(1, kind, drone_id='uav_2'), 0.0)
            self.assertFalse(r.accepted)
            self.assertEqual(r.actions, ())
            self.assertIn('REQ-PAD-7', r.reason)
        self.assertTrue(Gateway('uav_1').handle(Request(1, TOGGLE_MODE, drone_id='uav_1'), 0.0).accepted)

    def test_unsupported_types_rejected_with_reason(self):
        for kind in (RELEASE_DRONE, SET_INTENT, APPOINT_LEADER, 99):
            r = Gateway('uav_1').handle(Request(7, kind), 0.0)
            self.assertFalse(r.accepted)
            self.assertEqual(r.actions, ())
            self.assertIn('unsupported', r.reason)

    def test_unconnected_chain_rejected_and_state_unchanged(self):
        gw = Gateway('uav_1')
        r = gw.handle(Request(1, TOGGLE_MODE), 0.0, link_ok=False)
        self.assertFalse(r.accepted)
        self.assertEqual((r.actions, gw.mode), ((), AUTONOMY))


class Deadman(unittest.TestCase):
    def test_one_command_per_request_and_expiry(self):
        gw = manual(Gateway('uav_1'))
        self.assertFalse(gw.deadman_active(0.5))             # mode alone never moves anything (REQ-PAD-3)
        self.assertEqual(kinds(gw.handle(vel(), 1.0)), ['velocity'])
        self.assertTrue(gw.deadman_active(1.49))
        self.assertFalse(gw.deadman_active(1.51))            # stale > 0.5 s [ENG]

    def test_stream_running_across_toggle_needs_release(self):
        gw = Gateway('uav_1')
        gw.handle(vel(), 0.0)
        gw.handle(Request(2, TOGGLE_MODE), 0.05)
        for i in range(1, 40):                                # sender never lets go
            r = gw.handle(vel(), 0.05 + 0.1 * i)
            self.assertFalse(r.accepted)
            self.assertEqual(r.actions, ())
        self.assertTrue(gw.handle(vel(), 4.5).accepted)        # released, pressed again

    def test_hold_latches_until_fresh_press(self):
        gw = manual(Gateway('uav_1'))
        gw.handle(vel(), 1.0)
        h = gw.handle(Request(3, HOLD), 1.05)
        self.assertEqual(h.actions, (('hold', True),))
        self.assertFalse(gw.deadman_active(1.05))
        self.assertFalse(gw.handle(vel(), 1.1).accepted)
        self.assertFalse(gw.handle(vel(), 1.2).accepted)
        again = gw.handle(vel(), 1.6)
        self.assertEqual(kinds(again), ['hold', 'velocity'])
        self.assertEqual(again.actions[0], ('hold', False))

    def test_toggle_lifts_only_own_hold(self):
        gw = Gateway('uav_1')
        self.assertEqual(kinds(gw.handle(Request(1, TOGGLE_MODE), 0.0)), ['mode'])
        gw.handle(Request(2, HOLD), 1.0)
        self.assertEqual(gw.handle(Request(3, TOGGLE_MODE), 2.0).actions, (('mode', AUTONOMY), ('hold', False)))

    def test_hold_works_in_autonomy(self):
        self.assertEqual(Gateway('uav_1').handle(Request(1, HOLD), 0.0).actions, (('hold', True),))

    def test_defaults(self):
        self.assertEqual(core.DEADMAN_TIMEOUT_S, 0.5)
        self.assertLess(core.REARM_GAP_S, core.DEADMAN_TIMEOUT_S)


if __name__ == '__main__':
    unittest.main()
