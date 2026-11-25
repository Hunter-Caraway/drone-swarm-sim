"""AC1 / AC4 (synthetic input): gamepad mapper chord, deadman, axes (REQ-PAD-1..5). Pure python."""
import unittest

from swarm_operator.core import HOLD, MANUAL_VELOCITY, TOGGLE_MODE, Gateway
from swarm_operator.mapping import CHORD_HOLD_S, LB, MOVE_ARM_S, RB, SEQ_BASE, Mapper

DT = 0.05


class Pad:
    """Feeds the mapper at 20 Hz; optionally closes the loop through a real Gateway for acks."""

    def __init__(self, gw=None):
        self.m, self.gw, self.t, self.out = Mapper(), gw, 0.0, []

    def run(self, secs, lb=0, rb=0, axes=(0, 0, 0, 0)):
        got = []
        for _ in range(round(secs / DT)):
            self.t += DT
            b = [0] * 15
            b[LB], b[RB] = lb, rb
            for r in self.m.on_joy(list(axes) + [0, 0], b, self.t):
                got.append(r)
                if self.gw:
                    res = self.gw.handle(r, self.t)
                    self.m.on_ack(r.seq, res.accepted)
                    self.out.append((r, res))
        return got


def types(reqs):
    return [r.type for r in reqs]


class Chord(unittest.TestCase):
    def test_three_seconds_gives_exactly_one_toggle_and_no_motion(self):
        p = Pad()
        p.run(0.2)
        got = p.run(10.0, lb=1, rb=1, axes=(1, 1, 1, 1))
        self.assertEqual(types(got), [TOGGLE_MODE])

    def test_not_before_three_seconds_and_early_release_cancels(self):
        p = Pad()
        p.run(0.2)
        self.assertEqual(p.run(CHORD_HOLD_S - 0.2, lb=1, rb=1), [])
        self.assertEqual(p.run(1.0, lb=1, axes=(0, 1, 0, 0)), [])          # RB let go early: cancelled, LB still consumed
        p.run(0.2)
        self.assertEqual(p.run(CHORD_HOLD_S - 0.2, lb=1, rb=1), [])        # timer restarted from zero

    def test_both_must_be_released_before_rearm(self):
        p = Pad()
        p.run(0.2)
        p.run(3.2, lb=1, rb=1)
        self.assertEqual(p.run(1.0, lb=1, axes=(0, 1, 0, 0)), [])          # REQ-PAD-3: the chord's LB does not count
        self.assertEqual(p.run(4.0, lb=1, rb=1), [])
        p.run(0.2)
        self.assertEqual(types(p.run(3.2, lb=1, rb=1)), [TOGGLE_MODE])

    def test_held_at_startup_is_ignored(self):
        self.assertEqual(Pad().run(5.0, lb=1, rb=1), [])
        self.assertEqual(Pad().run(2.0, lb=1, axes=(0, 1, 0, 0)), [])


class Movement(unittest.TestCase):
    def manual(self):
        gw = Gateway('uav_1')
        p = Pad(gw)
        p.run(0.2)
        p.run(3.2, lb=1, rb=1)
        p.run(0.2)
        return p, gw

    def test_axes_map_and_scale(self):
        p, _ = self.manual()
        got = [r for r in p.run(1.0, lb=1, axes=(-0.5, 0.5, 0.25, -1.0)) if r.type == MANUAL_VELOCITY]
        r = got[-1]
        self.assertAlmostEqual(r.vx, 1.5)
        self.assertAlmostEqual(r.vy, -1.5)
        self.assertAlmostEqual(r.yaw_rate, 0.25)
        self.assertAlmostEqual(r.climb_rate, -1.5)
        self.assertGreater(r.seq, SEQ_BASE)

    def test_diagonal_stays_within_limit_and_is_accepted(self):
        p, _ = self.manual()
        p.out.clear()
        p.run(1.0, lb=1, axes=(1, 1, 0, 0))
        self.assertTrue(p.out and all(res.accepted for _, res in p.out))

    def test_no_motion_without_lb(self):
        p, _ = self.manual()
        self.assertEqual(p.run(2.0, axes=(1, 1, 1, 1)), [])
        self.assertEqual(p.run(2.0, rb=1, axes=(1, 1, 1, 1)), [])

    def test_near_simultaneous_chord_never_moves(self):
        p, _ = self.manual()
        self.assertEqual(p.run(MOVE_ARM_S - DT, lb=1, axes=(0, 1, 0, 0)), [])
        self.assertEqual(types(p.run(3.2, lb=1, rb=1, axes=(0, 1, 0, 0))), [TOGGLE_MODE])

    def test_release_sends_hold_and_repress_is_accepted(self):
        p, gw = self.manual()
        p.run(1.0, lb=1, axes=(0, 1, 0, 0))
        self.assertEqual(types(p.run(DT)), [HOLD])               # first message after release (50 ms)
        self.assertTrue(gw.held)
        p.out.clear()
        p.run(1.0, lb=1, axes=(0, 1, 0, 0))
        self.assertTrue(p.out and all(res.accepted for _, res in p.out))
        self.assertFalse(gw.held)

    def test_release_in_autonomy_sends_no_hold(self):
        p = Pad(Gateway('uav_1'))
        p.run(0.2)
        p.run(1.0, lb=1, axes=(0, 1, 0, 0))
        self.assertEqual(p.run(0.5), [])

    def test_stale_joy_holds_once_and_needs_fresh_press(self):
        p, gw = self.manual()
        p.run(1.0, lb=1, axes=(0, 1, 0, 0))
        self.assertEqual(p.m.on_timer(p.t + 0.4), [])
        self.assertEqual(types(p.m.on_timer(p.t + 0.6)), [HOLD])    # disconnect: joy_node just stops publishing
        self.assertEqual(p.m.on_timer(p.t + 0.8), [])
        p.t += 2.0
        self.assertEqual(p.run(1.0, lb=1, axes=(0, 1, 0, 0)), [])    # still holding after reconnect: nothing

    def test_short_layout_treated_as_released(self):
        p, _ = self.manual()
        p.run(1.0, lb=1, axes=(0, 1, 0, 0))
        self.assertEqual(types(p.m.on_joy([], [], p.t + DT)), [HOLD])


if __name__ == '__main__':
    unittest.main()
