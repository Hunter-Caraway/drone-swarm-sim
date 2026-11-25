"""AC1: manual velocity -> short-lead position setpoint (heading-relative, held axes). Pure python."""
import math
import unittest

from swarm_operator.shaping import LEAD_XY_S, LEAD_YAW_S, LEAD_Z_S, Shaper, yaw_from_quat


class Shaping(unittest.TestCase):
    def assertPose(self, got, want):
        for g, w in zip(got, want):
            self.assertAlmostEqual(g, w, places=6)

    def test_forward_is_heading_relative(self):
        self.assertPose(Shaper().shape((2, 0, 0, 0), (1, 2, 35, 0.0), 0.0), (1 + 2 * LEAD_XY_S, 2, 35, 0.0))
        self.assertPose(Shaper().shape((2, 0, 0, 0), (1, 2, 35, math.pi / 2), 0.0), (1, 2 + 2 * LEAD_XY_S, 35, math.pi / 2))

    def test_left_is_positive_y_at_zero_heading(self):
        self.assertPose(Shaper().shape((0, 1, 0, 0), (0, 0, 30, 0), 0.0), (0, LEAD_XY_S, 30, 0))

    def test_climb_and_yaw(self):
        self.assertPose(Shaper().shape((0, 0, 1.5, 0.5), (0, 0, 30, 3.1), 0.0),
                        (0, 0, 30 + 1.5 * LEAD_Z_S, math.remainder(3.1 + 0.5 * LEAD_YAW_S, 2 * math.pi)))

    def test_zero_axes_hold_latched_values_not_drifting_estimate(self):
        s = Shaper()
        s.shape((0, 0, 0, 0), (5, 6, 35, 1.0), 0.0)
        self.assertPose(s.shape((0, 0, 0, 0), (5.4, 6.3, 34.2, 1.2), 0.1), (5, 6, 35, 1.0))

    def test_straight_line_uses_held_heading(self):
        s = Shaper()
        s.shape((2, 0, 0, 0), (0, 0, 35, 0.0), 0.0)
        out = s.shape((2, 0, 0, 0), (1, 0, 35, 0.2), 0.1)
        self.assertPose(out, (1 + 2 * LEAD_XY_S, 0, 35, 0.0))

    def test_gap_forgets_latches(self):
        s = Shaper()
        s.shape((0, 0, 0, 0), (5, 6, 35, 1.0), 0.0)
        self.assertPose(s.shape((0, 0, 0, 0), (9, 9, 30, 0.0), 2.0), (9, 9, 30, 0.0))

    def test_no_envelope_clamp_here(self):
        # the ceiling and fence are the safety_gate's job; the shaper must not hide an out-of-envelope command
        self.assertGreater(Shaper().shape((0, 0, 1.5, 0), (0, 0, 49.5, 0), 0.0)[2], 50.0)

    def test_yaw_from_quat(self):
        self.assertAlmostEqual(yaw_from_quat(0, 0, math.sin(0.35), math.cos(0.35)), 0.7)


if __name__ == '__main__':
    unittest.main()
