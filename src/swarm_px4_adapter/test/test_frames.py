"""AC5: NED<->ENU round-trip unit tests (unittest-compatible; also runs under pytest)."""
import math, random, unittest
from swarm_px4_adapter import frames as f


class TestFrames(unittest.TestCase):
    def test_axes(self):
        self.assertEqual(f.ned_to_enu(1, 0, 0), (0, 1, 0))     # north -> +y
        self.assertEqual(f.ned_to_enu(0, 1, 0), (1, 0, 0))     # east -> +x
        self.assertEqual(f.ned_to_enu(0, 0, 1), (0, 0, -1))    # down -> -z
        self.assertAlmostEqual(f.yaw_ned_to_enu(0.0), math.pi / 2)          # facing north = +y axis = 90 deg
        self.assertAlmostEqual(f.yaw_ned_to_enu(math.pi / 2), 0.0)          # facing east = +x axis
        self.assertAlmostEqual(f.yaw_ned_to_enu(math.pi), -math.pi / 2)         # facing south = -y axis

    def test_position_round_trip(self):
        rnd = random.Random(1)
        for _ in range(500):
            v = [rnd.uniform(-500, 500) for _ in range(3)]
            o = [rnd.uniform(-100, 100) for _ in range(3)]
            enu = f.local_ned_to_map_enu(*v, o)
            back = f.map_enu_to_local_ned(*enu, o)
            for a, b in zip(v, back):
                self.assertAlmostEqual(a, b, places=9)
            for a, b in zip(v, f.enu_to_ned(*f.ned_to_enu(*v))):
                self.assertAlmostEqual(a, b, places=12)

    def test_yaw_round_trip(self):
        rnd = random.Random(2)
        for _ in range(500):
            y = rnd.uniform(-math.pi, math.pi)
            self.assertAlmostEqual(f.wrap_pi(f.yaw_enu_to_ned(f.yaw_ned_to_enu(y)) - y), 0.0, places=9)
            self.assertAlmostEqual(f.wrap_pi(f.yaw_ned_to_enu(f.yaw_enu_to_ned(y)) - y), 0.0, places=9)

    def _rand_q(self, rnd):
        q = [rnd.gauss(0, 1) for _ in range(4)]
        n = math.sqrt(sum(c * c for c in q))
        q = tuple(c / n for c in q)
        return q if q[0] >= 0 else tuple(-c for c in q)

    def test_quaternion_round_trip(self):
        rnd = random.Random(3)
        for _ in range(500):
            q = self._rand_q(rnd)
            back = f.quat_enu_flu_to_ned_frd(f.quat_ned_frd_to_enu_flu(q))
            for a, b in zip(q, back):
                self.assertAlmostEqual(a, b, places=9)

    def test_level_heading_north_is_enu_yaw_90(self):
        # FRD body level, heading north in NED == identity quaternion. In ENU/FLU that is yaw +90 deg, level.
        q = f.quat_ned_frd_to_enu_flu((1.0, 0.0, 0.0, 0.0))
        self.assertAlmostEqual(f.quat_yaw_enu(q), math.pi / 2, places=9)
        # heading east in NED: yaw_ned = +90 deg about down axis -> q = (cos45, 0, 0, sin45)
        c = math.cos(math.pi / 4)
        q = f.quat_ned_frd_to_enu_flu((c, 0.0, 0.0, c))
        self.assertAlmostEqual(f.quat_yaw_enu(q), 0.0, places=9)
        self.assertAlmostEqual(f.wrap_pi(f.quat_yaw_enu(q) - f.yaw_ned_to_enu(math.pi / 2)), 0.0, places=9)


if __name__ == "__main__":
    unittest.main()
