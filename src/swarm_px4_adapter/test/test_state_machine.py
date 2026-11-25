"""Off-SITL unit tests of the adapter command state machine (review finding F1). Fake clock + fake PX4 outputs; no ROS needed."""
import unittest

from swarm_px4_adapter import flight_logic as fl

GROUND = (14.0, -22.0, 0.0, 0.0)


class FakeIo:
    def __init__(self):
        self.sent, self.acks = [], []

    def set_mode_hold(self): self.sent.append("mode_hold")
    def set_mode_offboard(self): self.sent.append("mode_offboard")
    def arm(self): self.sent.append("arm")
    def disarm(self): self.sent.append("disarm")
    def nav_land(self): self.sent.append("land")
    def ack(self, c, stage, detail=""): self.acks.append((c["id"], stage, detail))
    def fallback_latched(self, reason): self.sent.append(f"fallback:{reason}")


class Base(unittest.TestCase):
    def setUp(self):
        self.t = 100.0
        self.io = FakeIo()
        self.sm = fl.FlightLogic(self.io, lambda: self.t)
        self.armed, self.mode, self.landed = False, "other", True
        self.streamed = 0
        self.sm.on_pose(GROUND)
        self.feed()

    def feed(self):
        self.sm.on_status(self.armed, self.mode == "offboard", self.mode == "hold")
        if self.landed is not None:
            self.sm.on_land_detected(self.landed)

    def run_for(self, secs):
        for _ in range(int(round(secs * fl.STREAM_HZ))):
            self.t += 1.0 / fl.STREAM_HZ
            self.feed()
            if self.sm.stream_goal() is not None:
                self.streamed += 1
            self.sm.tick()

    def cmd(self, name, cid=None, alt=0.0):
        cid = cid or name
        self.sm.command({"cmd": name, "id": cid, "alt_m": alt})
        return cid

    def final(self, cid):
        return [(s, d) for i, s, d in self.io.acks if i == cid and s != "received"]

    def arm_on_ground(self):
        self.cmd("arm"); self.mode = "hold"; self.run_for(0.2); self.armed = True; self.run_for(0.2)

    def fly(self, alt=15.0):
        self.cmd("takeoff", alt=alt); self.run_for(0.7)
        self.armed, self.mode = True, "offboard"; self.run_for(0.2)
        self.landed = False; self.sm.on_pose((14.0, -22.0, alt, 0.0)); self.run_for(0.2)
        self.io.sent.clear()


class TestArm(Base):
    def test_arm_only_armed_and_grounded_never_offboard(self):
        self.cmd("arm")
        self.assertEqual(self.io.sent, ["mode_hold"])            # not armed until Hold is confirmed
        self.mode = "hold"; self.run_for(0.2)
        self.assertEqual(self.io.sent, ["mode_hold", "arm"])
        self.armed = True; self.run_for(5.0)
        self.assertEqual(self.final("arm"), [("completed", "armed_on_ground")])
        self.assertNotIn("mode_offboard", self.io.sent)
        self.assertFalse(self.sm.streaming)
        self.assertIsNone(self.sm.goal)
        self.assertEqual(self.streamed, 0)                       # no proof-of-life, no climb setpoint
        self.assertFalse(self.sm.accepts_setpoint())

    def test_arm_times_out_without_hold_and_never_arms(self):
        self.cmd("arm"); self.run_for(fl.ARM_TIMEOUT_S + 1)
        self.assertEqual(self.final("arm"), [("failed", "timeout")])
        self.assertEqual(set(self.io.sent), {"mode_hold"})

    def test_arm_rejected_without_land_state(self):
        self.t += fl.LAND_STATE_MAX_AGE_S + 1
        self.cmd("arm")
        self.assertEqual(self.final("arm"), [("rejected", "land_state_unknown")])
        self.assertEqual(self.io.sent, [])

    def test_arm_while_flying_does_not_change_mode_or_stream(self):
        self.fly()
        self.cmd("arm", "again")
        self.assertEqual(self.final("again"), [("rejected", "airborne")])
        self.assertEqual(self.io.sent, [])
        self.assertTrue(self.sm.streaming)

    def test_busy_rejects_second_command(self):
        self.cmd("arm"); self.cmd("takeoff", alt=15.0)
        self.assertEqual(self.final("takeoff"), [("rejected", "busy_with=arm")])
        self.assertFalse(self.sm.streaming)


class TestTakeoff(Base):
    def check_climb(self):
        self.run_for(0.4)
        self.assertNotIn("mode_offboard", self.io.sent)          # pre-stream before the mode request
        self.assertTrue(self.sm.streaming)
        self.run_for(0.3)
        self.assertIn("mode_offboard", self.io.sent)
        self.assertIn("arm", self.io.sent)
        self.assertEqual(self.sm.goal, GROUND)                   # no climb until armed in Offboard
        self.armed, self.mode = True, "offboard"; self.run_for(0.2)
        self.assertEqual(self.sm.goal[2], 15.0)
        self.assertEqual(self.final("takeoff"), [])
        self.landed = False; self.sm.on_pose((14.0, -22.0, 14.5, 0.0)); self.run_for(0.2)
        self.assertEqual(self.final("takeoff"), [("completed", "alt=14.50")])
        before = self.streamed; self.run_for(2.0)
        self.assertEqual(self.streamed - before, int(2.0 * fl.STREAM_HZ))   # proof-of-life continues in flight
        self.assertTrue(self.sm.accepts_setpoint())

    def test_takeoff_from_disarmed(self):
        self.cmd("takeoff", alt=15.0)
        self.check_climb()

    def test_takeoff_after_bare_arm(self):
        self.arm_on_ground(); self.io.sent.clear()
        self.cmd("takeoff", alt=15.0)
        self.check_climb()

    def test_altitude_out_of_range(self):
        self.cmd("takeoff", alt=60.0)
        self.assertEqual(self.final("takeoff")[0][0], "rejected")
        self.assertFalse(self.sm.streaming)

    def test_failed_takeoff_stops_stream(self):
        self.cmd("takeoff", alt=15.0); self.run_for(fl.ARM_TIMEOUT_S + 1)
        self.assertEqual(self.final("takeoff"), [("failed", "timeout")])
        self.assertFalse(self.sm.streaming)

    def test_hold_sets_current_pose_and_keeps_stream(self):
        self.fly()
        self.sm.on_pose((1.0, 2.0, 15.0, 0.5)); self.cmd("hold")
        self.assertEqual(self.sm.goal, (1.0, 2.0, 15.0, 0.5))
        self.assertTrue(self.sm.streaming)


class TestDisarm(Base):
    def test_landed_disarm_is_commanded_and_confirmed(self):
        self.arm_on_ground(); self.io.sent.clear()
        self.cmd("disarm")
        self.assertEqual(self.io.sent, ["disarm"])
        self.assertEqual(self.final("disarm"), [])               # not complete until PX4 reports disarmed
        self.armed = False; self.run_for(0.2)
        self.assertEqual(self.final("disarm"), [("completed", "disarmed")])
        self.assertEqual(self.streamed, 0)

    def test_grounded_in_offboard_keeps_stream_until_disarm_confirmed(self):
        self.fly(); self.landed = True; self.feed()
        self.cmd("disarm")
        before = self.streamed; self.run_for(1.0)
        self.assertTrue(self.sm.streaming)
        self.assertEqual(self.streamed - before, int(fl.STREAM_HZ))
        self.armed = False; self.run_for(0.2)
        self.assertEqual(self.final("disarm"), [("completed", "disarmed")])
        self.assertFalse(self.sm.streaming)

    def test_denied_disarm_fails_and_keeps_stream(self):
        self.fly(); self.landed = True; self.feed()
        self.cmd("disarm"); self.run_for(fl.DISARM_TIMEOUT_S + 1)
        self.assertEqual(self.final("disarm"), [("failed", "timeout")])
        self.assertTrue(self.sm.streaming)

    def test_airborne_disarm_rejected_with_no_side_effects(self):
        self.fly()
        goal = self.sm.goal
        self.cmd("disarm"); before = self.streamed; self.run_for(2.0)
        self.assertEqual(self.final("disarm"), [("rejected", "airborne_use_land")])
        self.assertEqual(self.io.sent, [])
        self.assertTrue(self.sm.streaming)
        self.assertEqual(self.sm.goal, goal)
        self.assertEqual(self.streamed - before, int(2.0 * fl.STREAM_HZ))
        self.assertIsNone(self.sm.pending)

    def test_low_altitude_airborne_uses_land_detector_not_height(self):     # review finding F2
        self.fly(); self.sm.on_pose((14.0, -22.0, 0.2, 0.0))
        self.cmd("disarm")
        self.assertEqual(self.final("disarm"), [("rejected", "airborne_use_land")])

    def test_stale_land_state_rejected(self):
        self.fly(); self.landed = None; self.run_for(fl.LAND_STATE_MAX_AGE_S + 1); self.io.sent.clear()
        self.cmd("disarm")
        self.assertEqual(self.final("disarm"), [("rejected", "land_state_unknown")])
        self.assertEqual(self.io.sent, [])
        self.assertTrue(self.sm.streaming)

    def test_already_disarmed(self):
        self.cmd("disarm")
        self.assertEqual(self.final("disarm"), [("completed", "already_disarmed")])
        self.assertEqual(self.io.sent, [])


class TestLand(Base):
    def test_stream_stays_on_until_px4_leaves_offboard(self):
        self.fly()
        self.cmd("land"); self.run_for(1.0)
        self.assertIn("land", self.io.sent)
        self.assertTrue(self.sm.streaming)
        self.assertFalse(self.sm.accepts_setpoint())
        self.mode = "other"; self.run_for(0.2)
        self.assertFalse(self.sm.streaming)
        self.assertEqual(self.final("land"), [])
        self.landed, self.armed = True, False; self.run_for(0.2)
        self.assertEqual(self.final("land"), [("completed", "disarmed_after_land")])

    def test_land_preempts_takeoff(self):
        self.cmd("takeoff", alt=15.0); self.cmd("land")
        self.assertEqual(self.final("takeoff"), [("failed", "preempted_by_land")])
        self.assertEqual(self.sm.pending["cmd"], "land")

    def test_external_disarm_stops_stream(self):
        self.fly(); self.armed = False; self.run_for(0.2)
        self.assertFalse(self.sm.streaming)


if __name__ == "__main__":
    unittest.main()
