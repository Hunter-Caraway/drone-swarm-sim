"""WP-04b AC-W1 / AC-W2: gated-input watchdog and fallback latch, off-SITL (fake clock, fake PX4 outputs; no ROS)."""
import unittest

from swarm_px4_adapter import flight_logic as fl
from test_state_machine import Base

DT = 1.0 / fl.STREAM_HZ
GOAL = (30.0, 5.0, 15.0, 0.0)


class Gated(Base):
    def setUp(self):
        super().setUp()
        self.fly()

    def step(self, secs, goal=None, age=0.0, valid_for=float("inf")):
        """Run stream cycles; offer `goal` before each one if given. Returns [(time, streamed goal or None)]."""
        out = []
        for _ in range(int(round(secs / DT))):
            self.t += DT
            self.feed()
            if goal is not None:
                self.sm.on_gated_setpoint(goal, age, valid_for)
            out.append((self.t, self.sm.stream_goal()))
            self.sm.tick()
        return out

    def follow(self):
        self.step(1.0, GOAL)
        self.io.sent.clear()
        self.assertTrue(self.sm.following)

    def fallbacks(self):
        return [s for s in self.io.sent if s.startswith("fallback:")]


class TestWatchdog(Gated):
    def test_limits_are_inside_px4_offboard_loss_time(self):
        com_of_loss_t = 1.0            # WP-01 default, checked in SITL by scripts/tests/wp-04.sh
        self.assertLess(fl.GATED_TIMEOUT_S, com_of_loss_t)
        self.assertLess(fl.RESUME_GRACE_S, com_of_loss_t)

    def test_fresh_stream_is_followed(self):
        out = self.step(3.0, GOAL)
        self.assertTrue(all(g == GOAL for _, g in out))
        self.assertEqual(self.fallbacks(), [])

    def test_absent_input_stops_stream_after_timeout_and_never_restreams(self):
        self.follow()
        last = self.t
        out = self.step(10.0)
        within = [g for t, g in out if t - last <= fl.GATED_TIMEOUT_S - 1e-6]
        after = [g for t, g in out if t - last > fl.GATED_TIMEOUT_S + 1e-6]
        self.assertTrue(within and all(g == GOAL for g in within))
        self.assertTrue(len(after) > 100)
        self.assertEqual([g for g in after if g is not None], [])       # nothing, ever: not the goal, not a substitute
        self.assertIsNone(self.sm.goal)
        self.assertEqual(self.sm.fault, "gated_setpoint_stale")
        self.assertFalse(self.sm.streaming)
        self.assertEqual(self.fallbacks(), ["fallback:gated_setpoint_stale"])

    def test_repeated_old_data_is_stale_input(self):
        self.follow()
        out = self.step(3.0, GOAL, age=fl.GATED_TIMEOUT_S + 0.01)        # messages arrive, their data does not move
        self.assertIsNone(out[-1][1])
        self.assertEqual(self.sm.fault, "gated_setpoint_stale")

    def test_data_age_counts_against_the_timeout(self):
        self.follow()
        self.sm.on_gated_setpoint(GOAL, 0.4)
        self.t += 0.15; self.feed()
        self.assertIsNone(self.sm.stream_goal())

    def test_valid_until_shortens_the_window(self):
        self.follow()
        self.sm.on_gated_setpoint(GOAL, 0.0, 0.1)
        self.t += 0.15; self.feed()
        self.assertIsNone(self.sm.stream_goal())
        self.assertEqual(self.sm.on_gated_setpoint(GOAL, 0.0, -0.01), "stale")

    def test_stale_setpoint_does_not_start_following(self):
        goal = self.sm.goal
        self.assertEqual(self.sm.on_gated_setpoint(GOAL, 2.0), "stale")
        self.assertFalse(self.sm.following)
        self.assertEqual(self.sm.goal, goal)

    def test_fresh_setpoint_within_grace_resumes(self):
        self.follow()
        out = self.step(fl.GATED_TIMEOUT_S + fl.RESUME_GRACE_S / 2)
        self.assertIsNone(out[-1][1])
        self.assertIsNone(self.sm.fault)
        other = (31.0, 6.0, 16.0, 0.1)
        out = self.step(2.0, other)
        self.assertTrue(all(g == other for _, g in out))
        self.assertEqual(self.fallbacks(), [])

    def test_latched_failure_ignores_fresh_setpoints(self):
        self.follow()
        self.step(fl.GATED_TIMEOUT_S + fl.RESUME_GRACE_S + 0.1)
        out = self.step(3.0, GOAL)
        self.assertTrue(all(g is None for _, g in out))
        self.assertEqual(self.sm.on_gated_setpoint(GOAL, 0.0), "fallback_active")
        self.assertEqual(self.fallbacks(), ["fallback:gated_setpoint_stale"])      # reported once

    def test_late_setpoint_cannot_revive_between_timer_calls(self):
        self.follow()
        self.t += 5.0; self.feed()             # no stream_goal / tick call in between
        self.assertEqual(self.sm.on_gated_setpoint(GOAL, 0.0), "fallback_active")
        self.assertIsNone(self.sm.stream_goal())

    def test_px4_leaving_offboard_during_pause_latches_at_once(self):
        self.follow()
        self.step(fl.GATED_TIMEOUT_S + 0.1)
        self.mode = "other"; self.step(DT)
        self.assertEqual(self.sm.fault, "gated_setpoint_stale")

    def test_takeoff_hover_is_not_watched(self):
        out = self.step(10.0)
        self.assertTrue(all(g is not None for _, g in out))
        self.assertIsNone(self.sm.fault)

    def test_takeoff_ignores_gated_input_and_is_not_watched(self):
        self.follow()
        self.cmd("takeoff", "again", alt=20.0)
        self.assertFalse(self.sm.following)
        self.assertIsNotNone(self.sm.on_gated_setpoint(GOAL, 0.0))
        self.run_for(3.0)
        self.assertTrue(self.sm.streaming)
        self.assertEqual(self.sm.goal[2], 20.0)
        self.assertIsNone(self.sm.fault)

    def test_land_owns_its_stream(self):
        self.follow()
        self.cmd("land")
        out = self.step(5.0)                   # PX4 still reports Offboard, no gated input at all
        self.assertTrue(all(g is not None for _, g in out))
        self.assertIsNone(self.sm.fault)
        self.mode = "other"; self.step(0.2)
        self.assertFalse(self.sm.streaming)
        self.assertIsNone(self.sm.fault)

    def test_hold_replaces_gated_goal(self):
        self.follow()
        self.cmd("hold")
        out = self.step(3.0)
        self.assertTrue(all(g == self.sm.pose for _, g in out))
        self.assertIsNone(self.sm.fault)

    def test_hold_rejected_while_stale_and_while_latched(self):
        self.follow()
        self.step(fl.GATED_TIMEOUT_S + 0.1)
        self.cmd("hold", "h1")
        self.assertEqual(self.final("h1"), [("rejected", "gated_setpoint_stale")])
        self.step(2.0)
        self.cmd("hold", "h2")
        self.assertEqual(self.final("h2"), [("rejected", "fallback_active(gated_setpoint_stale)")])

    def test_failed_disarm_does_not_resume_a_dead_gate_goal(self):
        self.follow(); self.landed = True; self.feed()
        self.cmd("disarm")
        self.step(fl.DISARM_TIMEOUT_S + 0.2)
        self.assertEqual(self.final("disarm"), [("failed", "timeout")])
        self.step(fl.RESUME_GRACE_S + 0.2)
        self.assertEqual(self.sm.fault, "gated_setpoint_stale")

    def test_failed_disarm_with_live_gate_keeps_following(self):
        self.follow(); self.landed = True; self.feed()
        self.cmd("disarm")
        self.step(fl.DISARM_TIMEOUT_S + 2.0, GOAL)
        self.assertEqual(self.final("disarm"), [("failed", "timeout")])
        self.assertIsNone(self.sm.fault)
        self.assertTrue(self.sm.following)
        self.assertEqual(self.sm.goal, GOAL)


class TestFallbackRequest(Gated):
    def test_true_stops_stream_and_latches(self):
        self.follow()
        self.sm.on_fallback_request(True)
        self.assertEqual(self.sm.fault, "fallback_request")
        self.assertFalse(self.sm.streaming)
        self.assertIsNone(self.sm.goal)
        self.assertEqual(self.fallbacks(), ["fallback:fallback_request"])
        self.sm.on_fallback_request(True); self.sm.on_fallback_request(False)
        out = self.step(3.0, GOAL)
        self.assertTrue(all(g is None for _, g in out))
        self.assertEqual(self.sm.fault, "fallback_request")
        self.assertEqual(len(self.fallbacks()), 1)

    def test_false_changes_nothing(self):
        self.follow()
        self.sm.on_fallback_request(False)
        self.assertIsNone(self.sm.fault)
        self.assertTrue(self.sm.following)

    def test_applies_to_takeoff_hover(self):
        self.sm.on_fallback_request(True)
        self.assertEqual(self.sm.fault, "fallback_request")
        self.assertIsNone(self.sm.stream_goal())

    def test_deferred_while_takeoff_pending(self):
        self.cmd("takeoff", "again", alt=20.0)
        self.sm.on_fallback_request(True)
        self.assertIsNone(self.sm.fault)
        self.assertTrue(self.sm.streaming)
        self.sm.on_pose((14.0, -22.0, 20.0, 0.0)); self.run_for(0.2)
        self.sm.on_fallback_request(True)
        self.assertEqual(self.sm.fault, "fallback_request")

    def test_land_still_works_and_takeoff_clears_latch(self):
        self.follow()
        self.sm.on_fallback_request(True)
        self.mode = "other"; self.step(0.2)
        self.cmd("land")
        self.assertIn("land", self.io.sent)
        self.landed, self.armed = True, False; self.step(0.2)
        self.assertEqual(self.final("land"), [("completed", "disarmed_after_land")])
        self.assertEqual(self.sm.fault, "fallback_request")           # visible until an operator restarts flight
        self.cmd("takeoff", "again", alt=15.0)
        self.assertIsNone(self.sm.fault)
        self.assertTrue(self.sm.streaming)

    def test_rejected_takeoff_keeps_latch(self):
        self.sm.on_fallback_request(True)
        self.cmd("takeoff", "bad", alt=60.0)
        self.assertEqual(self.sm.fault, "fallback_request")


class TestGroundedIgnoresFallback(Base):
    def test_not_streaming_does_not_latch(self):
        self.sm.on_fallback_request(True)                              # e.g. gate start-up before its first pose
        self.assertIsNone(self.sm.fault)
        self.assertEqual(self.io.sent, [])


if __name__ == "__main__":
    unittest.main()
