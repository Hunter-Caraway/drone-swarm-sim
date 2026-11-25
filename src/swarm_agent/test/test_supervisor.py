"""AC1: supervisor state machine (wait -> arm -> takeoff -> MISSION/patrol; manual pause; land), no ROS, no simulator."""
import unittest

import _paths  # noqa: F401
from swarm_agent import patrol as pt
from swarm_agent import supervisor as sv

PLAN = pt.load_plan(_paths.PLAN)
FENCE = pt.load_fence(_paths.BOUNDARY)
POSE = (14.0, -22.0, 35.0)


def make(vid='uav_1'):
    return sv.Supervisor(PLAN.vehicles[vid], PLAN.lookahead_m, FENCE)


def step(s, t, ready=True, pose=POSE):
    return s.tick(t, ready, pose)


def done(s, cmd, t, stage=sv.ACK_COMPLETED, detail=''):
    s.on_ack(cmd.command_id, stage, detail, t)


def to_patrol(s):
    (arm,), _ = step(s, 0.0)
    done(s, arm, 1.0)
    (takeoff,), _ = step(s, 1.0)
    done(s, takeoff, 20.0)
    return step(s, 20.0)


class StateMachine(unittest.TestCase):
    def test_nominal_sequence(self):
        s = make()
        self.assertEqual((s.state, s.phase), (sv.WAIT, None))
        self.assertEqual(step(s, 0.0, ready=False), ([], None))
        (arm,), sp = step(s, 1.0)
        self.assertEqual((arm.command, s.state, s.phase, sp), (sv.CMD_ARM, sv.ARMING, None, None))
        self.assertEqual(step(s, 1.05)[0], [])                         # no repeat while pending
        s.on_ack(arm.command_id, sv.ACK_RECEIVED, '', 1.1)
        self.assertEqual(s.state, sv.ARMING)
        done(s, arm, 1.2)
        (takeoff,), sp = step(s, 1.2)                                  # same instant: before PX4's preflight auto-disarm
        self.assertEqual((takeoff.command, takeoff.altitude_m, s.phase, sp), (sv.CMD_TAKEOFF, 35.0, sv.PHASE_TAKEOFF, None))
        done(s, takeoff, 18.0)
        cmds, sp = step(s, 18.0)
        self.assertEqual((cmds, s.state, s.phase), ([], sv.PATROL, sv.PHASE_MISSION))
        self.assertIsNotNone(sp)

    def test_start_delay_restarts_if_readiness_drops(self):
        s = make('uav_3')                                              # 20 s delay
        self.assertEqual(step(s, 0.0)[0], [])
        self.assertEqual(step(s, 19.0, ready=False)[0], [])
        self.assertEqual(step(s, 21.0)[0], [])
        self.assertEqual(step(s, 40.0)[0], [])
        self.assertEqual(step(s, 41.1)[0][0].command, sv.CMD_ARM)

    def test_arm_retries_then_gives_up(self):
        s, t = make(), 0.0
        for k in range(sv.ARM_ATTEMPTS):
            (arm,), _ = step(s, t)
            done(s, arm, t, sv.ACK_FAILED, 'timeout')
            self.assertEqual(step(s, t + 1.0)[0], [])                  # waits before retrying
            t += sv.ARM_RETRY_S + 0.1
        self.assertEqual(s.state, sv.FAILED)
        self.assertEqual(step(s, t + 100)[0], [])

    def test_airborne_arm_refusal_never_reports_a_phase(self):
        s = make()
        (arm,), _ = step(s, 0.0)
        done(s, arm, 0.1, sv.ACK_REJECTED, 'airborne')
        self.assertEqual((s.state, s.phase), (sv.FAILED, None))

    def test_takeoff_failure_rearms_and_missing_final_ack_fails(self):
        s = make()
        (arm,), _ = step(s, 0.0)
        done(s, arm, 0.1)
        (takeoff,), _ = step(s, 0.1)
        done(s, takeoff, 5.0, sv.ACK_FAILED, 'timeout')
        self.assertEqual(s.state, sv.ARMING)
        (arm2,), _ = step(s, 20.0)
        done(s, arm2, 20.1)
        step(s, 20.1)
        self.assertEqual(step(s, 20.2 + sv.TAKEOFF_ACK_TIMEOUT_S)[0], [])
        self.assertEqual(s.state, sv.FAILED)

    def test_stale_ack_ignored(self):
        s = make()
        (arm,), _ = step(s, 0.0)
        s.on_ack('someone-else', sv.ACK_COMPLETED, '', 0.1)
        self.assertEqual(s.state, sv.ARMING)

    def test_no_setpoint_without_pose(self):
        s = make()
        to_patrol(s)
        self.assertIsNone(step(s, 21.0, ready=False, pose=None)[1])

    def test_manual_pauses_leader_only_and_resume_rejoins_from_the_new_pose(self):
        s = make()
        to_patrol(s)
        first = s.follower
        s.set_mode(sv.MANUAL_LEADER)
        for t in range(21, 30):
            self.assertIsNone(step(s, float(t))[1])
        self.assertEqual((s.state, s.phase), (sv.PATROL, sv.PHASE_MISSION))
        s.set_mode(sv.AUTONOMY)
        away = (45.0, -5.0, 31.0)
        sp = step(s, 30.0, pose=away)[1]
        self.assertIsNot(s.follower, first)
        self.assertEqual(s.follower.lead.pts[0], away)
        self.assertLessEqual(max(abs(sp[0] - 45.0), abs(sp[1] + 5.0)), 1e-6)       # climbs in place first
        self.assertGreater(sp[2], 31.0)

    def test_scout_ignores_manual_mode(self):
        s = make('uav_2')
        s.set_mode(sv.MANUAL_LEADER)
        self.assertFalse(s.manual)
        s.set_mode('nonsense')
        self.assertEqual(s.mode, sv.AUTONOMY)

    def test_land_from_patrol_with_retry(self):
        s = make()
        to_patrol(s)
        s.request_land()
        (land,), sp = step(s, 30.0)
        self.assertEqual((land.command, s.phase, sp), (sv.CMD_LAND, sv.PHASE_LANDING, None))
        done(s, land, 31.0, sv.ACK_FAILED, 'timeout')
        self.assertEqual(step(s, 31.5)[0], [])
        (land2,), _ = step(s, 31.0 + sv.LAND_RETRY_S)
        done(s, land2, 60.0)
        self.assertEqual((s.state, s.phase), (sv.LANDED, sv.PHASE_LANDING))
        s.request_land()
        self.assertEqual(step(s, 61.0), ([], None))

    def test_land_during_takeoff_preempts(self):
        s = make()
        (arm,), _ = step(s, 0.0)
        done(s, arm, 0.1)
        (takeoff,), _ = step(s, 0.1)
        s.request_land()
        (land,), _ = step(s, 2.0)
        self.assertEqual(land.command, sv.CMD_LAND)
        done(s, takeoff, 2.1, sv.ACK_FAILED, 'preempted_by_land')
        self.assertEqual(s.state, sv.LANDING)


if __name__ == '__main__':
    unittest.main()
