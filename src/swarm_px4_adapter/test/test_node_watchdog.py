"""WP-04b AC-W1 / AC-W2 at the ROS node: what the adapter really publishes to PX4. Needs rclpy, px4_msgs and a built
swarm_interfaces (scripts/tests/wp-04.sh builds it in a throwaway container). The sim clock is replaced by a fake one."""
import math
import unittest

import rclpy
from std_msgs.msg import Bool
from swarm_interfaces.msg import DroneStatus, Setpoint, VehicleCommand, VehicleCommandAck

from swarm_px4_adapter import flight_logic as fl
from swarm_px4_adapter.adapter_node import Px4Adapter


class Capture:
    def __init__(self):
        self.msgs = []

    def publish(self, m):
        self.msgs.append(m)


class NodeWatchdog(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.t = 100.0
        self.n = Px4Adapter()
        self.sp, self.ocm, self.acks, self.status = Capture(), Capture(), Capture(), Capture()
        self.n.pub_sp, self.n.pub_ocm, self.n.pub_ack, self.n.pub_status = self.sp, self.ocm, self.acks, self.status
        self.n.pub_cmd = Capture()
        lg = self.n.logic
        lg.data_clock = lambda: self.t
        lg.on_pose((0.0, 0.0, 15.0, 0.0)); lg.on_status(True, True, False)
        lg.streaming, lg.goal = True, lg.pose                          # post-takeoff hover in Offboard

    def tearDown(self):
        self.n.destroy_node()

    def msg(self, x=20.0, age=0.0, stamped=True):
        m = Setpoint(); m.meta.frame_id = "map"; m.type = Setpoint.TYPE_POSITION; m.yaw = math.nan
        m.position.x, m.position.y, m.position.z = x, 0.0, 15.0
        if stamped:
            ns = int(round((self.t - age) * 1e9))
            m.meta.measurement_time.sec, m.meta.measurement_time.nanosec = divmod(ns, 10**9)
        return m

    def run_for(self, secs, feed=False, **kw):
        for _ in range(int(round(secs * fl.STREAM_HZ))):
            self.t += 1.0 / fl.STREAM_HZ
            if feed:
                self.n._on_setpoint(self.msg(**kw))
            self.n._stream(); self.n.logic.tick()

    def test_gate_silence_stops_trajectory_setpoints(self):
        self.run_for(1.0, feed=True)
        self.assertEqual(len(self.sp.msgs), 20)
        self.assertAlmostEqual(self.sp.msgs[-1].position[1], 20.0, places=4)       # NED east = ENU x
        self.sp.msgs.clear(); self.ocm.msgs.clear()
        self.run_for(fl.GATED_TIMEOUT_S - 0.05)
        self.assertTrue(self.sp.msgs)
        self.run_for(0.1)
        self.sp.msgs.clear(); self.ocm.msgs.clear()
        self.run_for(5.0)
        self.assertEqual((len(self.sp.msgs), len(self.ocm.msgs)), (0, 0))
        self.assert_latched("gated_setpoint_stale")

    def test_fresh_setpoint_resumes_inside_grace(self):
        self.run_for(1.0, feed=True)
        self.run_for(fl.GATED_TIMEOUT_S + 0.2); self.sp.msgs.clear()
        self.run_for(1.0, feed=True, x=21.0)
        self.assertEqual(len(self.sp.msgs), 20)
        self.assertAlmostEqual(self.sp.msgs[-1].position[1], 21.0, places=4)
        self.assertEqual(self.acks.msgs, [])

    def test_unstamped_and_old_messages_are_not_followed(self):
        self.n._on_setpoint(self.msg(stamped=False))
        self.n._on_setpoint(self.msg(age=0.6))
        self.assertFalse(self.n.logic.following)
        self.assertEqual(self.n.logic.goal[0], 0.0)

    def test_expired_valid_until_is_not_followed(self):
        m = self.msg(); m.meta.valid_until.sec = 99
        self.n._on_setpoint(m)
        self.assertFalse(self.n.logic.following)

    def test_fallback_request_latches_and_reports(self):
        self.run_for(1.0, feed=True)
        self.n._on_fallback_request(Bool(data=True))
        self.sp.msgs.clear(); self.ocm.msgs.clear()
        self.run_for(3.0, feed=True)
        self.assertEqual((len(self.sp.msgs), len(self.ocm.msgs)), (0, 0))
        self.assert_latched("fallback_request")

    def assert_latched(self, reason):
        self.n._publish_status()
        s = self.status.msgs[-1]
        self.assertEqual(s.health, DroneStatus.HEALTH_CRITICAL)
        self.assertIn("fallback_active", s.health_flags)
        self.assertIn(f"fallback_reason={reason}", s.health_flags)
        self.assertNotIn("offboard_stream_on", s.health_flags)
        self.assertEqual(len(self.acks.msgs), 1)
        a = self.acks.msgs[0]
        self.assertEqual((a.command, a.stage), (VehicleCommand.CMD_HOLD, VehicleCommandAck.STAGE_FAILED))
        self.assertIn(reason, a.detail)
        self.assertEqual(self.n.pub_cmd.msgs, [])                      # no PX4 command: the failsafe is PX4's own


if __name__ == "__main__":
    unittest.main()
