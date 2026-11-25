"""AC1 (node level, no simulator): real gateway + shaper + mapper nodes on the ROS graph; the vehicle side is faked.
Also feeds synthetic sensor_msgs/Joy (AC4 path without a controller). Needs a built swarm_interfaces."""
import math
import time
import unittest

try:
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from sensor_msgs.msg import Joy
    from std_msgs.msg import Bool, String
    from swarm_interfaces.msg import DroneStatus, OperatorAck, OperatorRequest, Setpoint
except ImportError:          # pragma: no cover - pure-python environments
    rclpy = None


@unittest.skipIf(rclpy is None, 'ROS / swarm_interfaces not available')
class Graph(unittest.TestCase):
    def setUp(self):
        from swarm_operator.gateway_node import GatewayNode
        from swarm_operator.mapper_node import MapperNode
        from swarm_operator.shaper_node import ShaperNode
        rclpy.init(args=['--ros-args', '-r', 'velocity_shaper:__ns:=/uav_1'])
        self.nodes = [GatewayNode(), ShaperNode(), MapperNode(), Node('probe')]
        self.probe = p = self.nodes[-1]
        self.acks, self.modes, self.holds, self.vel, self.pos, self.other = [], [], [], [], [], []
        p.create_subscription(OperatorAck, '/operator/ack', self.acks.append, 100)
        p.create_subscription(String, '/uav_1/cmd/mode', lambda m: self.modes.append(m.data), 10)
        p.create_subscription(Bool, '/uav_1/cmd/supervisor_hold', lambda m: self.holds.append(m.data), 10)
        p.create_subscription(Setpoint, '/uav_1/cmd/manual_velocity', self.vel.append, 100)
        p.create_subscription(Setpoint, '/uav_1/cmd/manual_leader', self.pos.append, 100)
        for t in ('mode', 'supervisor_hold', 'manual_leader'):
            p.create_subscription(String if t == 'mode' else Bool if t == 'supervisor_hold' else Setpoint,
                                  f'/uav_2/cmd/{t}', self.other.append, 10)
        self.req = p.create_publisher(OperatorRequest, '/operator/request', 100)
        self.joy = p.create_publisher(Joy, 'joy', 100)
        self.status = p.create_publisher(DroneStatus, '/uav_1/status', 10)
        self.ex = SingleThreadedExecutor()
        for n in self.nodes:
            self.ex.add_node(n)
        self.seq = 0
        self.spin(1.0)

    def tearDown(self):
        for n in self.nodes:
            n.destroy_node()
        rclpy.shutdown()

    def spin(self, secs):
        end = time.monotonic() + secs
        while time.monotonic() < end:
            self.ex.spin_once(timeout_sec=0.01)

    def send_status(self):
        m = DroneStatus()
        m.meta.measurement_time = self.probe.get_clock().now().to_msg()
        m.pose.position.x, m.pose.position.y, m.pose.position.z = 10.0, 20.0, 35.0
        m.pose.orientation.z, m.pose.orientation.w = math.sin(math.pi / 4), math.cos(math.pi / 4)
        self.status.publish(m)

    def send(self, kind, wait=0.15, **kw):
        self.seq += 1
        m = OperatorRequest(seq=self.seq, type=kind)
        for k, v in kw.items():
            if k in ('vx', 'vy'):
                setattr(m.velocity, k[1], v)
            else:
                setattr(m, k, v)
        self.req.publish(m)
        self.spin(wait)
        return next((a for a in self.acks if a.seq == self.seq), None)

    def test_enum_values_match_interfaces(self):
        from swarm_operator import core
        for name in core.TYPE_NAMES:
            self.assertEqual(getattr(core, name), getattr(OperatorRequest, 'TYPE_' + name))

    def test_gateway_topics_meta_shaper_and_deadman(self):
        a = self.send(OperatorRequest.TYPE_TOGGLE_MODE)
        self.assertTrue(a.accepted, a.reason)
        self.assertEqual(self.modes, ['MANUAL_LEADER'])
        self.send_status()
        self.spin(0.1)
        a = self.send(OperatorRequest.TYPE_MANUAL_VELOCITY, vx=2.0, climb_rate=0.5)
        self.assertTrue(a.accepted, a.reason)
        self.assertEqual((len(self.vel), len(self.pos)), (1, 1))
        v, s = self.vel[0], self.pos[0]
        self.assertEqual((v.type, v.meta.vehicle_id, v.meta.frame_id), (Setpoint.TYPE_VELOCITY, 'operator', 'map'))
        self.assertAlmostEqual(v.velocity.x, 2.0)
        self.assertAlmostEqual(v.velocity.z, 0.5)
        self.assertGreater(v.meta.measurement_time.sec, 0)
        ns = lambda t: t.sec * 10**9 + t.nanosec
        self.assertEqual(ns(v.meta.valid_until) - ns(v.meta.measurement_time), 500_000_000)
        self.assertEqual(s.type, Setpoint.TYPE_POSITION)
        self.assertEqual((s.meta.measurement_time, s.meta.valid_until), (v.meta.measurement_time, v.meta.valid_until))
        self.assertAlmostEqual(s.position.x, 10.0, places=4)          # heading +y: forward moves +y
        self.assertAlmostEqual(s.position.y, 22.1, places=4)
        self.assertAlmostEqual(s.position.z, 35.5, places=4)
        self.assertEqual(list(s.meta.provenance), ['operator_gateway', 'velocity_shaper'])
        self.spin(1.0)                                                # released: nothing further is emitted
        self.assertEqual((len(self.vel), len(self.pos)), (1, 1))
        self.assertTrue(self.send(OperatorRequest.TYPE_HOLD).accepted)
        self.assertEqual(self.holds, [True])
        a = self.send(OperatorRequest.TYPE_RELEASE_DRONE, drone_id='uav_2')
        self.assertFalse(a.accepted)
        self.assertIn('unsupported', a.reason)
        self.assertFalse(self.send(OperatorRequest.TYPE_TOGGLE_MODE, drone_id='uav_2').accepted)
        self.assertEqual(self.other, [])                              # nothing ever reaches another vehicle

    def test_shaper_drops_without_fresh_status(self):
        self.send(OperatorRequest.TYPE_TOGGLE_MODE)
        self.assertTrue(self.send(OperatorRequest.TYPE_MANUAL_VELOCITY, vx=1.0).accepted)
        self.assertEqual((len(self.vel), len(self.pos)), (1, 0))

    def test_synthetic_joy_chord_then_lb_velocity(self):
        def pad(secs, lb=0, rb=0, fwd=0.0):
            end = time.monotonic() + secs
            while time.monotonic() < end:
                b = [0] * 15
                b[9], b[10] = lb, rb
                self.send_status()
                self.joy.publish(Joy(axes=[0.0, fwd, 0.0, 0.0, 0.0, 0.0], buttons=b))
                self.spin(0.05)
        pad(0.3)
        pad(3.4, lb=1, rb=1, fwd=1.0)
        self.assertEqual((self.modes, len(self.vel)), (['MANUAL_LEADER'], 0))
        pad(0.4)
        pad(1.0, lb=1, fwd=1.0)
        self.assertGreater(len(self.pos), 5)
        self.assertAlmostEqual(self.vel[-1].velocity.x, 3.0, places=4)
        pad(0.4)
        self.assertEqual(self.holds[-1:], [True])
        self.assertTrue(all(a.accepted for a in self.acks), [a.reason for a in self.acks if not a.accepted])


if __name__ == '__main__':
    unittest.main()
