"""AC1: the real agent and phase_relay nodes against a fake adapter and arbiter (topics, sequencing, manual pause, relay fidelity)."""
import time
import unittest

import _paths
from swarm_agent import supervisor as sv

try:
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from std_msgs.msg import String
    from swarm_interfaces.msg import DroneStatus, Setpoint, VehicleCommand, VehicleCommandAck
except ImportError:
    rclpy = None


@unittest.skipIf(rclpy is None, 'needs ROS and swarm_interfaces')
class Nodes(unittest.TestCase):
    def test_constants_match_interfaces(self):
        self.assertEqual((sv.CMD_ARM, sv.CMD_TAKEOFF, sv.CMD_LAND),
                         (VehicleCommand.CMD_ARM, VehicleCommand.CMD_TAKEOFF, VehicleCommand.CMD_LAND))
        A = VehicleCommandAck
        self.assertEqual((sv.ACK_RECEIVED, sv.ACK_REJECTED, sv.ACK_PX4, sv.ACK_COMPLETED, sv.ACK_FAILED),
                         (A.STAGE_RECEIVED, A.STAGE_REJECTED, A.STAGE_PX4_ACK, A.STAGE_COMPLETED, A.STAGE_FAILED))
        D = DroneStatus
        self.assertEqual((sv.PHASE_TAKEOFF, sv.PHASE_MISSION, sv.PHASE_LANDING),
                         (D.PHASE_TAKEOFF, D.PHASE_MISSION, D.PHASE_LANDING))

    def test_sequence_phase_manual_pause_and_land(self):
        from swarm_agent import agent_node, relay_node
        rclpy.init(args=['--ros-args', '-r', '__ns:=/uav_1', '-p', 'vehicle_id:=uav_1', '-p', f'boundary_yaml:={_paths.BOUNDARY}',
                         '-p', f'patrol_yaml:={_paths.PLAN}', '-p', 'role:=leader'])
        agent, relay = agent_node.AgentNode(), relay_node.PhaseRelay()
        fake = Node('safety_gate')                     # also stands in as adapter + arbiter
        got = {'cmd': [], 'sp': [], 'status': [], 'state': []}
        fake.create_subscription(VehicleCommand, 'adapter/command', got['cmd'].append, 10)
        fake.create_subscription(Setpoint, 'cmd/autonomy', got['sp'].append, 50)
        fake.create_subscription(DroneStatus, 'agent/status', got['status'].append, 50)
        fake.create_subscription(String, 'agent/state', lambda m: got['state'].append(m.data), 50)
        ack_pub = fake.create_publisher(VehicleCommandAck, 'adapter/ack', 10)
        fake.create_subscription(VehicleCommandAck, 'adapter/ack', lambda m: None, 10)
        status_pub = fake.create_publisher(DroneStatus, 'status', 10)
        src_pub = fake.create_publisher(String, 'cmd/active_source', 10)
        mode_pub = fake.create_publisher(String, 'cmd/mode', 10)
        land_pub = fake.create_publisher(VehicleCommand, 'agent/command', 10)

        def feed():
            m = DroneStatus()
            m.meta.measurement_time = fake.get_clock().now().to_msg()
            m.meta.vehicle_id, m.meta.sequence, m.phase, m.alt_agl_m = 'uav_1', 7, DroneStatus.PHASE_TAKEOFF, 35.0
            m.pose.position.x, m.pose.position.y, m.pose.position.z = 14.0, -22.0, 35.0
            status_pub.publish(m)
            src_pub.publish(String(data='HOLD'))
        fake.create_timer(0.05, feed)
        ex = SingleThreadedExecutor()
        for n in (agent, relay, fake):
            ex.add_node(n)

        def wait(pred, timeout=10.0):
            end = time.monotonic() + timeout
            while time.monotonic() < end:
                ex.spin_once(timeout_sec=0.02)
                if pred():
                    return True
            return False

        def ack(c, stage=VehicleCommandAck.STAGE_COMPLETED):
            a = VehicleCommandAck()
            a.vehicle_id, a.command, a.command_id, a.stage = 'uav_1', c.command, c.command_id, stage
            ack_pub.publish(a)

        try:
            self.assertTrue(wait(lambda: len(got['cmd']) == 1))
            arm = got['cmd'][0]
            self.assertEqual((arm.command, arm.vehicle_id), (VehicleCommand.CMD_ARM, 'uav_1'))
            self.assertTrue(arm.meta.measurement_time.sec > 0)
            ack(arm)
            self.assertTrue(wait(lambda: len(got['cmd']) == 2))
            self.assertEqual((got['cmd'][1].command, got['cmd'][1].altitude_m), (VehicleCommand.CMD_TAKEOFF, 35.0))
            wait(lambda: False, 0.5)
            self.assertEqual(got['sp'], [])
            ack(got['cmd'][1])
            self.assertTrue(wait(lambda: len(got['sp']) > 5 and got['status'][-1].phase == DroneStatus.PHASE_MISSION))
            sp = got['sp'][-1]
            self.assertEqual((sp.type, sp.meta.frame_id, list(sp.meta.provenance)), (Setpoint.TYPE_POSITION, 'map', ['swarm_agent']))
            s = got['status'][-1]
            self.assertEqual((s.meta.sequence, s.meta.vehicle_id, s.pose.position.z, s.control_mode),
                             (7, 'uav_1', 35.0, DroneStatus.CONTROL_AUTO))

            mode_pub.publish(String(data='MANUAL_LEADER'))
            self.assertTrue(wait(lambda: got['state'][-1] == 'PATROL MANUAL_PAUSED'))
            wait(lambda: False, 0.3)
            n = len(got['sp'])
            wait(lambda: False, 1.0)
            self.assertEqual(len(got['sp']), n)
            self.assertEqual((got['status'][-1].control_mode, got['status'][-1].phase),
                             (DroneStatus.CONTROL_MANUAL_LEADER, DroneStatus.PHASE_MISSION))
            mode_pub.publish(String(data='AUTONOMY'))
            self.assertTrue(wait(lambda: len(got['sp']) > n + 5))

            wrong = VehicleCommand(vehicle_id='uav_2', command=VehicleCommand.CMD_LAND)
            land_pub.publish(wrong)
            wait(lambda: False, 0.3)
            self.assertEqual(len(got['cmd']), 2)
            land_pub.publish(VehicleCommand(vehicle_id='uav_1', command=VehicleCommand.CMD_LAND))
            self.assertTrue(wait(lambda: len(got['cmd']) == 3 and got['status'][-1].phase == DroneStatus.PHASE_LANDING))
            self.assertEqual(got['cmd'][2].command, VehicleCommand.CMD_LAND)
        finally:
            for n in (agent, relay, fake):
                n.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    unittest.main()
