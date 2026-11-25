"""phase_relay — runs in /uav_N. Republishes the adapter's DroneStatus with the supervisor's mission phase and the control mode.

  in : status (adapter; its phase is fixed at TAKEOFF), agent/phase (UInt8), cmd/mode (String)
  out: agent/status (DroneStatus) — the safety_gate's `status` input is remapped here by the launch, so REQ-SAF-1/2 bands apply in
       MISSION. HUD consumers read the same topic.

Event driven: one output per adapter status, everything else (pose, health, meta times) copied unchanged, so a stalled adapter stays
stalled downstream (REQ-ENV-4). It is a separate process from the agent on purpose: if the agent dies, the gate keeps its pose feed
(autonomy goes stale -> gate HOLD, manual control stays available) and the last phase is kept, so the bands stay applied. If this relay
dies, the gate loses its pose feed -> HOLD_FAILED -> the adapter's watchdog stops the stream and PX4 takes over.
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, UInt8
from swarm_interfaces.msg import DroneStatus

PHASES = (DroneStatus.PHASE_TAKEOFF, DroneStatus.PHASE_MISSION, DroneStatus.PHASE_LANDING)


class PhaseRelay(Node):
    def __init__(self):
        super().__init__('phase_relay')
        self.is_leader = self.declare_parameter('role', 'scout').value == 'leader'
        self.phase = None
        self.manual = False
        self.pub = self.create_publisher(DroneStatus, 'agent/status', 10)
        self.create_subscription(DroneStatus, 'status', self._status, 10)
        self.create_subscription(UInt8, 'agent/phase', self._phase, 10)
        self.create_subscription(String, 'cmd/mode', self._mode, 10)

    def _phase(self, m):
        if m.data in PHASES:
            self.phase = m.data

    def _mode(self, m):
        if m.data == 'AUTONOMY' or (m.data == 'MANUAL_LEADER' and self.is_leader):
            self.manual = m.data == 'MANUAL_LEADER'

    def _status(self, m):
        if self.phase is not None:
            m.phase = self.phase
        m.control_mode = DroneStatus.CONTROL_MANUAL_LEADER if self.manual else DroneStatus.CONTROL_AUTO
        m.meta.provenance = list(m.meta.provenance) + ['phase_relay']
        self.pub.publish(m)


def main():
    rclpy.init()
    n = PhaseRelay()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()
