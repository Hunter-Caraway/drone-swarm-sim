#!/usr/bin/env python3
"""P0 demo trace recorder (in the sim container). Observer only: it publishes nothing.

  p0_trace.py <outdir>   until SIGINT: <outdir>/p0_trace.csv (one row per agent/status) and <outdir>/p0_events.json
                         (operator requests + acks, active-source and mode changes, safety events).
Positions are the vehicles' own estimates from agent/status; no simulator truth (REQ-TRUTH-1). Times are sim seconds.
"""
import csv
import json
import signal
import sys

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from swarm_interfaces.msg import DroneStatus, OperatorAck, OperatorRequest, SafetyEvent

VEHICLES = ('uav_1', 'uav_2', 'uav_3')


class Trace(Node):
    def __init__(self, out):
        super().__init__('p0_trace', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.out, self.active, self.mode, self.rows = out, {}, {}, 0
        self.events = []
        self.file = open(f'{out}/p0_trace.csv', 'w', newline='')
        self.csv = csv.writer(self.file)
        self.csv.writerow(['t_sim', 'vehicle', 'x_enu', 'y_enu', 'z_enu', 'phase', 'control_mode', 'active_source'])
        for v in VEHICLES:
            self.create_subscription(DroneStatus, f'/{v}/agent/status', lambda m, v=v: self.status(v, m), 50)
            self.create_subscription(String, f'/{v}/cmd/active_source', lambda m, v=v: self.source(v, m.data), 50)
            self.create_subscription(SafetyEvent, f'/{v}/safety/events', lambda m, v=v: self.add(
                'safety', vehicle=v, rule=m.rule_id, action=int(m.action), detail=m.detail), 200)
        self.create_subscription(OperatorRequest, '/operator/request', lambda m: self.add(
            'request', seq=int(m.seq), type=int(m.type), vx=m.velocity.x, vy=m.velocity.y, climb=m.climb_rate, yaw_rate=m.yaw_rate), 500)
        self.create_subscription(OperatorAck, '/operator/ack', lambda a: self.add(
            'ack', seq=int(a.seq), accepted=bool(a.accepted), reason=a.reason), 500)

    def now(self):
        return round(self.get_clock().now().nanoseconds * 1e-9, 3)

    def add(self, kind, **kw):
        self.events.append({'t_sim': self.now(), 'kind': kind, **kw})

    def source(self, v, s):
        if self.active.get(v) != s:
            self.active[v] = s
            self.add('active_source', vehicle=v, source=s)

    def status(self, v, m):
        mode = 'MANUAL_LEADER' if m.control_mode == DroneStatus.CONTROL_MANUAL_LEADER else 'AUTONOMY'
        if self.mode.get(v) != mode:
            self.mode[v] = mode
            self.add('mode', vehicle=v, mode=mode)
        if 'no_position_estimate' not in m.health_flags:
            p = m.pose.position
            self.csv.writerow([self.now(), v, f'{p.x:.3f}', f'{p.y:.3f}', f'{p.z:.3f}', int(m.phase), mode, self.active.get(v, '')])
            self.rows += 1

    def close(self):
        self.file.close()
        with open(f'{self.out}/p0_events.json', 'w') as f:
            f.write('[\n' + ',\n'.join(json.dumps(e) for e in self.events) + '\n]\n')


def main():
    stop = []
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, lambda *_: stop.append(1))
    signal.signal(signal.SIGTERM, lambda *_: stop.append(1))
    n = Trace(sys.argv[1])
    print('TRACE_READY', flush=True)
    while not stop:
        rclpy.spin_once(n, timeout_sec=0.1)
    n.close()
    print(f'TRACE_DONE rows={n.rows} events={len(n.events)}', flush=True)
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
