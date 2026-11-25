#!/usr/bin/env python3
"""WP-06L test driver (run inside the sim container). Plays the operator and observes the ROS graph for tests/live.mjs.

  toggle                       one TOGGLE_MODE OperatorRequest; prints the ack
  stream SIM_S CLIMB FWD       MANUAL_VELOCITY at 20 Hz (deadman held) for SIM_S sim seconds
  snapshot WALL_S              agent/status samples per vehicle, keyed by meta.sequence (to compare with what the HUD renders)
  bridge                       topics the rosbridge node publishes / subscribes
  listen WALL_S                OperatorRequest messages seen on /operator/request
Prints one `JSON {...}` line. Sends only OperatorRequest. Sim only.
"""
import json
import sys
import time

import rclpy
from rclpy.node import Node
from swarm_interfaces.msg import DroneStatus, OperatorAck, OperatorRequest

VEHICLES = ('uav_1', 'uav_2', 'uav_3')


class Driver(Node):
    def __init__(self):
        super().__init__(f'wp06l_driver_{int(time.time() * 1000) % 1000000}')
        self.acks = {}

    def wait(self, pred, timeout_wall):
        end = time.monotonic() + timeout_wall
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)
            if pred():
                return True
        return False

    def operator(self):
        pub = self.create_publisher(OperatorRequest, '/operator/request', 10)
        self.create_subscription(OperatorAck, '/operator/ack', lambda a: self.acks.__setitem__(a.seq, a), 200)
        ready = lambda: pub.get_subscription_count() > 0 and self.count_publishers('/operator/ack') > 0
        if not self.wait(ready, 20):
            raise RuntimeError('operator gateway not found')
        self.wait(lambda: False, 1.0)       # let the ack subscription match
        return pub


def toggle(d):
    pub = d.operator()
    seq = int(time.time()) % 10**6
    pub.publish(OperatorRequest(seq=seq, type=OperatorRequest.TYPE_TOGGLE_MODE))
    if not d.wait(lambda: seq in d.acks, 10):
        raise RuntimeError('no ack for TOGGLE_MODE')
    return {'accepted': d.acks[seq].accepted, 'reason': d.acks[seq].reason}


def stream(d, sim_s, climb, fwd):
    pub = d.operator()
    now = lambda: d.get_clock().now().nanoseconds * 1e-9
    if not d.wait(lambda: now() > 0, 10):
        raise RuntimeError('no sim clock')
    end, wall_end, next_send, seq, sent = now() + sim_s, time.monotonic() + sim_s * 5 + 20, 0.0, 0, 0
    while now() < end and time.monotonic() < wall_end:
        if time.monotonic() >= next_send:
            next_send, seq = time.monotonic() + 0.05, seq + 1
            m = OperatorRequest(seq=seq, type=OperatorRequest.TYPE_MANUAL_VELOCITY)
            m.velocity.x, m.climb_rate = float(fwd), float(climb)
            pub.publish(m)
            sent += 1
        rclpy.spin_once(d, timeout_sec=0.005)
    d.wait(lambda: False, 0.5)
    accepted = [a for a in d.acks.values() if a.accepted]
    return {'sent': sent, 'accepted': len(accepted), 'acks': len(d.acks)}


def snapshot(d, wall_s):
    seen = {v: {} for v in VEHICLES}
    for v in VEHICLES:
        def cb(m, v=v):
            p = m.pose.position
            seen[v][int(m.meta.sequence)] = [p.x, p.y, p.z, int(m.phase), int(m.role)]
        d.create_subscription(DroneStatus, f'/{v}/agent/status', cb, 50)
    d.wait(lambda: False, wall_s)
    return seen


def bridge(d):
    def find():
        return any(n == 'rosbridge_websocket' for n in d.get_node_names())
    d.wait(find, 10)
    d.wait(lambda: False, 3.0)      # discovery settle
    if not find():
        raise RuntimeError('rosbridge_websocket not in the graph')
    names = lambda f: sorted(t for t, _ in f('rosbridge_websocket', '/'))
    return {'publishes': names(d.get_publisher_names_and_types_by_node), 'subscribes': names(d.get_subscriber_names_and_types_by_node)}


def listen(d, wall_s):
    got = []
    d.create_subscription(OperatorRequest, '/operator/request', lambda m: got.append({'seq': int(m.seq), 'type': int(m.type)}), 50)
    print('LISTENING', flush=True)
    d.wait(lambda: False, wall_s)
    return {'requests': got}


def main():
    cmd, args = sys.argv[1], [float(a) for a in sys.argv[2:]]
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'])
    d = Driver()
    try:
        out = {'toggle': toggle, 'stream': stream, 'snapshot': snapshot, 'bridge': bridge, 'listen': listen}[cmd](d, *args)
        print('JSON ' + json.dumps(out), flush=True)
    finally:
        d.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
