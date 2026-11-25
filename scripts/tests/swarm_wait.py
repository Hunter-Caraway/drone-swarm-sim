#!/usr/bin/env python3
"""WP-23: wait (with timeout) until a ROS graph condition holds; run inside a container with the workspace sourced.

Uses its own rclpy node (no `ros2` daemon cache, so no stale view after a node kill). All conditions given must hold together.
Exit 0 + `WAIT_OK ...`; exit 1 + one `WAIT_FAIL <unmet condition>` line each on timeout.

  --node /uav_1/px4_adapter          node is in the graph                      (repeatable, as are all below)
  --no-node /uav_3/px4_adapter       node has left the graph (a killed node stays until its DDS lease expires, ~20 s)
  --msg /uav_1/status                a message has been received on the topic
  --subscribers /topic:N             at least N subscriptions on the topic (this tool adds none for these)
  --publishers /topic:N              at least N publishers on the topic
  --swarm MANIFEST                   the whole WP-04 swarm is usable: adapters up, PX4 fmu/out + battery_status flowing, status with a
                                     position estimate, adapter command/setpoint subscriptions present. Vehicles in --skip-vehicle excluded.
Observes only adapter status and PX4 topics (no simulator truth). Timeout default is [ENG].
"""
import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message

# best-effort + volatile is compatible with every publisher offer
QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST, depth=1)


class Waiter(Node):
    def __init__(self, msg_topics):
        super().__init__(f"swarm_wait_{int(time.time() * 1000) % 1000000}")
        self.got = {}
        self.subs = {}
        self.msg_topics = msg_topics

    def subscribe_pending(self):
        types = dict(self.get_topic_names_and_types())
        for t in self.msg_topics:
            if t not in self.subs and t in types:
                self.subs[t] = self.create_subscription(get_message(types[t][0]), t, lambda m, t=t: self.got.__setitem__(t, m), QOS)

    def nodes(self):
        return {f"{ns.rstrip('/')}/{n}" for n, ns in self.get_node_names_and_namespaces()}


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--node", action="append", default=[])
    ap.add_argument("--no-node", action="append", default=[])
    ap.add_argument("--msg", action="append", default=[])
    ap.add_argument("--subscribers", action="append", default=[])
    ap.add_argument("--publishers", action="append", default=[])
    ap.add_argument("--swarm", metavar="MANIFEST")
    ap.add_argument("--skip-vehicle", action="append", default=[])
    ap.add_argument("--timeout", type=float, default=120.0)
    a = ap.parse_args()

    health = []   # status topics that must also report a position estimate
    if a.swarm:
        from swarm_bringup import manifest as mf
        for v in mf.load(a.swarm).vehicles:
            if v.id in a.skip_vehicle:
                continue
            ns = v.namespace
            a.node.append(f"{ns}/px4_adapter")
            a.msg += [f"{ns}/status", f"{ns}/fmu/out/vehicle_status_v1", f"{ns}/fmu/out/failsafe_flags",
                      f"{ns}/fmu/out/vehicle_land_detected", f"{ns}/fmu/out/battery_status"]
            a.subscribers += [f"{ns}/adapter/command:1", f"{ns}/cmd/setpoint_gated:1"]
            health.append(f"{ns}/status")

    rclpy.init()
    n = Waiter(a.msg)

    def unmet():
        u, nodes = [], n.nodes()
        u += [f"node {x} not in graph" for x in a.node if x not in nodes]
        u += [f"node {x} still in graph" for x in a.no_node if x in nodes]
        u += [f"no message on {t}" + ("" if t in n.subs else " (topic not advertised)") for t in a.msg if t not in n.got]
        u += [f"{t} has no position estimate" for t in health if t in n.got and "no_position_estimate" in n.got[t].health_flags]
        for spec, count, kind in [(s, n.count_subscribers, "subscribers") for s in a.subscribers] + \
                                 [(s, n.count_publishers, "publishers") for s in a.publishers]:
            topic, want = spec.rsplit(":", 1)
            have = count(topic)
            if have < int(want):
                u.append(f"{topic}: {have}/{want} {kind}")
        return u

    t0 = time.time()
    # let discovery start before judging absence
    settle = t0 + (2.0 if a.no_node else 0.0)
    while True:
        n.subscribe_pending()
        rclpy.spin_once(n, timeout_sec=0.1)
        u = unmet()
        if not u and time.time() >= settle:
            print(f"WAIT_OK after {time.time() - t0:.1f}s", flush=True)
            rc = 0
            break
        if time.time() - t0 > a.timeout:
            for line in u:
                print(f"WAIT_FAIL {line}", flush=True)
            print(f"WAIT_FAIL timeout after {a.timeout:.0f}s; nodes seen: {sorted(n.nodes())}", flush=True)
            rc = 1
            break
    n.destroy_node()
    rclpy.try_shutdown()
    sys.exit(rc)


if __name__ == "__main__":
    main()
