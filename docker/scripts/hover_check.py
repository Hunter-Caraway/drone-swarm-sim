#!/usr/bin/env python3
"""WP-01 hover check: PX4-native arm + takeoff (no offboard, no swarm logic), then verify stable hover from vehicle_local_position."""
import sys, time, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from px4_msgs.msg import VehicleCommand, VehicleLocalPosition

ns = sys.argv[1] if len(sys.argv) > 1 else "/uav_1"
sysid = int(sys.argv[2]) if len(sys.argv) > 2 else 1
timeout = float(sys.argv[3]) if len(sys.argv) > 3 else 120.0
class N(Node):
    def __init__(s):
        super().__init__("hover_check")
        q = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST, depth=1)
        s.pub = s.create_publisher(VehicleCommand, f"{ns}/fmu/in/vehicle_command", 10)
        s.z = []; s.t0 = None
        for suffix in ("vehicle_local_position_v1", "vehicle_local_position"):
            s.create_subscription(VehicleLocalPosition, f"{ns}/fmu/out/{suffix}", s.cb, q)
    def cb(s, m): s.z.append((time.time(), -m.z, m.z_valid))
    def cmd(s, c, p1=0.0, takeoff=False):
        nan = float('nan'); m = VehicleCommand(); m.command = c; m.param1 = float(p1)
        if takeoff: m.param1 = nan; m.param2 = nan; m.param3 = nan; m.param4 = nan; m.param5 = nan; m.param6 = nan; m.param7 = nan
        m.target_system = sysid; m.target_component = 1; m.source_system = 255; m.source_component = 190; m.from_external = True
        m.timestamp = 0; s.pub.publish(m)
rclpy.init(); n = N(); end = time.time() + timeout; armed_at = None; last_cmd = 0
while time.time() < end and rclpy.ok():
    rclpy.spin_once(n, timeout_sec=0.2)
    if not n.z: continue
    airborne = n.z[-1][1] > 0.3
    if not airborne and (armed_at is None or time.time() - last_cmd > 5):
        n.cmd(400, 1.0)            # arm
        n.cmd(22, takeoff=True)    # NAV_TAKEOFF, NaN params => current position, MIS_TAKEOFF_ALT default
        last_cmd = time.time()
        if armed_at is None: armed_at = last_cmd
    recent = [a for t, a, v in n.z if time.time() - t < 6]
    if len(recent) > 20 and min(recent) > 1.5 and max(recent) - min(recent) < 0.5 and time.time() - armed_at > 10 and airborne:
        print(f"HOVER_OK alt~{sum(recent)/len(recent):.2f} m span={max(recent)-min(recent):.2f}"); sys.exit(0)
print("HOVER_FAIL", f"samples={len(n.z)}", f"last_alt={n.z[-1][1] if n.z else None}"); sys.exit(1)
