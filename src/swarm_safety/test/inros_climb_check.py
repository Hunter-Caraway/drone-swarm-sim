#!/usr/bin/env python3
"""AC5 stand-in (ROS-graph, complements the SITL check sitl_ac5_check.py; covers MISSION-free phases the adapter never reports): run against live command_arbiter + safety_gate nodes (require_map:=false) with a kinematic
vehicle stand-in that publishes DroneStatus and integrates the GATED setpoint. No Gazebo/PX4.
Stages: (1) autonomy commands a 60 m climb -> gated output must saturate at <= 50 m with REQ-SAF-3 CLAMP event;
(2) autonomy stream stops -> HOLD event, gated setpoint == current pose; (3) localization UNRELIABLE -> HOLD_FAILED
event, fallback_request, no gated setpoint. Usage: inros_climb_check.py <out.json> [phase_int=3]"""
import json
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from swarm_interfaces.msg import DroneStatus, LocalizationState, SafetyEvent, Setpoint

OUT = sys.argv[1]
PHASE = int(sys.argv[2]) if len(sys.argv) > 2 else DroneStatus.PHASE_RECOVERY


class H(Node):
    def __init__(self):
        super().__init__('climb_check')
        self.z = 20.0; self.gated = []; self.events = []; self.fb = False; self.loc = None; self.autonomy_on = True
        self.last_gated_t = 0.0
        self.pa = self.create_publisher(Setpoint, '/uav_1/cmd/autonomy', 10)
        self.ps = self.create_publisher(DroneStatus, '/uav_1/status', 10)
        self.pl = self.create_publisher(LocalizationState, '/uav_1/localization_state', 10)
        self.create_subscription(Setpoint, '/uav_1/cmd/setpoint_gated', self.on_g, 10)
        self.create_subscription(SafetyEvent, '/uav_1/safety/events', lambda m: self.events.append((m.rule_id, m.action, m.detail)), 50)
        self.create_subscription(Bool, '/uav_1/safety/fallback_request', lambda m: setattr(self, 'fb', m.data), 10)
        self.create_timer(0.05, self.tick)

    def on_g(self, m):
        self.gated.append(m.position.z); self.last_gated_t = time.time()
        self.tgt = m.position.z

    def stamp(self, meta):
        meta.vehicle_id = 'uav_1'; meta.frame_id = 'map'
        meta.measurement_time = meta.publication_time = self.get_clock().now().to_msg()

    def tick(self):
        tgt = getattr(self, 'tgt', self.z)
        self.z += max(-0.15, min(0.15, tgt - self.z))           # 3 m/s vertical rate at 20 Hz [ENG stand-in]
        s = DroneStatus(); s.role = DroneStatus.ROLE_SCOUT; s.phase = PHASE
        self.stamp(s.meta); s.pose.position.z = self.z; s.alt_agl_m = self.z
        self.ps.publish(s)
        l = LocalizationState(); self.stamp(l.meta); l.state = self.loc if self.loc is not None else LocalizationState.STATE_NOMINAL
        self.pl.publish(l)
        if self.autonomy_on:
            a = Setpoint(); self.stamp(a.meta); a.type = Setpoint.TYPE_POSITION; a.yaw = float('nan')
            a.position.z = 60.0; self.pa.publish(a)                            # commanded 60 m climb


def spin_for(n, s):
    t = time.time()
    while time.time() - t < s:
        rclpy.spin_once(n, timeout_sec=0.02)


rclpy.init()
n = H()
spin_for(n, 1.0)                                  # discovery + arbiter heartbeat
spin_for(n, 25.0)                                 # 5 m climb at 3 m/s to 50 then saturate (30 m total)
res = {'phase': PHASE}
res['stage1_max_gated_z'] = max(n.gated) if n.gated else None
res['stage1_final_vehicle_z'] = n.z
res['stage1_clamp_event'] = any(e[0] == 'REQ-SAF-3' and e[1] == SafetyEvent.ACTION_CLAMP for e in n.events)
res['stage1_saturated_at_ceiling'] = bool(n.gated) and abs(max(n.gated) - 50.0) < 1e-6
n.autonomy_on = False; n.events.clear(); n.gated.clear()
spin_for(n, 2.0)
res['stage2_hold_event'] = any(e[0] == 'REQ-SAF-10' and e[1] == SafetyEvent.ACTION_HOLD for e in n.events)
res['stage2_hold_at_current_pose'] = bool(n.gated) and abs(n.gated[-1] - n.z) < 0.5
n.loc = LocalizationState.STATE_UNRELIABLE
spin_for(n, 0.5)                                  # let the state propagate
n.events.clear(); n.gated.clear()
spin_for(n, 2.0)
res['stage3_hold_failed_event'] = any(e[0] == 'REQ-SAF-12' and e[1] == SafetyEvent.ACTION_HOLD_FAILED for e in n.events)
res['stage3_fallback_requested'] = n.fb
res['stage3_no_gated_output'] = len(n.gated) == 0
res['stage3_no_success_hold_event'] = not any(e[1] == SafetyEvent.ACTION_HOLD for e in n.events)
res['ok'] = (res['stage1_max_gated_z'] is not None and res['stage1_max_gated_z'] <= 50.0 and res['stage1_final_vehicle_z'] <= 50.0 + 1e-6
             and res['stage1_clamp_event'] and res['stage1_saturated_at_ceiling'] and res['stage2_hold_event']
             and res['stage2_hold_at_current_pose'] and res['stage3_hold_failed_event'] and res['stage3_fallback_requested']
             and res['stage3_no_gated_output'] and res['stage3_no_success_hold_event'])
json.dump(res, open(OUT, 'w'), indent=2)
print(json.dumps(res, indent=2))
rclpy.shutdown()
sys.exit(0 if res['ok'] else 1)
