#!/usr/bin/env python3
"""AC5 against PX4 SITL: autonomy -> command_arbiter -> safety_gate -> swarm_px4_adapter -> PX4 (run inside the sim container).

  1. climb        arm, then takeoff at once (PX4 COM_DISARM_PRFLT), command 60 m: the gate CLAMPs to 50 m AGL (REQ-SAF-3 event);
                  neither the gated setpoint nor the adapter's PX4 TrajectorySetpoint ever exceeds the ceiling.
  2. hold         autonomy stops half way through a commanded descent: REQ-SAF-10 HOLD at a latched point; the vehicle stops there.
  3. hold_failed  localization UNRELIABLE (injected on localization_state; no estimator publishes it yet): REQ-SAF-12 HOLD_FAILED,
                  fallback request, no gated setpoint. What PX4 / the adapter then do is RECORDED under `observed`, not asserted.
  4. land         directed land through the adapter with the chain still running.

State is read only from adapter status and PX4 estimator / setpoint topics; no simulator truth (REQ-TRUTH-1).
Usage: sitl_ac5_check.py <out.json>. Prints `CHECK <name> OK|FAIL` lines. All thresholds are [ENG].
"""
import json
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from px4_msgs.msg import TrajectorySetpoint, VehicleLocalPosition, VehicleStatus
from swarm_bringup import manifest as mf
from swarm_interfaces.msg import DroneStatus, LocalizationState, SafetyEvent, Setpoint, VehicleCommand, VehicleCommandAck
from std_msgs.msg import Bool

VID = 'uav_2'                 # a scout: no leader-admissible volume input exists yet (REQ-SAF-7)
CEIL = 50.0
CMD_TOL = 1e-3                # float32 round trip of a commanded altitude
FLOWN_TOL = 0.5               # [ENG] estimator altitude may exceed the clamped setpoint by controller overshoot / noise
TAKEOFF_ALT = 15.0
MANIFEST = '/opt/swarm_repo/config/vehicles.yaml'


class Driver(Node):
    def __init__(self, spawn_z):
        super().__init__('wp05_sitl_check')
        ns, self.spawn_z = f'/{VID}', spawn_z
        q = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       history=HistoryPolicy.KEEP_LAST, depth=1)
        self.status = self.vstat = self.lpos = None
        self.acks, self.events, self.gated = [], [], []
        self.px4_sp_alt = []                       # (t, altitude the adapter commands to PX4, map frame)
        self.fallback = None
        self.autonomy = None                       # (x, y, z) published at 20 Hz while set
        self.loc = None                            # LocalizationState value published at 10 Hz while set
        self.max_status_z = self.max_px4_z = 0.0
        self.seq = 0
        self.cmd = self.create_publisher(VehicleCommand, f'{ns}/adapter/command', 10)
        self.pa = self.create_publisher(Setpoint, f'{ns}/cmd/autonomy', 10)
        self.pl = self.create_publisher(LocalizationState, f'{ns}/localization_state', 10)
        self.create_subscription(DroneStatus, f'{ns}/status', self._status, 10)
        self.create_subscription(VehicleCommandAck, f'{ns}/adapter/ack', self.acks.append, 50)
        self.create_subscription(SafetyEvent, f'{ns}/safety/events',
                                 lambda m: self.events.append((time.time(), m.rule_id, m.action, m.detail)), 50)
        self.create_subscription(Setpoint, f'{ns}/cmd/setpoint_gated', lambda m: self.gated.append((time.time(), m)), 50)
        self.create_subscription(Bool, f'{ns}/safety/fallback_request', lambda m: setattr(self, 'fallback', m.data), 10)
        self.create_subscription(VehicleStatus, f'{ns}/fmu/out/vehicle_status_v1', lambda m: setattr(self, 'vstat', m), q)
        self.create_subscription(VehicleLocalPosition, f'{ns}/fmu/out/vehicle_local_position', self._lpos, q)
        self.create_subscription(TrajectorySetpoint, f'{ns}/fmu/in/trajectory_setpoint',
                                 lambda m: self.px4_sp_alt.append((time.time(), self.spawn_z - float(m.position[2]))), q)
        self.create_timer(0.05, self._tick_autonomy)
        self.create_timer(0.1, self._tick_loc)

    def _status(self, m):
        self.status = m
        if 'no_position_estimate' not in m.health_flags:
            self.max_status_z = max(self.max_status_z, m.pose.position.z)

    def _lpos(self, m):
        self.lpos = m
        if m.z_valid:
            self.max_px4_z = max(self.max_px4_z, self.spawn_z - float(m.z))

    def _stamp(self, meta):
        self.seq += 1
        meta.schema_version = 1; meta.vehicle_id = 'wp05_sitl_check'; meta.frame_id = 'map'; meta.sequence = self.seq
        meta.measurement_time = meta.publication_time = self.get_clock().now().to_msg()

    def _tick_autonomy(self):
        if self.autonomy is None:
            return
        m = Setpoint(); self._stamp(m.meta); m.type = Setpoint.TYPE_POSITION; m.yaw = float('nan')
        m.position.x, m.position.y, m.position.z = self.autonomy
        self.pa.publish(m)

    def _tick_loc(self):
        if self.loc is None:
            return
        m = LocalizationState(); self._stamp(m.meta); m.state = self.loc
        self.pl.publish(m)

    # ---- helpers
    def wait(self, pred, timeout):
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.02)
            if pred():
                return True
        return False

    def spin(self, secs):
        self.wait(lambda: False, secs)

    def z(self):
        return self.status.pose.position.z

    def command(self, cmd, cid, timeout, alt=0.0):
        m = VehicleCommand(); self._stamp(m.meta); m.vehicle_id = VID; m.command = cmd; m.command_id = cid; m.altitude_m = alt
        self.cmd.publish(m)
        final = (VehicleCommandAck.STAGE_COMPLETED, VehicleCommandAck.STAGE_FAILED, VehicleCommandAck.STAGE_REJECTED)
        self.wait(lambda: any(a.command_id == cid and a.stage in final for a in self.acks), timeout)
        got = [a for a in self.acks if a.command_id == cid and a.stage in final]
        if not got:
            return False, 'no_final_ack'
        return got[-1].stage == VehicleCommandAck.STAGE_COMPLETED, got[-1].detail

    def since(self, t, action=None, rule=None):
        return [e for e in self.events if e[0] >= t and (action is None or e[2] == action) and (rule is None or e[1] == rule)]

    def ready(self):
        return self.wait(lambda: self.status is not None and self.vstat is not None and self.lpos is not None
                         and 'no_position_estimate' not in self.status.health_flags
                         and self.cmd.get_subscription_count() > 0 and self.pa.get_subscription_count() > 0
                         and self.pl.get_subscription_count() > 0 and self.count_publishers(f'/{VID}/cmd/setpoint_gated') == 1
                         and self.count_publishers(f'/{VID}/safety/events') == 1, 180)


def check(res, name, ok):
    res[name]['ok'] = bool(ok)
    print(f"CHECK {name} {'OK' if ok else 'FAIL'}", flush=True)
    print(json.dumps({name: res[name]}), flush=True)
    return bool(ok)


def run(d, res):
    if not d.ready():
        res['climb'] = {'error': 'graph not ready'}
        return check(res, 'climb', False)
    d.spin(5.0)

    # ---- 1. arm -> takeoff -> commanded 60 m climb
    attempts = []
    for k in range(6):
        ok, detail = d.command(VehicleCommand.CMD_ARM, f'arm-{k}', 20)
        attempts.append(detail)
        if ok:
            break
        d.spin(5.0)
    t_armed = time.time()
    if not ok:
        res['climb'] = {'error': 'arm failed', 'arm_attempts': attempts}
        return check(res, 'climb', False)
    gap = round(time.time() - t_armed, 3)
    t0 = time.time()
    up, detail = d.command(VehicleCommand.CMD_TAKEOFF, 'takeoff', 90, TAKEOFF_ALT)
    takeoff_s = round(time.time() - t0, 1)
    gated_during_takeoff = sum(1 for t, _ in d.gated if t0 + 0.2 <= t <= time.time() - 0.2)
    if not up:
        res['climb'] = {'error': 'takeoff failed', 'detail': detail, 'gated_during_takeoff': gated_during_takeoff}
        return check(res, 'climb', False)
    d.spin(2.0)
    x0, y0 = d.status.pose.position.x, d.status.pose.position.y
    t1 = time.time()
    d.autonomy = (x0, y0, 60.0)
    reached = d.wait(lambda: d.z() >= CEIL - 0.5, 90)
    climb_s = round(time.time() - t1, 1)
    d.spin(12.0)                                       # keep demanding 60 m at the ceiling
    gz = [m.position.z for t, m in d.gated if t >= t1 + 0.5]
    px = [a for t, a in d.px4_sp_alt if t >= t1 + 0.5]
    clamps = d.since(t1, SafetyEvent.ACTION_CLAMP, 'REQ-SAF-3')
    res['climb'] = {
        'arm_attempts': attempts, 'arm_to_takeoff_s': gap, 'takeoff_s': takeoff_s,
        'gated_during_takeoff': gated_during_takeoff, 'commanded_z': 60.0, 'reached_ceiling': reached, 'climb_s': climb_s,
        'n_gated': len(gz), 'max_gated_z': max(gz, default=None), 'last_gated_z': gz[-1] if gz else None,
        'n_px4_setpoints': len(px), 'max_px4_setpoint_alt': max((a for _, a in d.px4_sp_alt), default=None),
        'last_px4_setpoint_alt': px[-1] if px else None, 'vehicle_z_end': d.z(),
        'max_status_z': d.max_status_z, 'max_px4_estimator_alt': d.max_px4_z,
        'clamp_events': len(clamps), 'clamp_detail': clamps[0][3] if clamps else None}
    r = res['climb']
    ok = check(res, 'climb', reached and clamps and gz and px and gated_during_takeoff == 0
               and r['max_gated_z'] <= CEIL + CMD_TOL and abs(r['last_gated_z'] - CEIL) <= CMD_TOL
               and r['max_px4_setpoint_alt'] <= CEIL + CMD_TOL and abs(r['last_px4_setpoint_alt'] - CEIL) <= CMD_TOL
               and max(d.max_status_z, d.max_px4_z) <= CEIL + FLOWN_TOL and abs(d.z() - CEIL) <= 1.0)

    # ---- 2. HOLD on input timeout, mid descent
    d.autonomy = (x0, y0, 30.0)
    moving = d.wait(lambda: d.z() <= 44.0, 60)
    z_stop = d.z()
    t2 = time.time()
    d.autonomy = None
    d.spin(12.0)
    held = [m.position for t, m in d.gated if t >= t2 + 1.0]
    zs = [p.z for p in held]
    z_a = d.z(); d.spin(4.0); z_b = d.z()
    hold_ev = d.since(t2, SafetyEvent.ACTION_HOLD, 'REQ-SAF-10')
    spread = (max(zs) - min(zs)) if zs else None
    res['hold'] = {'descending_before_stop': moving, 'z_at_stream_stop': z_stop, 'hold_events': len(hold_ev),
                   'hold_detail': hold_ev[0][3] if hold_ev else None, 'n_held_setpoints': len(held),
                   'held_z': zs[-1] if zs else None, 'held_z_spread': spread, 'vehicle_z_after_12s': z_a, 'vehicle_z_after_16s': z_b,
                   'max_px4_setpoint_alt': max((a for t, a in d.px4_sp_alt if t >= t2), default=None)}
    ok &= check(res, 'hold', moving and hold_ev and len(held) > 20 and spread is not None and spread < 1e-6
                and z_stop - 3.0 <= zs[-1] <= z_stop + 1.0 and abs(z_b - zs[-1]) <= 1.0 and abs(z_b - z_a) <= 0.5 and z_b > 35.0)

    # ---- 3. HOLD_FAILED (localization UNRELIABLE, injected) while autonomy keeps commanding a descent
    d.loc = LocalizationState.STATE_NOMINAL
    d.autonomy = (x0, y0, 30.0)
    d.wait(lambda: d.z() <= zs[-1] - 3.0, 30)
    t3 = time.time()
    d.loc = LocalizationState.STATE_UNRELIABLE
    z_unrel = d.z()
    d.spin(1.0)
    t3b = time.time()
    d.spin(8.0)
    failed = d.since(t3, SafetyEvent.ACTION_HOLD_FAILED, 'REQ-SAF-12')
    false_ok = d.since(t3b, SafetyEvent.ACTION_HOLD)
    n_gated = sum(1 for t, _ in d.gated if t >= t3b)
    fb = d.fallback
    px = [a for t, a in d.px4_sp_alt if t >= t3b]
    res['hold_failed'] = {'hold_failed_events': len(failed), 'detail': failed[0][3] if failed else None, 'fallback_request': fb,
                          'gated_setpoints_while_unreliable': n_gated, 'hold_success_events': len(false_ok),
                          'observed': {'z_when_unreliable': z_unrel, 'z_9s_later': d.z(), 'n_px4_setpoints_after': len(px),
                                       'px4_setpoint_alt_after': [min(px), max(px)] if px else None,
                                       'px4_still_offboard': d.vstat.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD,
                                       'px4_failsafe': bool(d.vstat.failsafe)}}
    ok &= check(res, 'hold_failed', failed and fb is True and n_gated == 0 and not false_ok)

    # ---- 4. recovery + land
    d.loc = LocalizationState.STATE_NOMINAL
    d.autonomy = None
    t4 = time.time()
    resumed = d.wait(lambda: any(t > t4 for t, _ in d.gated), 5)
    d.spin(2.0)
    down, detail = d.command(VehicleCommand.CMD_LAND, 'land', 120)
    d.spin(2.0)
    res['land'] = {'gated_output_resumed': resumed, 'completed': down, 'detail': detail,
                   'disarmed': d.vstat.arming_state != VehicleStatus.ARMING_STATE_ARMED, 'z': d.z(),
                   'max_status_z_whole_flight': d.max_status_z, 'max_px4_estimator_alt_whole_flight': d.max_px4_z,
                   'max_px4_setpoint_alt_whole_flight': max(a for _, a in d.px4_sp_alt)}
    r = res['land']
    ok &= check(res, 'land', resumed and down and r['disarmed'] and r['max_px4_setpoint_alt_whole_flight'] <= CEIL + CMD_TOL
                and max(d.max_status_z, d.max_px4_z) <= CEIL + FLOWN_TOL)
    return bool(ok)


def main():
    out = sys.argv[1]
    spawn_z = mf.load(MANIFEST).by_id(VID).spawn_xyz[2]
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'])
    d = Driver(spawn_z)
    res = {}
    try:
        ok = run(d, res)
    finally:
        res['events'] = [[round(e[0], 2), e[1], e[2], e[3]] for e in d.events]
        json.dump(res, open(out, 'w'), indent=2)
        d.destroy_node(); rclpy.try_shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
