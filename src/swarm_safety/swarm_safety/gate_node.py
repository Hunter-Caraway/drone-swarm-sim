import importlib
import math

import rclpy
import yaml
from nav_msgs.msg import Path
from rclpy.node import Node
from std_msgs.msg import Bool, String
from swarm_interfaces.msg import (DroneStatus, LeaderAdmissibleSpace, LocalizationState, SafetyEvent, Setpoint, SwarmState,
                                  VehicleCommand, VehicleCommandAck, VolumeStatus)

from . import rules
from .common import effective_time, expiry_time, meta, stamp_s, time_msg
from .gate_core import GateInputs, HoldLatch, TakeoffYield, gate_step
from .rules import Config, GridAdmissible, Peer, VehicleCtx, Verdict


class SafetyGateNode(Node):
    """Run inside /uav_N. Reads only: arbiter output, own status/localization, peer poses via swarm_comms,
    leader-admissible volume, and an injected map clearance provider. No Gazebo truth, no /sim/* (rule 3a)."""

    def __init__(self):
        super().__init__('safety_gate')
        P = self.declare_parameter
        P('vehicle_id', 'uav_1'); P('boundary_yaml', '')
        P('require_map', True)                     # [ENG] fail safe: no map => clearance unprovable => REJECT
        P('clearance_provider', '')                # "module:callable" returning a ClearanceProvider (WP-11 wires the real map)
        P('cmd_timeout_s', 0.5); P('status_timeout_s', 1.0); P('rate_hz', 20.0)
        P('enforce_leader_admissible', True)
        self.cfg = Config(require_map=self.get_parameter('require_map').value,
                          cmd_timeout_s=self.get_parameter('cmd_timeout_s').value,
                          status_timeout_s=self.get_parameter('status_timeout_s').value,
                          enforce_leader_admissible=self.get_parameter('enforce_leader_admissible').value)
        by = self.get_parameter('boundary_yaml').value
        if by:
            b = yaml.safe_load(open(by))
            self.cfg.r_bound_m = float(b['r_bound_m'])
            self.cfg.district_polygon = [tuple(map(float, p)) for p in b['district_polygon']]
        self.vid = self.get_parameter('vehicle_id').value
        self.provider = None
        spec = self.get_parameter('clearance_provider').value
        if spec:
            mod, fn = spec.split(':')
            self.provider = getattr(importlib.import_module(mod), fn)()
        self.seq = 0; self.sp_seq = 0
        self.sp = None; self.sp_rx = 0.0; self.src = None; self.src_t = 0.0
        self.status = None; self.status_rx = 0.0; self.loc = None; self.loc_rx = 0.0
        self.latch = HoldLatch(); self.takeoff = TakeoffYield()
        self.peers = {}; self.adm = None
        self._last_evt = {}
        self.create_subscription(Setpoint, 'cmd/arbitrated', self._sp, 10)
        self.create_subscription(VehicleCommandAck, 'adapter/ack', self._ack, 10)
        self.create_subscription(String, 'cmd/active_source', self._src, 10)
        self.create_subscription(DroneStatus, 'status', self._status, 10)
        self.create_subscription(LocalizationState, 'localization_state', self._loc, 10)
        self.create_subscription(SwarmState, 'comms/in/swarm_state', self._swarm, 10)
        self.create_subscription(LeaderAdmissibleSpace, 'envelope/leader_admissible', self._adm, 10)
        self.create_subscription(Path, 'cmd/route_in', self._route, 10)
        self.pub_sp = self.create_publisher(Setpoint, 'cmd/setpoint_gated', 10)
        self.pub_evt = self.create_publisher(SafetyEvent, 'safety/events', 50)
        self.pub_fb = self.create_publisher(Bool, 'safety/fallback_request', 10)
        self.create_timer(1.0 / self.get_parameter('rate_hz').value, self._tick)

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _sp(self, m):
        self.sp = m; self.sp_rx = self._now()

    def _src(self, m):
        self.src = m.data; self.src_t = self._now()

    def _status(self, m):
        self.status = m; self.status_rx = self._now()

    def _loc(self, m):
        self.loc = m; self.loc_rx = self._now()

    def _ack(self, m):
        if m.command == VehicleCommand.CMD_TAKEOFF and m.vehicle_id == self.vid:
            # the adapter may reject a takeoff AFTER "received" (bad altitude, no pose); a "busy" rejection is another request
            ended = m.stage in (VehicleCommandAck.STAGE_COMPLETED, VehicleCommandAck.STAGE_FAILED) or (
                m.stage == VehicleCommandAck.STAGE_REJECTED and not m.detail.startswith('busy_with'))
            self.takeoff.on_ack(m.command_id, m.stage == VehicleCommandAck.STAGE_RECEIVED, ended, self._now())

    @staticmethod
    def _age_basis(msg, rx, now):
        """Meta-based data time for the freshness checks; an expired message (past valid_until) is stale."""
        return -math.inf if now > expiry_time(msg.meta) else effective_time(msg.meta, rx)

    def _swarm(self, m):
        now = self._now()
        for d in m.drones:
            if d.meta.vehicle_id and d.meta.vehicle_id != self.vid:
                p = d.pose.position
                self.peers[d.meta.vehicle_id] = (now, (p.x, p.y, p.z))

    def _adm(self, m):
        n = m.size_x * m.size_y
        ok = [i < len(m.volumes) and m.volumes[i].state == VolumeStatus.STATE_ADMISSIBLE for i in range(n)]
        self.adm = (self._now(), m, GridAdmissible((m.grid_origin.x, m.grid_origin.y), m.cell_size_m, m.size_x, m.size_y,
                                                    m.z_min_agl_m, m.z_max_agl_m, ok))

    def _admissible(self):
        if self.adm is None:
            return None
        t, m, g = self.adm
        g.fresh = (stamp_s(m.meta.valid_until) > self._now()) if m.meta.valid_until.sec else (self._now() - t < 2.0)
        return g

    def _ctx(self):
        s = self.status
        if s is None or 'no_position_estimate' in s.health_flags:   # adapter then publishes a zero pose: not usable
            return None
        loc_state = self.loc.state if self.loc is not None else s.loc_state
        c = VehicleCtx(pos=(s.pose.position.x, s.pose.position.y, s.pose.position.z), role=s.role, phase=s.phase,
                       loc_state=loc_state,
                       sigma_h=float(self.loc.position_sigma_m) if self.loc else 0.0,
                       sigma_v=float(self.loc.vertical_sigma_m) if self.loc else 0.0,
                       peers=[Peer(k, v[1]) for k, v in self.peers.items() if self._now() - v[0] <= self.cfg.peer_timeout_s],
                       clearance=self.provider, admissible=self._admissible())
        return c

    def _emit(self, ev):
        key = (ev.rule_id, ev.action)
        now = self._now()
        if now - self._last_evt.get(key, -1e9) < 1.0:   # [ENG] dedupe identical rule/action within 1 s (20 Hz stream)
            return
        self._last_evt[key] = now
        self.seq += 1
        m = SafetyEvent(); m.meta = meta(self, self.vid, self.seq)
        m.rule_id, m.action, m.detail = ev.rule_id, ev.action, ev.detail
        self.pub_evt.publish(m)
        self.get_logger().warn(f'SafetyEvent {ev.rule_id} action={ev.action}: {ev.detail}')

    def _route(self, m):
        ctx = self._ctx()
        if ctx is None:
            return
        d = rules.check_route(self.cfg, ctx, [(p.pose.position.x, p.pose.position.y, p.pose.position.z) for p in m.poses])
        for e in d.events:
            self._emit(e)

    def _tick(self):
        now = self._now()
        ctx = self._ctx()
        ctx_t = -math.inf
        if ctx is not None:
            ctx_t = self._age_basis(self.status, self.status_rx, now)
            if self.loc is not None:          # once seen, a stalled localization stream is as bad as a stalled pose
                ctx_t = min(ctx_t, self._age_basis(self.loc, self.loc_rx, now))
        sp, sp_t, sp_error = None, -math.inf, None
        if self.sp is not None:
            m = self.sp
            sp = (m.position.x, m.position.y, m.position.z)
            sp_t = self._age_basis(m, self.sp_rx, now)
            if m.type != Setpoint.TYPE_POSITION:
                sp_error = f'unsupported setpoint type {m.type}: only TYPE_POSITION can be envelope-checked'
            elif m.meta.frame_id != 'map':
                sp_error = f'unsupported setpoint frame {m.meta.frame_id!r}: expected map (ENU)'
        d = gate_step(self.cfg, GateInputs(now, self.src, self.src_t, sp, sp_t, ctx, ctx_t, sp_error))
        failed = d.verdict is Verdict.HOLD_FAILED
        yielding = self.takeoff.active(now)
        if yielding:
            self.latch.clear()
        else:
            d = self.latch.apply(d)
        for e in d.events:
            if yielding and not failed:       # nothing is being applied, so claim no HOLD / CLAMP / REJECT
                continue
            self._emit(e)
        if d.setpoint is not None and not yielding:
            self.pub_sp.publish(self._gated(d, now))
        # HOLD_FAILED: publish no setpoint and request fallback. NOTE the merged adapter keeps streaming its last goal when this
        # topic goes quiet, so PX4's Offboard-loss failsafe is NOT triggered by this alone (see WP-05 impl report, ADR-7 [OPEN]).
        self.pub_fb.publish(Bool(data=failed))

    def _gated(self, d, now):
        """Gated output. PASS keeps the input's measurement_time / validity / yaw; a hold is new data based on the own pose."""
        out = Setpoint()
        self.sp_seq += 1
        out.meta = meta(self, self.vid, self.sp_seq, self.cfg.cmd_timeout_s)
        out.type = Setpoint.TYPE_POSITION
        out.position.x, out.position.y, out.position.z = d.setpoint
        out.yaw = out.yaw_rate = float('nan')
        if d.verdict is Verdict.PASS:
            m = self.sp
            out.meta.measurement_time = m.meta.measurement_time
            out.meta.mission_id, out.meta.authority_term = m.meta.mission_id, m.meta.authority_term
            out.meta.provenance = list(m.meta.provenance) + ['safety_gate']
            out.meta.valid_until = time_msg(min(expiry_time(m.meta), now + self.cfg.cmd_timeout_s))
            out.yaw, out.max_speed_mps = m.yaw, m.max_speed_mps
        else:
            out.meta.measurement_time = self.status.meta.measurement_time
            out.meta.provenance = ['safety_gate']
        out.meta.quality_reasons = [d.verdict.value] + sorted({e.rule_id for e in d.events})
        return out


def main():
    rclpy.init()
    n = SafetyGateNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()
