import importlib
import time

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from std_msgs.msg import Bool, String
from swarm_interfaces.msg import (DroneStatus, LeaderAdmissibleSpace, LocalizationState, SafetyEvent, SwarmState,
                                  VolumeStatus)

from . import rules
from .common import meta, stamp_s
from .gate_core import GateInputs, gate_step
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
        self.seq = 0
        self.sp = None; self.sp_t = 0.0; self.src = None; self.src_t = 0.0
        self.status = None; self.status_t = 0.0; self.loc = None
        self.peers = {}; self.adm = None
        self._last_evt = {}; self._hold_state = None
        self.create_subscription(PoseStamped, 'cmd/arbitrated', self._sp, 10)
        self.create_subscription(String, 'cmd/active_source', self._src, 10)
        self.create_subscription(DroneStatus, 'status', self._status, 10)
        self.create_subscription(LocalizationState, 'localization_state', self._loc, 10)
        self.create_subscription(SwarmState, 'comms/in/swarm_state', self._swarm, 10)
        self.create_subscription(LeaderAdmissibleSpace, 'envelope/leader_admissible', self._adm, 10)
        self.create_subscription(Path, 'cmd/route_in', self._route, 10)
        self.pub_sp = self.create_publisher(PoseStamped, 'cmd/setpoint_gated', 10)
        self.pub_evt = self.create_publisher(SafetyEvent, 'safety/events', 50)
        self.pub_fb = self.create_publisher(Bool, 'safety/fallback_request', 10)
        self.create_timer(1.0 / self.get_parameter('rate_hz').value, self._tick)

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _sp(self, m):
        p = m.pose.position; self.sp = (p.x, p.y, p.z); self.sp_t = self._now()

    def _src(self, m):
        self.src = m.data; self.src_t = self._now()

    def _status(self, m):
        self.status = m; self.status_t = self._now()

    def _loc(self, m):
        self.loc = m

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
        if s is None:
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
        ctx = self._ctx()
        d = gate_step(self.cfg, GateInputs(self._now(), self.src, self.src_t, self.sp, self.sp_t, ctx, self.status_t))
        for e in d.events:
            self._emit(e)
        if d.setpoint is not None:
            out = PoseStamped(); out.header.stamp = self.get_clock().now().to_msg(); out.header.frame_id = 'map'
            out.pose.position.x, out.pose.position.y, out.pose.position.z = d.setpoint
            out.pose.orientation.w = 1.0
            self.pub_sp.publish(out)
        # Hold-failed: publish nothing (stream lapses => PX4 native Offboard-loss failsafe, REQ-SAF-11) and ask for fallback.
        self.pub_fb.publish(Bool(data=d.verdict is Verdict.HOLD_FAILED))


def main():
    rclpy.init()
    n = SafetyGateNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()
