"""Typed setpoint path (swarm_interfaces/Setpoint): the real arbiter and gate nodes driven in-process with a controlled clock.
Covers meta propagation, meta-time freshness (REQ-SAF-10), HOLD latching, takeoff yield, and the ceiling/geofence property
through the node chain. Needs a sourced ROS workspace with swarm_interfaces (skips otherwise)."""
import math
import random

import pytest

rclpy = pytest.importorskip('rclpy')
msgs = pytest.importorskip('swarm_interfaces.msg')

from std_msgs.msg import String  # noqa: E402

from swarm_safety import rules as R  # noqa: E402
from swarm_safety.arbiter_node import CommandArbiterNode  # noqa: E402
from swarm_safety.common import stamp_s, time_msg  # noqa: E402
from swarm_safety.gate_node import SafetyGateNode  # noqa: E402

Setpoint, Status, Loc, Event, Ack, Cmd = (msgs.Setpoint, msgs.DroneStatus, msgs.LocalizationState, msgs.SafetyEvent,
                                          msgs.VehicleCommandAck, msgs.VehicleCommand)


class Chain:
    def __init__(self):
        self.t = 100.0
        self.a, self.g = CommandArbiterNode(), SafetyGateNode()
        self.g.cfg.require_map = False
        self.relayed, self.out, self.events, self.fb = [], [], [], []
        self.a._now = self.g._now = lambda: self.t
        self.a.pub_sp.publish = lambda m: (self.relayed.append(m), self.g._sp(m))
        self.a.pub_src.publish = self.g._src
        self.g.pub_sp.publish = self.out.append
        self.g.pub_evt.publish = self.events.append
        self.g.pub_fb.publish = lambda m: self.fb.append(m.data)

    def close(self):
        self.a.destroy_node(); self.g.destroy_node()

    def sp(self, xyz=(0.0, 0.0, 15.0), age=0.0, valid=None, frame='map', kind=None, yaw=float('nan')):
        m = Setpoint()
        m.meta.vehicle_id = 'planner'; m.meta.frame_id = frame; m.meta.mission_id = 'm1'
        m.meta.measurement_time = time_msg(self.t - age)
        if valid is not None:
            m.meta.valid_until = time_msg(valid)
        m.type = Setpoint.TYPE_POSITION if kind is None else kind
        m.position.x, m.position.y, m.position.z = [float(c) for c in xyz]
        m.yaw = yaw
        return m

    def status(self, pos=(0.0, 0.0, 15.0), age=0.0, phase=None, flags=()):
        s = Status(); s.role = Status.ROLE_SCOUT; s.phase = Status.PHASE_TAKEOFF if phase is None else phase
        s.meta.measurement_time = time_msg(self.t - age)
        s.pose.position.x, s.pose.position.y, s.pose.position.z = [float(c) for c in pos]
        s.health_flags = list(flags)
        self.g._status(s)

    def loc(self, state, age=0.0):
        m = Loc(); m.state = state; m.meta.measurement_time = time_msg(self.t - age); self.g._loc(m)

    def ack(self, stage, cid='t1', detail=''):
        m = Ack(); m.vehicle_id = 'uav_1'; m.command = Cmd.CMD_TAKEOFF; m.command_id = cid; m.stage = stage; m.detail = detail
        self.g._ack(m)

    def step(self, sp=None, dt=0.05, **status):
        self.t += dt
        self.status(**status)
        if sp is not None:
            self.a._push('AUTONOMY', self.sp(**sp))
        n = len(self.out)
        self.a._tick(); self.g._tick()
        return self.out[-1] if len(self.out) > n else None

    def ids(self, action=None):
        return [e.rule_id for e in self.events if action is None or e.action == action]


@pytest.fixture(scope='module', autouse=True)
def ros():
    rclpy.init(); yield; rclpy.shutdown()


@pytest.fixture
def c():
    ch = Chain(); yield ch; ch.close()


def test_topics_are_typed_and_canonical(c):
    def types(n):
        return {name.rsplit('/', 1)[-1]: t for name, t in n.get_publisher_names_and_types_by_node(n.get_name(), n.get_namespace())}
    assert types(c.a)['arbitrated'] == ['swarm_interfaces/msg/Setpoint']
    assert types(c.g)['setpoint_gated'] == ['swarm_interfaces/msg/Setpoint']
    subs = dict(c.g.get_subscriber_names_and_types_by_node(c.g.get_name(), c.g.get_namespace()))
    assert subs['/cmd/arbitrated'] == ['swarm_interfaces/msg/Setpoint']


def test_meta_propagates_and_measurement_time_is_never_rewritten(c):
    out = c.step(sp=dict(xyz=(1, 0, 15), age=0.1, yaw=0.5))
    r = c.relayed[-1]
    assert stamp_s(r.meta.measurement_time) == pytest.approx(c.t - 0.1)
    assert stamp_s(r.meta.valid_until) <= c.t - 0.1 + 0.5 + 1e-6
    assert r.meta.vehicle_id == 'uav_1' and list(r.meta.provenance) == ['planner', 'AUTONOMY'] and r.meta.mission_id == 'm1'
    assert out.type == Setpoint.TYPE_POSITION and out.meta.frame_id == 'map' and out.yaw == pytest.approx(0.5)
    assert out.meta.measurement_time == r.meta.measurement_time and out.meta.mission_id == 'm1'
    assert list(out.meta.provenance)[-1] == 'safety_gate' and list(out.meta.quality_reasons) == ['PASS']
    assert stamp_s(out.meta.valid_until) > c.t


def test_commanded_60m_is_clamped_with_event(c):
    out = c.step(sp=dict(xyz=(0, 0, 60)), pos=(0, 0, 35))
    assert out.position.z == 50.0
    assert 'REQ-SAF-3' in c.ids(Event.ACTION_CLAMP)


@pytest.mark.parametrize('kw', [dict(age=0.6), dict(valid=99.0), dict(age=1000.0)])
def test_stale_by_meta_even_when_just_received_is_hold(c, kw):
    out = c.step(sp=dict(xyz=(5, 0, 15), **kw))
    assert not c.relayed
    assert (out.position.x, out.position.z) == (0.0, 15.0) and 'REQ-SAF-10' in c.ids(Event.ACTION_HOLD)


def test_unstamped_setpoint_is_stale(c):
    m = c.sp(); m.meta.measurement_time = time_msg(0.0)
    c.a._push('AUTONOMY', m); c.step()
    assert not c.relayed and 'REQ-SAF-10' in c.ids(Event.ACTION_HOLD)


def test_future_stamp_does_not_extend_freshness(c):
    c.step(sp=dict(xyz=(5, 0, 15), age=-30.0))
    n = len(c.relayed)
    for _ in range(15):
        c.step()
    assert len(c.relayed) - n <= 10 and 'REQ-SAF-10' in c.ids(Event.ACTION_HOLD)


def test_gate_checks_meta_age_itself(c):
    """Second line of defence: an old measurement_time on cmd/arbitrated is stale even though it just arrived."""
    c.t += 0.05; c.status()
    c.g._src(String(data='AUTONOMY'))
    c.g._sp(c.sp(xyz=(5, 0, 15), age=0.8)); c.g._tick()
    assert c.out[-1].position.x == 0.0 and 'REQ-SAF-10' in c.ids(Event.ACTION_HOLD)


@pytest.mark.parametrize('case', ['old_status', 'no_estimate', 'old_loc'])
def test_unusable_own_state_is_hold_failed(c, case):
    if case == 'old_loc':
        c.loc(Loc.STATE_NOMINAL, age=2.0)
    kw = {'old_status': dict(age=1.5), 'no_estimate': dict(flags=['no_position_estimate'], pos=(0, 0, 0)), 'old_loc': {}}[case]
    assert c.step(sp=dict(), **kw) is None
    assert c.fb[-1] is True and 'REQ-SAF-12' in c.ids(Event.ACTION_HOLD_FAILED) and not c.ids(Event.ACTION_HOLD)


@pytest.mark.parametrize('kw', [dict(kind=1), dict(frame='odom')])
def test_unchecked_setpoint_kind_or_frame_rejected(c, kw):
    out = c.step(sp=dict(xyz=(5, 0, 15), **kw))
    assert out.type == Setpoint.TYPE_POSITION and out.position.x == 0.0 and 'REQ-SAF-9' in c.ids(Event.ACTION_REJECT)


def test_hold_point_is_latched_while_vehicle_drifts(c):
    c.step(sp=dict(xyz=(0, 0, 30)), pos=(0, 0, 20))
    for _ in range(12):
        c.step(pos=(0, 0, 25))                       # autonomy stops -> HOLD
    first = c.out[-1]
    drift = c.step(pos=(1.0, 0, 26.0))
    assert first.position.z == 25.0 and (drift.position.x, drift.position.z) == (0.0, 25.0) and math.isnan(drift.yaw)
    assert c.step(sp=dict(xyz=(0, 0, 18)), pos=(1, 0, 26)).position.z == 18.0                     # PASS releases the latch
    for _ in range(12):
        c.step(pos=(1, 0, 19))
    assert c.out[-1].position.z == 19.0


def test_gate_yields_to_adapter_takeoff(c):
    c.ack(Ack.STAGE_RECEIVED)
    assert c.step(pos=(0, 0, 0.3)) is None and c.step(sp=dict(), pos=(0, 0, 3)) is None
    assert not c.events                               # no HOLD claimed while nothing is applied
    c.ack(Ack.STAGE_REJECTED, cid='t2', detail='busy_with=takeoff'); c.ack(Ack.STAGE_COMPLETED, cid='other')
    assert c.step(pos=(0, 0, 8)) is None
    c.ack(Ack.STAGE_COMPLETED)
    assert c.step(pos=(0, 0, 15)).position.z == 15.0


@pytest.mark.parametrize('stage', ['FAILED', 'REJECTED'])
def test_takeoff_yield_ends_on_failure(c, stage):
    c.ack(Ack.STAGE_RECEIVED); c.ack(getattr(Ack, 'STAGE_' + stage), detail='x')
    assert c.step() is not None


def test_takeoff_yield_is_bounded_and_still_reports_hold_failed(c):
    c.ack(Ack.STAGE_RECEIVED)
    c.loc(Loc.STATE_UNRELIABLE)
    assert c.step() is None and 'REQ-SAF-12' in c.ids(Event.ACTION_HOLD_FAILED) and c.fb[-1]
    c.t += 100.0; c.loc(Loc.STATE_NOMINAL)
    assert c.step() is not None


def test_property_no_gated_setpoint_above_ceiling_or_pass_outside_fence(c):
    rng = random.Random(20261125)
    c.g.get_logger().set_level(50)
    seen = set()
    for i in range(3000):
        pos = (rng.uniform(-70, 70), rng.uniform(-70, 70), rng.uniform(0, 49.9))
        sp = (rng.uniform(-300, 300), rng.uniform(-300, 300), rng.uniform(-20, 400)) if rng.random() < .5 else (
            pos[0] + rng.uniform(-10, 10), pos[1] + rng.uniform(-10, 10), rng.uniform(0, 120))
        out = c.step(sp=dict(xyz=sp, age=rng.choice([0, 0, 0, 2.0])), pos=pos, dt=1.0, phase=rng.randint(0, 4))
        if out is None:
            continue
        verdict = out.meta.quality_reasons[0]
        seen.add(verdict)
        assert out.type == Setpoint.TYPE_POSITION and out.position.z <= 50.0, (i, sp, out)
        if verdict == 'PASS':
            assert R.inside_geofence(c.g.cfg, out.position.x, out.position.y, inset=0.0), (i, sp, out)
    assert seen == {'PASS', 'REJECT', 'HOLD'}
