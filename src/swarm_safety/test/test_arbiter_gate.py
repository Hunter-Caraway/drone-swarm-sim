"""AC3 (timeout -> HOLD, HOLD_FAILED on UNRELIABLE) and AC4 (single source; manual cannot bypass envelope)."""
import pytest

from swarm_safety import rules as R
from swarm_safety.arbiter import AUTONOMY, HOLD, MANUAL_LEADER, Arbiter
from swarm_safety.gate_core import GateInputs, gate_step
from swarm_safety.rules import Box, BoxMap, Config, VehicleCtx, Verdict

CFG = Config()
KNOWN = BoxMap(known=Box((-100, -100, -1), (100, 100, 120)))


def ctx(**kw):
    kw.setdefault('pos', (0, 0, 15))
    return VehicleCtx(role=kw.pop('role', R.ROLE_SCOUT), phase=kw.pop('phase', R.PHASE_MISSION), clearance=KNOWN, **kw)


def gi(**kw):
    d = dict(now=10.0, source=AUTONOMY, source_time=10.0, sp=(5, 0, 15), sp_time=10.0, ctx=ctx(), ctx_time=10.0)
    d.update(kw)
    return GateInputs(**d)


# ---- AC3 -----------------------------------------------------------------------------------------------------
def test_nominal_passes():
    d = gate_step(CFG, gi())
    assert d.verdict is Verdict.PASS and d.setpoint == (5, 0, 15)


@pytest.mark.parametrize('name,over', [
    ('setpoint input timeout', dict(sp_time=9.0)),
    ('arbiter heartbeat timeout', dict(source_time=9.0)),
    ('arbiter never seen', dict(source=None)),
])
def test_timeout_means_hold_at_current_pose_never_last_command(name, over):
    d = gate_step(CFG, gi(**over))
    assert d.verdict is Verdict.HOLD, name
    assert d.setpoint == (0, 0, 15)            # hold at CURRENT pose, not the stale (5,0,15)
    assert d.events[0].rule_id == 'REQ-SAF-10' and d.events[0].action == R.ACT_HOLD


def test_own_status_timeout_hold_unsupported():
    d = gate_step(CFG, gi(ctx_time=5.0))
    assert d.verdict is Verdict.HOLD_FAILED and d.setpoint is None


def test_hold_failed_on_unreliable_even_with_fresh_setpoint():
    d = gate_step(CFG, gi(ctx=ctx(loc_state=R.LOC_UNRELIABLE)))
    assert d.verdict is Verdict.HOLD_FAILED and d.setpoint is None
    assert d.events[0].action == R.ACT_HOLD_FAILED


def test_hold_failed_on_unreliable_during_timeout_hold():
    d = gate_step(CFG, gi(sp_time=0.0, ctx=ctx(loc_state=R.LOC_UNRELIABLE)))
    assert d.verdict is Verdict.HOLD_FAILED
    assert all(e.action != R.ACT_HOLD for e in d.events)     # never reported as a successful HOLD


def test_supervisor_hold_source():
    d = gate_step(CFG, gi(source=HOLD))
    assert d.verdict is Verdict.HOLD and d.setpoint == (0, 0, 15)


def test_reject_holds_at_current_pose():
    d = gate_step(CFG, gi(sp=(500, 0, 15)))
    assert d.verdict is Verdict.REJECT and d.setpoint == (0, 0, 15)
    assert [e.rule_id for e in d.events][0] == 'REQ-SAF-5'


# ---- AC4 -----------------------------------------------------------------------------------------------------
def test_exactly_one_source_active():
    a = Arbiter(is_leader=True)
    a.push(AUTONOMY, 1.0, (1, 1, 15)); a.push(MANUAL_LEADER, 1.0, (9, 9, 15))
    assert a.select(1.1) == (AUTONOMY, (1, 1, 15))
    assert a.set_mode(MANUAL_LEADER)
    assert a.select(1.1) == (MANUAL_LEADER, (9, 9, 15))    # autonomy ignored, never merged
    a.supervisor_hold = True
    assert a.select(1.1) == (HOLD, None)                    # supervisor HOLD outranks both
    a.supervisor_hold = False
    assert a.select(1.1)[0] == MANUAL_LEADER


def test_stale_selected_source_is_hold_not_other_source():
    a = Arbiter(is_leader=True, timeout_s=0.5)
    a.push(AUTONOMY, 1.0, (1, 1, 15)); a.push(MANUAL_LEADER, 5.0, (9, 9, 15))
    assert a.select(5.1) == (HOLD, None)                    # autonomy stale; must not silently fall back to manual
    a.set_mode(MANUAL_LEADER)
    assert a.select(5.1)[0] == MANUAL_LEADER and a.select(6.0) == (HOLD, None)


def test_manual_refused_on_scout_and_unknown_modes_ignored():
    a = Arbiter(is_leader=False)
    assert not a.set_mode(MANUAL_LEADER) and a.mode == AUTONOMY
    assert not a.set_mode('bogus') and a.mode == AUTONOMY


@pytest.mark.parametrize('sp,rule', [((0, 0, 60), 'REQ-SAF-3'), ((500, 0, 20), 'REQ-SAF-5'), ((10, 0, 20), None)])
def test_manual_cannot_bypass_envelope(sp, rule):
    a = Arbiter(is_leader=True)
    a.set_mode(MANUAL_LEADER); a.push(MANUAL_LEADER, 10.0, sp)
    src, out = a.select(10.0)
    assert src == MANUAL_LEADER and out == sp               # arbiter does not enforce: it forwards
    leader_ctx = ctx(role=R.ROLE_LEADER, pos=(0, 0, 35), admissible=R.GridAdmissible((-100, -100), 1, 200, 200, 0, 60, [True] * 40000))
    d = gate_step(CFG, gi(source=src, sp=out, ctx=leader_ctx))
    if rule == 'REQ-SAF-3':
        assert d.verdict is Verdict.PASS and 'REQ-SAF-3' in [e.rule_id for e in d.events]
        assert d.setpoint[2] <= 40.0      # ceiling clamp, then leader preferred band (30-40) in mission phase
    elif rule:
        assert d.verdict is Verdict.REJECT and rule in [e.rule_id for e in d.events]
    assert d.setpoint is None or d.setpoint[2] <= 50.0


def test_manual_leader_still_needs_admissible_volume():
    d = gate_step(CFG, gi(source=MANUAL_LEADER, sp=(10, 0, 35), ctx=ctx(role=R.ROLE_LEADER, pos=(0, 0, 35))))
    assert d.verdict is Verdict.REJECT and 'REQ-SAF-7' in [e.rule_id for e in d.events]
