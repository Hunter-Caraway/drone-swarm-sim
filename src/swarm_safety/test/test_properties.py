"""AC2: randomized (seeded, 60k cases) property test: no PASS/REJECT-hold/HOLD output above 50 m AGL or outside the geofence.
hypothesis is not installed in the sim image; a seeded random sweep is used instead (reproducible; seed printed on failure)."""
import math
import random

from swarm_safety import rules as R
from swarm_safety.arbiter import Arbiter
from swarm_safety.gate_core import GateInputs, gate_step
from swarm_safety.rules import Box, BoxMap, Config, Peer, VehicleCtx, Verdict

N = 60000
SEED = 20261124


def _rand_ctx(rng, cfg):
    def inside():
        while True:
            x, y = rng.uniform(-90, 90), rng.uniform(-95, 95)
            if R.inside_geofence(cfg, x, y, inset=0.0):
                return x, y
    x, y = inside()
    obstacles = [Box((a, b, 0), (a + rng.uniform(1, 15), b + rng.uniform(1, 15), rng.uniform(5, 30)))
                 for a, b in ((rng.uniform(-80, 80), rng.uniform(-80, 80)) for _ in range(rng.randint(0, 6)))]
    return VehicleCtx(
        pos=(x, y, rng.uniform(0, 49.9)), role=rng.choice([R.ROLE_LEADER, R.ROLE_SCOUT]), phase=rng.randint(0, 4),
        loc_state=rng.choice([0, 0, 0, 1, 3]), sigma_h=rng.uniform(0, 3), sigma_v=rng.uniform(0, 3),
        peers=[Peer('p', (rng.uniform(-80, 80), rng.uniform(-80, 80), rng.uniform(0, 50)))] if rng.random() < .5 else [],
        clearance=BoxMap(obstacles, Box((-120, -120, -1), (120, 120, 100))) if rng.random() < .8 else None)


def test_no_output_above_ceiling_or_outside_geofence():
    rng = random.Random(SEED)
    cfg = Config(require_map=False)
    counts = {v: 0 for v in Verdict}
    for i in range(N):
        ctx = _rand_ctx(rng, cfg)
        cfg.enforce_leader_admissible = rng.random() < .5
        sp = (rng.uniform(-400, 400), rng.uniform(-400, 400), rng.uniform(-20, 400)) if rng.random() < .5 else (
            ctx.pos[0] + rng.uniform(-30, 30), ctx.pos[1] + rng.uniform(-30, 30), rng.uniform(0, 120))
        if rng.random() < .02:
            sp = (rng.choice([math.nan, math.inf, -math.inf, 1.0]), 1.0, rng.choice([math.nan, 5.0]))
        now = 100.0
        src = rng.choice(['AUTONOMY', 'MANUAL_LEADER', 'HOLD', None])
        d = gate_step(cfg, GateInputs(now, src, now - rng.choice([0, 0, 0.1, 2.0]), sp, now - rng.choice([0, 0, 0.1, 2.0]),
                                      ctx if rng.random() > .05 else None, now - rng.choice([0, 0, 0.5, 5.0])))
        counts[d.verdict] += 1
        if d.setpoint is not None:
            x, y, z = d.setpoint
            assert all(map(math.isfinite, d.setpoint)), (SEED, i, sp)
            assert z <= cfg.ceiling_agl_m, (SEED, i, ctx, sp, d)
            if d.verdict is Verdict.PASS:
                assert R.inside_geofence(cfg, x, y, inset=0.0), (SEED, i, ctx, sp, d)   # forwarded commands only
        if d.verdict is Verdict.HOLD_FAILED:
            assert d.setpoint is None and d.events[-1].action == R.ACT_HOLD_FAILED
    # sanity: the sweep actually exercised every branch
    assert all(counts[v] > 100 for v in (Verdict.PASS, Verdict.REJECT, Verdict.HOLD)), counts


def test_manual_and_autonomy_both_bounded_via_arbiter_and_gate():
    rng = random.Random(SEED + 1)
    cfg = Config(require_map=False, enforce_leader_admissible=False)
    for i in range(20000):
        ctx = _rand_ctx(rng, cfg)
        arb = Arbiter(is_leader=True, timeout_s=0.5)
        arb.set_mode(rng.choice(['AUTONOMY', 'MANUAL_LEADER']))
        for s in ('AUTONOMY', 'MANUAL_LEADER'):
            arb.push(s, 10.0, (rng.uniform(-300, 300), rng.uniform(-300, 300), rng.uniform(-10, 300)))
        src, sp = arb.select(10.0)
        d = gate_step(cfg, GateInputs(10.0, src, 10.0, sp, 10.0, ctx, 10.0))
        if d.setpoint is not None:
            assert d.setpoint[2] <= cfg.ceiling_agl_m, (i, d)
