#!/usr/bin/env python3
"""P0 demo evaluation from the recorded trace (stdlib only; host). Writes <outdir>/p0_summary.json, prints EVAL lines.

Checks the story the demo claims, from ROS-side data independent of the HUD: patrol -> MANUAL LEADER (leader moves under the
scripted requests, scouts continue, a gate clamp) -> AUTONOMY. Thresholds are [ENG]. Simulation only.
"""
import csv
import json
import math
import sys

IDS = ('uav_1', 'uav_2', 'uav_3')
SCOUTS = IDS[1:]
BAND = {'uav_1': (30.0, 40.0), 'uav_2': (10.0, 20.0), 'uav_3': (10.0, 20.0)}
BAND_OVERSHOOT_M = 0.5   # [ENG] the gate clamps the commanded point; the flown position may pass it slightly
CEILING_M = 50.0
MODE_LAG_S = 0.5         # [ENG]


def main():
    out = sys.argv[1]
    with open(f'{out}/p0_trace.csv') as f:
        rows = [{'t': float(r['t_sim']), 'v': r['vehicle'], 'p': (float(r['x_enu']), float(r['y_enu']), float(r['z_enu'])),
                 'phase': int(r['phase']), 'mode': r['control_mode'], 'src': r['active_source']} for r in csv.DictReader(f)]
    with open(f'{out}/p0_events.json') as f:
        ev = json.load(f)
    results, fails = {}, 0

    def check(name, ok, **detail):
        nonlocal fails
        results[name] = {'ok': bool(ok), **detail}
        fails += not ok
        print(f"EVAL {name} {'OK' if ok else 'FAIL'} {json.dumps(detail)}")

    def path(v, a, b, source=None):
        r = [x for x in rows if x['v'] == v and a <= x['t'] <= b]
        return sum(math.dist(p['p'][:2], q['p'][:2]) for p, q in zip(r, r[1:]) if source is None or q['src'] == source)

    modes = [(e['t_sim'], e['mode']) for e in ev if e['kind'] == 'mode' and e['vehicle'] == 'uav_1']
    check('leader_mode_sequence', [m for _, m in modes] == ['AUTONOMY', 'MANUAL_LEADER', 'AUTONOMY'], sequence=modes)
    if fails:
        return finish(out, results, fails)
    t_man, t_auto = modes[1][0], modes[2][0]
    mission = {v: next((x['t'] for x in rows if x['v'] == v and x['phase'] == 1), None) for v in IDS}
    check('all_reached_MISSION', all(mission.values()), first_mission_t=mission)
    # patrol window: the 25 s before the takeover
    a = t_man - 25.0
    before = [x for x in rows if a <= x['t'] < t_man - 0.5]
    check('patrol_before', all(path(v, a, t_man) > 15 for v in IDS) and all(x['phase'] == 1 and x['src'] == 'AUTONOMY' and x['mode'] == 'AUTONOMY'
          and BAND[x['v']][0] <= x['p'][2] <= BAND[x['v']][1] for x in before), path_m={v: round(path(v, a, t_man), 1) for v in IDS}, window_s=25)
    moved = path('uav_1', t_man, t_auto, 'MANUAL_LEADER')
    check('leader_moves_under_manual', moved > 10, leader_path_m_while_MANUAL_LEADER_active=round(moved, 1), manual_window_s=round(t_auto - t_man, 1))
    during = [x for x in rows if x['v'] in SCOUTS and t_man <= x['t'] <= t_auto]
    check('scouts_continue', all(path(v, t_man, t_auto) > 20 for v in SCOUTS) and during and all(x['phase'] == 1 and x['src'] == 'AUTONOMY' and x['mode'] == 'AUTONOMY' for x in during),
          path_m={v: round(path(v, t_man, t_auto), 1) for v in SCOUTS})
    req = {e['seq']: e for e in ev if e['kind'] == 'request'}
    acks = {e['seq']: e for e in ev if e['kind'] == 'ack'}
    count = {}
    for r in req.values():
        count[r['type']] = count.get(r['type'], 0) + 1
    rejected = [(req[s]['type'], a_['reason']) for s, a_ in acks.items() if s in req and not a_['accepted']]
    check('operator_requests', count.get(0) == 2 and count.get(2) == 1 and count.get(1, 0) > 50 and not rejected and set(count) <= {0, 1, 2},
          by_type=count, acked=len(set(acks) & set(req)), rejected=rejected[:5])
    # the mode is read from status (about 5 Hz) and trails the arbiter by up to one period: stop short of the switch back
    active = [(e['t_sim'], e['source']) for e in ev if e['kind'] == 'active_source' and e['vehicle'] == 'uav_1'
              and t_man - 0.5 <= e['t_sim'] <= t_auto - MODE_LAG_S]
    check('deadman_alternates_HOLD_and_MANUAL', sum(s == 'MANUAL_LEADER' for _, s in active) >= 4 and sum(s == 'HOLD' for _, s in active) >= 4
          and all(s != 'AUTONOMY' for t, s in active if t > t_man + 0.5), changes=len(active))
    # every velocity request stream ends in HOLD: no leader MANUAL_LEADER activity > 1 s after the last velocity request before it
    vt = sorted(r['t_sim'] for r in req.values() if r['type'] == 1)
    spans = [(t, next((u for u, s in active if u > t and s != 'MANUAL_LEADER'), t_auto)) for t, s in active if s == 'MANUAL_LEADER']
    tail = [round(end - max([t for t in vt if t <= end], default=start), 2) for start, end in spans]
    check('release_to_HOLD_within_1s', bool(tail) and max(tail) <= 1.0, seconds_from_last_request_to_HOLD=tail)
    clamps = [e for e in ev if e['kind'] == 'safety' and e['vehicle'] == 'uav_1' and e['rule'] == 'REQ-SAF-1' and e['action'] == 1 and t_man <= e['t_sim'] <= t_auto]
    zmax = max(x['p'][2] for x in rows if x['v'] == 'uav_1' and t_man <= x['t'] <= t_auto)
    check('gate_clamp', bool(clamps) and 38.0 < zmax <= BAND['uav_1'][1] + BAND_OVERSHOOT_M, clamp_events=len(clamps), first=clamps[0]['detail'] if clamps else None, leader_max_z=round(zmax, 2))
    top = max(x['p'][2] for x in rows)
    check('ceiling', top < CEILING_M, max_z=round(top, 2))
    end = max(x['t'] for x in rows)
    b = end - 20.0
    after = [x for x in rows if x['v'] == 'uav_1' and x['t'] >= b]
    check('autonomy_resumed', t_auto < b and path('uav_1', b, end) > 8 and all(x['src'] == 'AUTONOMY' and x['phase'] == 1 and x['mode'] == 'AUTONOMY' for x in after),
          leader_path_m_last_20s=round(path('uav_1', b, end), 1), back_in_band=bool(after) and BAND['uav_1'][0] <= after[-1]['p'][2] <= BAND['uav_1'][1])
    safety = {}
    for e in ev:
        if e['kind'] == 'safety':
            key = f"{e['vehicle']} {e['rule']} action={e['action']}"
            safety[key] = safety.get(key, 0) + 1
    results['safety_events_all'] = safety
    print(f'EVAL safety_events {json.dumps(safety)}')
    return finish(out, results, fails)


def finish(out, results, fails):
    with open(f'{out}/p0_summary.json', 'w') as f:
        json.dump(results, f, indent=1)
    print('EVAL_OK' if not fails else f'EVAL_FAIL {fails}')
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
