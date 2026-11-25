#!/usr/bin/env python3
"""P0 demo trace plot: top-down paths + altitude over time. Runs in the sim image:
  p0_plot.py <outdir with p0_trace.csv, p0_events.json> <boundary.yaml>     -> <outdir>/p0_trace.png
Input is the vehicles' own estimates and the declared geofence; no world model.
"""
import csv
import json
import sys

# the image has a pip NumPy 2 that the distro matplotlib cannot load: use the distro packages only
sys.path = [p for p in sys.path if not p.startswith('/usr/local')]
import yaml  # noqa: E402
import matplotlib  # noqa: E402
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

INK, MUTED, GRID, SHADE, ALERT = '#191919', '#666666', '#e6e6e6', '#ececec', '#c62828'
VEHICLES = {'uav_1': ('uav_1 leader', '#257de0'), 'uav_2': ('uav_2 scout', '#f47230'), 'uav_3': ('uav_3 scout', '#00b894')}


def main():
    out, boundary = sys.argv[1], sys.argv[2]
    rows = {v: [] for v in VEHICLES}
    with open(f'{out}/p0_trace.csv') as f:
        for r in csv.DictReader(f):
            rows[r['vehicle']].append((float(r['t_sim']), float(r['x_enu']), float(r['y_enu']), float(r['z_enu']), r['control_mode']))
    with open(f'{out}/p0_events.json') as f:
        events = json.load(f)
    with open(boundary) as f:
        fence = yaml.safe_load(f)['district_polygon']
    t0 = min(r[0][0] for r in rows.values() if r)
    manual = [r for r in rows['uav_1'] if r[4] == 'MANUAL_LEADER']
    clamps = [e['t_sim'] for e in events if e['kind'] == 'safety' and e['vehicle'] == 'uav_1' and e['rule'] == 'REQ-SAF-1' and e['action'] == 1]
    at_clamp = [min(rows['uav_1'], key=lambda r: abs(r[0] - t)) for t in clamps[:1]]

    plt.rcParams.update({'font.size': 10, 'text.color': INK, 'axes.labelcolor': MUTED, 'xtick.color': MUTED, 'ytick.color': MUTED,
                         'axes.edgecolor': GRID, 'axes.spines.top': False, 'axes.spines.right': False})
    fig, (a, b) = plt.subplots(1, 2, figsize=(14, 6.2), gridspec_kw={'width_ratios': [1, 1.15]})
    for v, (name, c) in VEHICLES.items():
        r = rows[v]
        a.plot([p[1] for p in r], [p[2] for p in r], color=c, lw=1.6, label=name)
        a.plot(r[-1][1], r[-1][2], 'o', ms=8, color=c, mec='white', mew=2)
        a.annotate(v, (r[-1][1], r[-1][2]), textcoords='offset points', xytext=(7, 5), color=INK)
        b.plot([p[0] - t0 for p in r], [p[3] for p in r], color=c, lw=2, label=name)
        b.annotate(v, (r[-1][0] - t0, r[-1][3]), textcoords='offset points', xytext=(4, -3 if v != 'uav_2' else 6), color=INK)
    if manual:
        a.plot([p[1] for p in manual], [p[2] for p in manual], color=INK, lw=2.6, ls=(0, (2, 1.2)), label='leader while MANUAL LEADER')
        for p, text, off in ((manual[0], 'takeover', (-52, -16)), (manual[-1], 'back to AUTONOMY', (-22, 40))):
            a.plot(p[1], p[2], 's', ms=7, color=INK, mec='white', mew=1.5)
            a.annotate(text, (p[1], p[2]), textcoords='offset points', xytext=off, color=INK, fontsize=9,
                       arrowprops={'arrowstyle': '-', 'color': MUTED, 'lw': 0.8, 'shrinkB': 5})
        lo, hi = manual[0][0] - t0, manual[-1][0] - t0
        b.axvspan(lo, hi, color=SHADE, zorder=0)
        b.text((lo + hi) / 2, 46, 'MANUAL LEADER', ha='center', color=INK)
    for p in at_clamp:
        a.plot(p[1], p[2], 'X', ms=10, color=ALERT, mec='white', label='gate CLAMP (REQ-SAF-1)')
    for p in at_clamp:
        b.plot(p[0] - t0, p[3], 'X', ms=10, color=ALERT, mec='white', label='gate CLAMP (REQ-SAF-1)', zorder=5)
        b.annotate('gate CLAMP\n40 m band', (p[0] - t0, p[3]), textcoords='offset points', xytext=(-30, 14), color=INK, fontsize=9)
    for lo, hi, text in ((30, 40, 'leader band 30-40 m'), (10, 20, 'scout band 10-20 m')):
        for y in (lo, hi):
            b.axhline(y, color=MUTED, lw=0.8, ls=':', zorder=1)
        b.text(2, hi + 0.5, text, color=MUTED, fontsize=9)
    b.axhline(50, color=ALERT, lw=1, ls='--')
    b.text(2, 50.5, 'hard ceiling 50 m', color=MUTED, fontsize=9)
    xs = [p[0] for p in fence] + [fence[0][0]]
    ys = [p[1] for p in fence] + [fence[0][1]]
    a.plot(xs, ys, color=MUTED, lw=1, ls='--', label='geofence')
    a.set_aspect('equal')
    a.set_title('Top-down paths (map ENU)', loc='left')
    a.set_xlabel('east (m)')
    a.set_ylabel('north (m)')
    b.set_title('Altitude over time', loc='left')
    b.set_xlabel('sim time since trace start (s)')
    b.set_ylabel('altitude AGL (m)')
    b.set_ylim(0, 54)
    for ax in (a, b):
        ax.grid(color=GRID, lw=0.6)
        ax.set_axisbelow(True)
    handles, labels = a.get_legend_handles_labels()
    fig.legend(handles, labels, loc='lower center', ncol=len(labels), frameon=False, fontsize=9)
    fig.suptitle('P0 prototype demo: SIMULATION ONLY (vehicle estimates, not flight validation)', x=0.01, ha='left')
    fig.tight_layout(rect=(0, 0.06, 1, 0.95))
    fig.savefig(f'{out}/p0_trace.png', dpi=130, facecolor='white')
    print(f'PLOT_OK {out}/p0_trace.png')


if __name__ == '__main__':
    main()
