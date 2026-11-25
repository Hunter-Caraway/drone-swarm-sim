#!/usr/bin/env python3
"""WP-P1 EVALUATION tool (not autonomy): distance from planned patrol points, or from a flown trace, to the world's collision boxes.

It reads the world SDF, i.e. simulator truth. Only evaluation may do that (AGENTS rule 3a); nothing in src/swarm_agent imports this.

  wp_p1_clearance_check.py plan                 every point of every planned route (nominal, from the manifest spawn points)
  wp_p1_clearance_check.py trace <trace.csv>    every airborne sample of a flown trace (columns vehicle, x_enu, y_enu, z_enu)

Boxes are conservative axis-aligned bounds of each rotated collision shape. Ground plane excluded (altitude bands cover it).
Pass: >= REQUIRED_M for patrol-altitude flight (REQ-SAF-4: 5 m + 0.5 m vehicle radius); the launch columns are reported separately.
"""
import csv
import math
import os
import sys
import xml.etree.ElementTree as ET

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path[:0] = [os.path.join(ROOT, "src", p) for p in ("swarm_agent", "swarm_safety", "swarm_bringup")]
REQUIRED_M = 5.5          # [ENG] 5 m hard clearance + vehicle radius
MIN_ALT_M = 9.0           # [ENG] below this a sample is takeoff / landing, not patrol


def rot(rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def apply(m, v):
    return [sum(m[i][k] * v[k] for k in range(3)) for i in range(3)]


def boxes(sdf):
    out = []
    for model in ET.parse(sdf).getroot().find("world").findall("model"):
        if model.get("name") in ("ground", "launch_pad"):
            continue
        for link in model.findall("link"):
            for col in link.findall("collision"):
                R, t = [[1, 0, 0], [0, 1, 0], [0, 0, 1]], [0.0, 0.0, 0.0]
                for node in (model, link, col):
                    v = [float(x) for x in (node.findtext("pose") or "0 0 0 0 0 0").split()]
                    t = [t[i] + apply(R, v[:3])[i] for i in range(3)]
                    R = mul(R, rot(v[3:]))
                g = col.find("geometry")
                if g.find("box") is not None:
                    size = [float(x) for x in g.findtext("box/size").split()]
                elif g.find("cylinder") is not None:
                    d = 2 * float(g.findtext("cylinder/radius"))
                    size = [d, d, float(g.findtext("cylinder/length"))]
                elif g.find("sphere") is not None:
                    size = [2 * float(g.findtext("sphere/radius"))] * 3
                else:
                    raise SystemExit(f"unhandled geometry in {model.get('name')}")
                half = [sum(abs(R[i][k]) * size[k] / 2 for k in range(3)) for i in range(3)]
                out.append((model.get("name"), [t[i] - half[i] for i in range(3)], [t[i] + half[i] for i in range(3)]))
    if not out:
        raise SystemExit("no collision boxes found")
    return out


def nearest(bx, p):
    return min((math.sqrt(sum(max(lo[i] - p[i], 0.0, p[i] - hi[i]) ** 2 for i in range(3))), n) for n, lo, hi in bx)


def main():
    from swarm_agent import patrol as pt
    from swarm_bringup import manifest as mf
    bx = boxes(os.path.join(ROOT, "src/swarm_world/worlds/rubble_district.sdf"))
    pts = {}
    if sys.argv[1] == "plan":
        plan = pt.load_plan(os.path.join(ROOT, "src/swarm_agent/config/p0_patrol.yaml"))
        for v in mf.load(os.path.join(ROOT, "config/vehicles.yaml")).vehicles:
            p = plan.vehicles[v.id]
            lead, loop = pt.build_route(p, (*v.spawn_xyz[:2], p.takeoff_alt_m))
            column = pt.Polyline([(*v.spawn_xyz[:2], MIN_ALT_M), (*v.spawn_xyz[:2], p.takeoff_alt_m)], False).samples()
            pts[v.id] = column + pt.Polyline(lead, False).samples() + pt.Polyline(loop, True).samples()
    else:
        with open(sys.argv[2]) as f:
            for r in csv.DictReader(f):
                z = float(r["z_enu"])
                if z >= MIN_ALT_M:
                    pts.setdefault(r["vehicle"], []).append((float(r["x_enu"]), float(r["y_enu"]), z))
    ok = bool(pts) and len(pts) == 3
    print(f"{len(bx)} collision boxes, tallest {max(b[2][2] for b in bx):.1f} m")
    for vid, ps in sorted(pts.items()):
        d, name, p = min((*nearest(bx, p), p) for p in ps)
        good = d >= REQUIRED_M
        ok &= good
        print(f"{vid}: min clearance {d:.2f} m to {name} at ({p[0]:.1f},{p[1]:.1f},{p[2]:.1f}) over {len(ps)} samples "
              f"(required {REQUIRED_M}) {'OK' if good else 'FAIL'}")
    print("CLEARANCE_OK" if ok else "CLEARANCE_FAIL")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
