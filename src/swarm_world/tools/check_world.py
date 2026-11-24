#!/usr/bin/env python3
"""Static checks for the swarm_world package (WP-03 r1 AC2, AC3, AC4).

  - JSON-schema validation of config/*.yaml against schemas/*.json
  - max structure height <= 25 m (from SDF collision bounds)
  - open lanes >= 12 m between structures/landmarks
  - SDF <-> config consistency (thermal sources), everything inside R_bound
  - flat ground plane at z = 0, no heightmap (REQ-W-8)
  - GPS zone kinds weak|denied|inconsistent + params (REQ-W-5)
  - truth-file SIMULATION TRUTH headers (REQ-TRUTH-1)
  - overhang vs 5 m clearance, low-contrast POI, occluded POI (ray test), initial safe volume
    clear of obstacles by >= 5 m (REQ-W-3/4/7)
Exit code 0 only if every check passes.  Usage: check_world.py [package_dir]
"""
import json
import math
import os
import re
import sys
import xml.etree.ElementTree as ET

import yaml

MAX_HEIGHT_M = 25.0
MIN_LANE_M = 12.0
errors = []


def err(msg):
    errors.append(msg)
    print(f"FAIL: {msg}")


def ok(msg):
    print(f"ok:   {msg}")


# ---- schema validation (uses jsonschema when installed, else a small subset validator)
def mini_validate(inst, sch, path="$"):
    out = []
    t = sch.get("type")
    tm = {"object": dict, "array": list, "string": str, "number": (int, float), "integer": int}
    if t and (not isinstance(inst, tm[t]) or (t in ("number", "integer") and isinstance(inst, bool))):
        return [f"{path}: expected {t}"]
    if "enum" in sch and inst not in sch["enum"]:
        out.append(f"{path}: {inst!r} not in {sch['enum']}")
    if t == "string":
        if "pattern" in sch and not re.search(sch["pattern"], inst):
            out.append(f"{path}: does not match {sch['pattern']}")
        if len(inst) < sch.get("minLength", 0):
            out.append(f"{path}: too short")
    if t == "number":
        if "minimum" in sch and inst < sch["minimum"]:
            out.append(f"{path}: < minimum")
        if "maximum" in sch and inst > sch["maximum"]:
            out.append(f"{path}: > maximum")
    if t == "array":
        if len(inst) < sch.get("minItems", 0):
            out.append(f"{path}: fewer than {sch['minItems']} items")
        if len(inst) > sch.get("maxItems", 10**9):
            out.append(f"{path}: more than {sch['maxItems']} items")
        for i, v in enumerate(inst):
            if "items" in sch:
                out += mini_validate(v, sch["items"], f"{path}[{i}]")
    if t == "object":
        for r in sch.get("required", []):
            if r not in inst:
                out.append(f"{path}: missing '{r}'")
        props = sch.get("properties", {})
        for k, v in inst.items():
            if k in props:
                out += mini_validate(v, props[k], f"{path}.{k}")
            elif sch.get("additionalProperties") is False:
                out.append(f"{path}: unexpected '{k}'")
    return out


def validate(inst, sch):
    try:
        import jsonschema
        v = jsonschema.Draft7Validator(sch)
        return [f"{'.'.join(map(str, e.path))}: {e.message}" for e in v.iter_errors(inst)]
    except ImportError:
        return mini_validate(inst, sch)


# ---- SDF geometry
def rot(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def parse_pose(el):
    p = el.find("pose") if el is not None else None
    v = [float(x) for x in p.text.split()] if p is not None and p.text else [0.0] * 6
    return v + [0.0] * (6 - len(v))


def compose(a, b):
    ra, rb = rot(*a[3:]), rot(*b[3:])
    t = [a[i] + sum(ra[i][j] * b[j] for j in range(3)) for i in range(3)]
    # only need translation + rotation matrix; return (t, R)
    R = [[sum(ra[i][k] * rb[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
    return t, R


def collision_points(coll, mpose):
    """World-frame corner points (box) / extreme points (cylinder, sphere) of one collision."""
    cpose = parse_pose(coll)
    t, R = compose(mpose, cpose)
    g = coll.find("geometry")
    pts = []
    box = g.find("box")
    cyl = g.find("cylinder")
    sph = g.find("sphere")
    if g.find("plane") is not None:
        return pts  # infinite ground plane handled separately
    if box is not None:
        sx, sy, sz = [float(x) / 2 for x in box.find("size").text.split()]
        local = [(a * sx, b * sy, c * sz) for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)]
    elif cyl is not None:
        r, h = float(cyl.find("radius").text), float(cyl.find("length").text) / 2
        local = [(r * math.cos(k * math.pi / 8), r * math.sin(k * math.pi / 8), s * h)
                 for k in range(16) for s in (-1, 1)]
    elif sph is not None:
        r = float(sph.find("radius").text)
        # conservative axis-aligned bounding cube (rotation-invariant bound uses a sphere)
        return [(t[0] + a * r, t[1] + b * r, t[2] + c * r) for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)]
    else:
        return pts
    for lp in local:
        pts.append(tuple(t[i] + sum(R[i][j] * lp[j] for j in range(3)) for i in range(3)))
    return pts


def aabb(pts):
    return [min(p[i] for p in pts) for i in range(3)], [max(p[i] for p in pts) for i in range(3)]


def load_models(sdf_path):
    root = ET.parse(sdf_path).getroot()
    world = root.find("world")
    models = {}
    for m in world.findall("model"):
        mp = parse_pose(m)
        pts = []
        boxes = []  # (name, lo, hi) world AABBs per collision (exact for unrotated boxes)
        for link in m.findall("link"):
            if link.find("pose") is not None:
                raise SystemExit("link poses unsupported by checker")
            for c in link.findall("collision"):
                cp = collision_points(c, mp)
                pts += cp
                if cp:
                    lo, hi = aabb(cp)
                    boxes.append((c.get("name"), lo, hi))
        models[m.get("name")] = {"pose": mp, "pts": pts, "el": m, "boxes": boxes}
    return models


def gap_2d(a, b):
    (alo, ahi), (blo, bhi) = a, b
    dx = max(0.0, alo[0] - bhi[0], blo[0] - ahi[0])
    dy = max(0.0, alo[1] - bhi[1], blo[1] - ahi[1])
    return math.hypot(dx, dy)


def in_poly(x, y, poly):
    c = False
    for i in range(len(poly)):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % len(poly)]
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            c = not c
    return c


def seg_hits_box(p0, p1, lo, hi):
    """Slab test: does segment p0->p1 intersect AABB [lo, hi]?"""
    t0, t1 = 0.0, 1.0
    for i in range(3):
        d = p1[i] - p0[i]
        if abs(d) < 1e-12:
            if p0[i] < lo[i] or p0[i] > hi[i]:
                return False
            continue
        a, b = (lo[i] - p0[i]) / d, (hi[i] - p0[i]) / d
        if a > b:
            a, b = b, a
        t0, t1 = max(t0, a), min(t1, b)
        if t0 > t1:
            return False
    return True


def dist_pt_rect(px, py, lo, hi):
    return math.hypot(max(lo[0] - px, 0.0, px - hi[0]), max(lo[1] - py, 0.0, py - hi[1]))


TRUTH_HEADER = "SIMULATION TRUTH — emulators and swarm_eval only"


def main():
    pkg = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(__file__), "..")
    pkg = os.path.abspath(pkg)
    load = lambda p: yaml.safe_load(open(os.path.join(pkg, p)))
    cfg = {n: load(f"config/{n}.yaml") for n in ("boundary", "landmarks", "thermal_sources", "gps_zones", "initial_safe_volume")}

    # AC3: schemas
    for n, inst in cfg.items():
        sch = json.load(open(os.path.join(pkg, f"schemas/{n}.schema.json")))
        e = validate(inst, sch)
        for x in e:
            err(f"schema {n}: {x}")
        if not e:
            ok(f"{n}.yaml validates against schemas/{n}.schema.json")

    # semantic config checks
    kinds = {z["kind"] for z in cfg["gps_zones"]["gps_zones"]}
    if kinds != {"weak", "denied", "inconsistent"}:
        err(f"gps_zones kinds must be exactly weak/denied/inconsistent (>=1 each): {kinds}")
    else:
        ok("gps_zones have all kinds weak, denied, inconsistent (no 'compromised')")
    for z in cfg["gps_zones"]["gps_zones"]:
        k, ef = z["kind"], z["effect"]
        need = {"weak": ["noise_scale"],
                "inconsistent": ["bias_m", "drift_m_per_s", "jump_m", "jump_period_s"]}.get(k, [])
        for r in need:
            if r not in ef:
                err(f"zone {z['id']} ({k}) missing effect.{r}")
    for n in ("gps_zones", "thermal_sources", "landmarks"):
        first = open(os.path.join(pkg, f"config/{n}.yaml"), encoding="utf-8").readline()
        if first.lstrip("# ").startswith(TRUTH_HEADER):
            ok(f"{n}.yaml carries the SIMULATION TRUTH header")
        else:
            err(f"{n}.yaml first line must be the '{TRUTH_HEADER}' header comment")
    ids = [x["id"] for k in ("landmarks", "structures") for x in cfg["landmarks"][k]]
    ids += [x["id"] for x in cfg["landmarks"]["overhangs"]]
    ids += [x["id"] for x in cfg["thermal_sources"]["thermal_sources"]] + [z["id"] for z in cfg["gps_zones"]["gps_zones"]]
    if len(ids) != len(set(ids)):
        err("duplicate ids across config files")
    rb = cfg["boundary"]["r_bound_m"]
    poly = cfg["boundary"]["district_polygon"]
    for (x, y) in poly:
        if math.hypot(x, y) > rb:
            err(f"district polygon vertex ({x},{y}) outside R_bound")
    allpts = [z_pt for z in cfg["gps_zones"]["gps_zones"] for z_pt in z["polygon"]]
    allpts += [tuple(l["position"]) for l in cfg["landmarks"]["landmarks"] + cfg["landmarks"]["structures"]]
    allpts += [tuple(t["position"][:2]) for t in cfg["thermal_sources"]["thermal_sources"]]
    for (x, y) in allpts:
        if not in_poly(x, y, poly):
            err(f"point ({x},{y}) outside district polygon")
    if len(cfg["landmarks"]["landmarks"]) < 4:
        err("fewer than 4 landmarks")
    px, py = cfg["boundary"]["launch_pad"]["position"]
    if math.hypot(px, py) < 3.0 or math.hypot(px, py) > 40:
        err("launch pad not near-but-not-at origin")
    ok("semantic config checks done")

    # AC2: SDF geometry
    models = load_models(os.path.join(pkg, "worlds/rubble_district.sdf"))
    zmax, who = 0.0, ""
    for name, m in models.items():
        if name == "ground" or not m["pts"]:
            continue
        top = max(p[2] for p in m["pts"])
        if top > zmax:
            zmax, who = top, name
    print(f"max structure height: {zmax:.2f} m ({who})")
    if zmax > MAX_HEIGHT_M:
        err(f"max structure height {zmax:.2f} > {MAX_HEIGHT_M}")
    else:
        ok(f"max structure height {zmax:.2f} m <= {MAX_HEIGHT_M} m")
    for name, m in models.items():
        for p in m["pts"]:
            if math.hypot(p[0], p[1]) > rb and name != "ground":
                err(f"{name} extends outside R_bound")
                break

    # AC2 (r1 delta 1): flat ground plane at z = 0, no terrain heightmap
    sdf_root = ET.parse(os.path.join(pkg, "worlds/rubble_district.sdf")).getroot()
    if sdf_root.find(".//heightmap") is not None:
        err("SDF contains a <heightmap>; ground must be a flat plane")
    gel = models.get("ground", {}).get("el")
    gplane = gel.find(".//collision/geometry/plane") if gel is not None else None
    if gplane is None:
        err("model 'ground' has no <plane> collision")
    else:
        nrm = [float(x) for x in gplane.find("normal").text.split()]
        gp = parse_pose(gel)
        gp += [0.0] * (6 - len(gp))
        if nrm != [0.0, 0.0, 1.0] or gp != [0.0] * 6:
            err(f"ground plane must have normal 0 0 1 and pose 0 (normal={nrm}, pose={gp})")
        else:
            ok("ground is a flat plane at z = 0 (normal +Z), no heightmap")
    if len([n for n in models if n.startswith("bld_")]) not in (2, 3):
        err("expected 2-3 bld_* structures")
    obstacle_models = {n: m for n, m in models.items() if n != "ground" and m["pts"]}

    # AC4: overhang relevant to the 5 m clearance (REQ-W-3)
    SCOUT_MIN, CLR = 10.0, 5.0
    ovh_ok = False
    for o in cfg["landmarks"]["overhangs"]:
        m = models.get(o["id"])
        if m is None:
            err(f"overhang {o['id']} not in SDF")
            continue
        slabs = [((hi[0] - lo[0]) * (hi[1] - lo[1]), lo[2], hi[2]) for (_, lo, hi) in m["boxes"] if lo[2] > 2.0]
        if not slabs:
            err(f"overhang {o['id']} has no elevated slab (underside > 2 m)")
            continue
        _, under, top = max(slabs)  # principal (largest-footprint) slab
        if abs(under - o["underside_m"]) > 0.3 or abs(top - o["top_m"]) > 0.3:
            err(f"overhang {o['id']} config underside/top {o['underside_m']}/{o['top_m']} vs SDF {under:.2f}/{top:.2f}")
        # nothing can pass beneath with 5 m to both ground and soffit (<= 2*5 m),
        # and the top is inside the scout band (< 10 m) so overflight at 10 m has < 5 m clearance.
        if under <= 2 * CLR and top < SCOUT_MIN + CLR:
            ovh_ok = True
            ok(f"overhang {o['id']}: soffit {under:.1f} m, top {top:.1f} m -> forces 5 m clearance reasoning")
        else:
            err(f"overhang {o['id']} (soffit {under:.1f}, top {top:.1f}) not relevant to 5 m clearance")
    if not ovh_ok:
        err("no overhang relevant to the 5 m clearance")

    # AC4: low-contrast POI + occluded POI
    amb = cfg["thermal_sources"]["ambient_reference_k"]
    pois = [t for t in cfg["thermal_sources"]["thermal_sources"] if t["kind"] == "warm_poi"]
    lows = []
    for t in pois:
        dT = t["temperature_k"] - amb
        if t["contrast"] == "low":
            lows.append(t["id"])
            if not 0 < dT <= 5.0:
                err(f"{t['id']} declared low contrast but dT={dT:.1f} K (need 0 < dT <= 5)")
        elif dT < 12.0:
            err(f"{t['id']} declared normal contrast but dT={dT:.1f} K (< 12)")
    if lows:
        ok(f"low-contrast warm POI present: {lows}")
    else:
        err("no low-contrast warm POI")
    occ_ok = []
    for t in pois:
        if t["visibility"] != "partially_occluded":
            continue
        occ = t.get("occluder")
        if occ not in models:
            err(f"{t['id']} occluder {occ!r} not in SDF")
            continue
        tx, ty, tz = t["position"]
        blockers = [b for b in models[occ]["boxes"]]
        blocked, total = 0, 72
        for k in range(total):
            a = 2 * math.pi * k / total
            drone = (tx + 25.0 * math.cos(a), ty + 25.0 * math.sin(a), 15.0)  # 25 m ring at 15 m AGL
            others = [b for n2, m2 in obstacle_models.items() for b in m2["boxes"] if n2 != "ground"]
            if any(seg_hits_box(drone, (tx, ty, tz), lo, hi) for (_, lo, hi) in others):
                blocked += 1
        frac = blocked / total
        print(f"{t['id']}: line of sight blocked from {blocked}/{total} bearings (25 m ring, 15 m AGL)")
        if 0.15 <= frac <= 0.85:
            occ_ok.append(t["id"])
        else:
            err(f"{t['id']} blocked fraction {frac:.2f} not in [0.15, 0.85] (must be hidden from some, visible from some)")
    if occ_ok:
        ok(f"POI occluded from some approach directions and visible from others: {occ_ok}")
    else:
        err("no partially occluded POI")

    # AC4: initial safe volume clear (REQ-W-7)
    isv = cfg["initial_safe_volume"]["initial_safe_volume"]
    cx, cy = isv["center"]
    need = isv["radius_m"] + max(isv["min_clearance_m"], CLR)
    pad = cfg["boundary"]["launch_pad"]
    if list(pad["position"]) != list(isv["center"]) or pad["id"] != isv["pad_id"]:
        err("safe volume centre/pad_id does not match boundary.yaml launch_pad")
    if isv["radius_m"] < 6 or isv["z_min_agl_m"] != 0 or isv["z_max_agl_m"] < 45:
        err("safe volume must span 0-45 m AGL with radius >= 6 m")
    worst_isv = (1e9, "")
    for name, m in obstacle_models.items():
        if name == "launch_pad":
            continue
        zlo, zhi = min(p[2] for p in m["pts"]), max(p[2] for p in m["pts"])
        if zhi < isv["z_min_agl_m"] or zlo > isv["z_max_agl_m"]:
            continue
        lo, hi = aabb(m["pts"])
        d = dist_pt_rect(cx, cy, lo, hi) - isv["radius_m"]
        if d < worst_isv[0]:
            worst_isv = (d, name)
        if d < max(isv["min_clearance_m"], CLR):
            err(f"{name} is {d:.1f} m from the safe-volume column (< {CLR} m clearance)")
    for t in cfg["thermal_sources"]["thermal_sources"]:
        if math.hypot(t["position"][0] - cx, t["position"][1] - cy) < need:
            err(f"thermal source {t['id']} inside safe volume + clearance")
    for z in cfg["gps_zones"]["gps_zones"]:
        if any(in_poly(cx + isv["radius_m"] * math.cos(k * math.pi / 8), cy + isv["radius_m"] * math.sin(k * math.pi / 8), z["polygon"]) for k in range(16)) or in_poly(cx, cy, z["polygon"]):
            err(f"GPS zone {z['id']} overlaps the initial safe volume")
    if math.hypot(cx, cy) + need > rb or isv["z_max_agl_m"] > 50:
        err("safe volume outside R_bound or above the 50 m ceiling")
    print(f"nearest obstacle to safe-volume column: {worst_isv[0]:.1f} m ({worst_isv[1]})")
    if not any("safe" in e for e in errors):
        ok(f"initial safe volume r={isv['radius_m']} m, 0-{isv['z_max_agl_m']} m AGL is obstacle-free with >= {CLR} m clearance")

    # config/SDF consistency
    for s in cfg["landmarks"]["structures"] + cfg["landmarks"]["landmarks"]:
        if s["id"] not in models:
            err(f"{s['id']} not in SDF")
            continue
        top = max(p[2] for p in models[s["id"]]["pts"])
        if top > s["height_m"] + 0.6 or top < s["height_m"] - 0.6:
            err(f"{s['id']} configured height {s['height_m']} vs SDF {top:.2f}")
    for t in cfg["thermal_sources"]["thermal_sources"]:
        m = models.get(t["id"])
        if m is None:
            err(f"thermal {t['id']} not in SDF")
            continue
        if any(abs(m["pose"][i] - t["position"][i]) > 1e-6 for i in range(3)):
            err(f"thermal {t['id']} pose mismatch")
        te = m["el"].find(".//temperature")
        if te is None or abs(float(te.text) - t["temperature_k"]) > 1e-6:
            err(f"thermal {t['id']} temperature mismatch")
    sdf_th = {n for n in models if n.startswith("th_")}
    if sdf_th != {t["id"] for t in cfg["thermal_sources"]["thermal_sources"]}:
        err("SDF thermal models differ from thermal_sources.yaml")
    ok("config/SDF consistency checked")

    # lanes between structures + landmarks
    st = {n: aabb(m["pts"]) for n, m in models.items() if n.startswith(("bld_", "lm_")) and m["pts"]}
    names = sorted(st)
    worst = (1e9, "")
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            g = gap_2d(st[a], st[b])
            if g < worst[0]:
                worst = (g, f"{a} <-> {b}")
            if g < MIN_LANE_M:
                err(f"lane {a} <-> {b} only {g:.1f} m < {MIN_LANE_M}")
    print(f"narrowest structure gap: {worst[0]:.1f} m ({worst[1]})")
    if not any("lane" in e for e in errors):
        ok(f"all structure gaps >= {MIN_LANE_M} m")

    print("RESULT:", "FAIL" if errors else "PASS")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
