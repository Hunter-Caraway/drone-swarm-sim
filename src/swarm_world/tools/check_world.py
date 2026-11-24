#!/usr/bin/env python3
"""Static checks for the swarm_world package (WP-03 AC2, AC3).

  - JSON-schema validation of config/*.yaml against schemas/*.json
  - max structure height <= 25 m (from SDF collision bounds)
  - open lanes >= 12 m between structures/landmarks
  - SDF <-> config consistency (thermal sources), everything inside R_bound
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
        for link in m.findall("link"):
            if link.find("pose") is not None:
                raise SystemExit("link poses unsupported by checker")
            for c in link.findall("collision"):
                pts += collision_points(c, mp)
        models[m.get("name")] = {"pose": mp, "pts": pts, "el": m}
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


def main():
    pkg = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(__file__), "..")
    pkg = os.path.abspath(pkg)
    load = lambda p: yaml.safe_load(open(os.path.join(pkg, p)))
    cfg = {n: load(f"config/{n}.yaml") for n in ("boundary", "landmarks", "thermal_sources", "gps_zones")}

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
    if not {"weak", "denied", "compromised"} <= kinds:
        err(f"gps_zones missing kinds: {{weak,denied,compromised}} - {kinds}")
    for z in cfg["gps_zones"]["gps_zones"]:
        k, ef = z["kind"], z["effect"]
        need = {"weak": ["noise_scale"], "compromised": ["offset_m"]}.get(k, [])
        for r in need:
            if r not in ef:
                err(f"zone {z['id']} ({k}) missing effect.{r}")
    ids = [x["id"] for k in ("landmarks", "structures") for x in cfg["landmarks"][k]]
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
