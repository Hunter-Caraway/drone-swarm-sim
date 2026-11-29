#!/usr/bin/env python3
"""Generate worlds/apartment.sdf: a realistic single-floor apartment building.

One entrance (west), a central corridor spine, 8 apartment units each with a doorway, and 2 stairwell
cores by the entrance. Every room is reachable through a doorway — a flood-fill connectivity check
runs before the file is written, so no room can be sealed off. Plain boxes (cheap to render).

Run:  python3 src/swarm_world/tools/gen_apartment.py

Frame: x east, y north, z up, metres. Footprint 2*EXT_X by 2*EXT_Y. Walls are 2.5 m tall so the
drones' lidar plane (~z=1.1) always hits them. The map is bounded to this footprint by the mapper
(FOOTPRINT below), so there are no exterior frontiers.
"""
import os

EXT_X, EXT_Y = 23.0, 17.0      # footprint half-extents
TH = 0.6                        # wall thickness (>= 1 grid cell so walls don't erode)
WALL_H = 2.5
DOOR = 2.6                      # doorway width
CORR = 2.0                      # corridor half-width (4 m corridor)
UNIT_DIV = (-11.0, 0.0, 11.0)   # vertical walls splitting each side into 4 units
UNIT_DOORS = (-17.0, -5.5, 5.5, 17.0)   # doorway x-centre for each unit, into the corridor

segs = []   # (cx, cy, sx, sy)


def hseg(y, x0, x1):
    if x1 - x0 > 0.05:
        segs.append(((x0 + x1) / 2.0, y, x1 - x0, TH))


def vseg(x, y0, y1):
    if y1 - y0 > 0.05:
        segs.append((x, (y0 + y1) / 2.0, TH, y1 - y0))


def hwall(y, x0, x1, doors=()):
    xs = [x0]
    for d in sorted(doors):
        xs += [d - DOOR / 2, d + DOOR / 2]
    xs += [x1]
    for i in range(0, len(xs), 2):
        hseg(y, xs[i], xs[i + 1])


def vwall(x, y0, y1, doors=()):
    ys = [y0]
    for d in sorted(doors):
        ys += [d - DOOR / 2, d + DOOR / 2]
    ys += [y1]
    for i in range(0, len(ys), 2):
        vseg(x, ys[i], ys[i + 1])


# Outer shell; the single entrance is a gap in the WEST wall at corridor height (y=0).
hwall(-EXT_Y, -EXT_X, EXT_X)                 # south
hwall(EXT_Y, -EXT_X, EXT_X)                  # north
vwall(EXT_X, -EXT_Y, EXT_Y)                  # east
vwall(-EXT_X, -EXT_Y, EXT_Y, doors=[0.0])    # west: entrance

# Corridor spine walls, one doorway per unit.
hwall(CORR, -EXT_X + TH, EXT_X - TH, doors=UNIT_DOORS)
hwall(-CORR, -EXT_X + TH, EXT_X - TH, doors=UNIT_DOORS)
# Unit dividers (solid, no inter-unit doors).
for x in UNIT_DIV:
    vseg(x, CORR, EXT_Y)        # north units
    vseg(x, -EXT_Y, -CORR)      # south units

# The two west-end units (x in [-23,-11], north and south) are the stairwell cores (an apartment
# building's stair shafts sit by the entrance). They are kept as plain reachable rooms; a small
# stair stub is added inside each, clear of its doorway, just as a visual cue.
hseg(13.0, -22.0, -19.0)        # NW stairwell stub (away from the x=-17 door)
hseg(-13.0, -22.0, -19.0)       # SW stairwell stub

# Rooms whose interiors connectivity must reach (centre points).
ROOM_CENTRES = []
for xc in (-17.0, -5.5, 5.5, 17.0):
    ROOM_CENTRES.append((xc, (CORR + EXT_Y) / 2))     # north units
    ROOM_CENTRES.append((xc, -(CORR + EXT_Y) / 2))    # south units


def _check_connectivity():
    """Rasterise walls at 0.25 m and flood-fill free space from the entrance; every room centre and
    the whole corridor must be reached. Raises AssertionError on a sealed room."""
    res = 0.25
    W = int((2 * EXT_X) / res) + 2
    H = int((2 * EXT_Y) / res) + 2
    ox, oy = -EXT_X - res, -EXT_Y - res
    occ = [[False] * W for _ in range(H)]

    def mark(cx, cy, sx, sy):
        x0 = int((cx - sx / 2 - ox) / res); x1 = int((cx + sx / 2 - ox) / res)
        y0 = int((cy - sy / 2 - oy) / res); y1 = int((cy + sy / 2 - oy) / res)
        for r in range(max(0, y0), min(H, y1 + 1)):
            for c in range(max(0, x0), min(W, x1 + 1)):
                occ[r][c] = True

    for s in segs:
        mark(*s)
    # everything outside the footprint is wall (bounded building)
    for r in range(H):
        for c in range(W):
            x = ox + (c + 0.5) * res; y = oy + (r + 0.5) * res
            if abs(x) > EXT_X - TH or abs(y) > EXT_Y - TH:
                occ[r][c] = True

    def cell(x, y):
        return int((y - oy) / res), int((x - ox) / res)

    start = cell(-EXT_X + 1.0, 0.0)              # just inside the entrance
    assert not occ[start[0]][start[1]], "entrance blocked"
    seen = [[False] * W for _ in range(H)]
    stack = [start]; seen[start[0]][start[1]] = True
    while stack:
        r, c = stack.pop()
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nr, nc = r + dr, c + dc
            if 0 <= nr < H and 0 <= nc < W and not seen[nr][nc] and not occ[nr][nc]:
                seen[nr][nc] = True; stack.append((nr, nc))

    for (x, y) in ROOM_CENTRES:
        r, c = cell(x, y)
        assert seen[r][c], "room at (%.1f,%.1f) is NOT reachable from the entrance" % (x, y)
    return sum(row.count(True) for row in seen)


def model(i, cx, cy, sx, sy):
    return ("""    <model name="wall_%d"><static>true</static><pose>%.3f %.3f %.3f 0 0 0</pose>
      <link name="l">
        <collision name="c"><geometry><box><size>%.3f %.3f %.3f</size></box></geometry></collision>
        <visual name="v"><geometry><box><size>%.3f %.3f %.3f</size></box></geometry>
          <material><ambient>0.5 0.5 0.55 1</ambient><diffuse>0.5 0.5 0.55 1</diffuse></material></visual>
      </link></model>""" % (i, cx, cy, WALL_H / 2, sx, sy, WALL_H, sx, sy, WALL_H))


def build_sdf():
    walls = "\n".join(model(i, *s) for i, s in enumerate(segs))
    return """<?xml version="1.0" ?>
<!-- Generated by tools/gen_apartment.py. Single-floor apartment: 1 entrance, central corridor,
     8 units + 2 stairwell cores, all reachable. Frame x east / y north / z up, metres. -->
<sdf version="1.10">
  <world name="apartment">
    <physics name="1ms" type="ignored"><max_step_size>0.004</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <gravity>0 0 -9.8</gravity>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <scene><ambient>0.6 0.6 0.6 1</ambient><background>0.3 0.4 0.55 1</background><grid>false</grid></scene>
    <light type="directional" name="sun"><cast_shadows>false</cast_shadows><pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse><specular>0.1 0.1 0.1 1</specular><direction>-0.4 0.3 -0.9</direction></light>
    <model name="ground"><static>true</static><link name="link">
      <collision name="c"><geometry><plane><normal>0 0 1</normal><size>%d %d</size></plane></geometry></collision>
      <visual name="v"><geometry><plane><normal>0 0 1</normal><size>%d %d</size></plane></geometry>
        <material><ambient>0.25 0.27 0.3 1</ambient><diffuse>0.3 0.32 0.35 1</diffuse></material></visual></link></model>
%s
  </world>
</sdf>
""" % (int(4 * EXT_X), int(4 * EXT_Y), int(4 * EXT_X), int(4 * EXT_Y), walls)


if __name__ == "__main__":
    reachable = _check_connectivity()
    out = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "worlds", "apartment.sdf"))
    with open(out, "w") as fh:
        fh.write(build_sdf())
    print("wrote %s: %d wall segments; connectivity OK (%d free cells reachable)"
          % (out, len(segs), reachable))
    print("FOOTPRINT (for mapper bound): x[%.1f,%.1f] y[%.1f,%.1f]" % (-EXT_X, EXT_X, -EXT_Y, EXT_Y))
