"""Unit tests for the D* Lite planner."""
import math

import numpy as np
import pytest

from swarm_search.dstar_lite import DStarLite


def path_cost(path):
    return sum(math.dist(path[i], path[i + 1]) for i in range(len(path) - 1))


def test_straight_line_no_obstacles():
    blocked = np.zeros((20, 20), bool)
    d = DStarLite(blocked, (2, 2), (2, 17))
    d.compute()
    p = d.extract_path()
    assert p is not None and p[0] == (2, 2) and p[-1] == (2, 17)
    assert path_cost(p) == pytest.approx(15.0, abs=1e-6)   # 15 straight steps


def test_routes_through_gap():
    blocked = np.zeros((20, 20), bool)
    blocked[10, 0:18] = True                 # wall with a gap at cols 18,19
    d = DStarLite(blocked, (2, 2), (17, 2))
    d.compute()
    p = d.extract_path()
    assert p is not None and p[-1] == (17, 2)
    # the only way across row 10 is the gap
    assert all(c >= 18 for (r, c) in p if r == 10)


def test_unreachable_returns_none():
    blocked = np.zeros((20, 20), bool)
    blocked[10, :] = True                     # full wall, no gap
    d = DStarLite(blocked, (2, 2), (17, 2))
    d.compute()
    assert d.extract_path() is None


def test_incremental_shortens_when_door_opens():
    blocked = np.zeros((20, 20), bool)
    blocked[10, 0:18] = True
    d = DStarLite(blocked, (2, 2), (17, 2))
    d.compute()
    long_cost = path_cost(d.extract_path())
    # open a door right between start and goal and tell the planner only what changed
    nb = blocked.copy()
    nb[10, 2] = False
    d.update_start((2, 2))
    d.set_blocked(nb, [(10, 2)])
    d.compute()
    p2 = d.extract_path()
    assert p2 is not None and any(r == 10 and c == 2 for r, c in p2)
    assert path_cost(p2) < long_cost          # incremental repair found the shorter route


def test_incremental_reroutes_when_path_blocked():
    blocked = np.zeros((20, 20), bool)
    d = DStarLite(blocked, (2, 10), (17, 10))
    d.compute()
    assert d.extract_path() is not None
    # drop a wall across the straight route, with a gap at the edges
    nb = blocked.copy()
    nb[10, 2:19] = True
    changed = [(10, c) for c in range(2, 19)]
    d.set_blocked(nb, changed)
    d.compute()
    p = d.extract_path()
    assert p is not None and p[-1] == (17, 10)
    assert all(not nb[r, c] or (r, c) == (17, 10) for r, c in p)   # never steps on a blocked cell


def test_goal_cell_always_enterable():
    # goal sits in an inflated/blocked cell; planner must still reach it
    blocked = np.zeros((20, 20), bool)
    blocked[17, 2] = True
    d = DStarLite(blocked, (2, 2), (17, 2))
    d.compute()
    p = d.extract_path()
    assert p is not None and p[-1] == (17, 2)


def test_start_equals_goal():
    blocked = np.zeros((10, 10), bool)
    d = DStarLite(blocked, (5, 5), (5, 5))
    d.compute()
    assert d.extract_path() == [(5, 5)]
