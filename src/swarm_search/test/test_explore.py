"""Unit tests for frontier detection and clustering helpers."""
import numpy as np

from swarm_search.explore_node import _cluster, _nearest, frontier_cells


def test_frontier_cells_on_boundary():
    # left half free, right half unknown; a wall column in the middle is occupied
    g = np.full((10, 10), -1, dtype=np.int8)
    g[:, 0:5] = 0                    # free
    cells = frontier_cells(g)
    # frontier = free cells adjacent to unknown -> column 4 (touching unknown col 5)
    assert cells, "expected some frontier cells"
    assert all(c == 4 for (r, c) in cells)
    assert len(cells) == 10


def test_frontier_excludes_fully_surrounded_free():
    g = np.zeros((10, 10), dtype=np.int8)   # all free, no unknown
    assert frontier_cells(g) == set()


def test_occupied_cells_are_not_frontier():
    g = np.full((5, 5), -1, dtype=np.int8)
    g[2, 2] = 100                    # a lone wall surrounded by unknown
    assert frontier_cells(g) == set()   # no free cell anywhere


def test_cluster_separates_components():
    cells = {(0, 0), (0, 1), (1, 0),       # blob A
             (8, 8), (8, 9)}               # blob B (far away)
    clusters = _cluster(cells)
    assert len(clusters) == 2
    sizes = sorted(len(c) for c in clusters)
    assert sizes == [2, 3]


def test_cluster_single_blob_8connected():
    cells = {(0, 0), (1, 1), (2, 2)}       # diagonal chain -> one 8-connected component
    assert len(_cluster(cells)) == 1


def test_nearest_index():
    pts = [(0.0, 0.0), (10.0, 0.0), (3.0, 0.0)]
    assert _nearest((2.5, 0.0), pts) == 2
    assert _nearest((0.1, 0.1), pts) == 0
    assert _nearest((0.0, 0.0), []) is None
