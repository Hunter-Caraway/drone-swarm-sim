"""D* Lite incremental path planner (Koenig & Likhachev, 2002) on an 8-connected grid.

Plans a shortest path from `start` to `goal` over a grid where some cells are blocked, and — unlike
plain A* — repairs the plan cheaply when the robot moves (`update_start`) or when cells change from
free to blocked / blocked to free as the map is revealed (`set_blocked`), re-using previous search
effort via the g / rhs values and the priority-queue key modifier `km`.

Costs are to-goal (the search is rooted at the goal). Entering a blocked cell costs infinity; the
goal cell is always enterable (a frontier centroid can sit next to a wall after inflation).
"""
from __future__ import annotations

import heapq
import math
from collections import defaultdict

INF = float("inf")
NBRS8 = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
         (1, 1, 1.41421356), (1, -1, 1.41421356), (-1, 1, 1.41421356), (-1, -1, 1.41421356)]


class DStarLite:
    def __init__(self, blocked, start, goal, cost=None):
        self.blocked = blocked           # 2-D numpy bool array (True = impassable)
        self.cost = cost                 # optional 2-D array: extra cost to ENTER each cell
        self.h, self.w = blocked.shape
        self.start = start
        self.goal = goal
        self.km = 0.0
        self.g = defaultdict(lambda: INF)
        self.rhs = defaultdict(lambda: INF)
        self.heap: list = []             # (key, counter, cell)
        self.best: dict = {}             # cell -> (key, counter) currently in the queue
        self._c = 0
        self.rhs[goal] = 0.0
        self._insert(goal, self._key(goal))

    # ---- priority queue with lazy deletion ----
    def _key(self, s):
        k = min(self.g[s], self.rhs[s])
        if k == INF:
            return (INF, INF)
        return (k + math.hypot(self.start[0] - s[0], self.start[1] - s[1]) + self.km, k)

    def _insert(self, s, key):
        self._c += 1
        self.best[s] = (key, self._c)
        heapq.heappush(self.heap, (key, self._c, s))

    def _remove(self, s):
        self.best.pop(s, None)

    def _top(self):
        while self.heap:
            key, c, s = self.heap[0]
            if self.best.get(s) != (key, c):
                heapq.heappop(self.heap)
                continue
            return key, s
        return None, None

    # ---- grid ----
    def _neighbors(self, s):
        r, c = s
        for dr, dc, cost in NBRS8:
            nr, nc = r + dr, c + dc
            if 0 <= nr < self.h and 0 <= nc < self.w:
                yield (nr, nc), cost

    def _edge(self, v, base):
        """Cost to enter cell v; inf if blocked (the goal is always enterable). An optional per-cell
        cost (e.g. a penalty on unknown cells) is added so the search prefers known-free routes."""
        if v != self.goal and self.blocked[v[0], v[1]]:
            return INF
        if self.cost is not None:
            return base + float(self.cost[v[0], v[1]])
        return base

    def _update_vertex(self, u):
        if u != self.goal:
            best = INF
            for s, cost in self._neighbors(u):
                c = self._edge(s, cost)
                if c < INF:
                    v = self.g[s] + c
                    if v < best:
                        best = v
            self.rhs[u] = best
        self._remove(u)
        if self.g[u] != self.rhs[u]:
            self._insert(u, self._key(u))

    def compute(self, max_expand=120000):
        n = 0
        while n < max_expand:
            topkey, u = self._top()
            if topkey is None:
                break
            kstart = self._key(self.start)
            if not (topkey < kstart or self.rhs[self.start] != self.g[self.start]):
                break
            n += 1
            knew = self._key(u)
            if topkey < knew:
                self._remove(u)
                self._insert(u, knew)
            elif self.g[u] > self.rhs[u]:
                self.g[u] = self.rhs[u]
                self._remove(u)
                for s, _ in self._neighbors(u):
                    self._update_vertex(s)
            else:
                self.g[u] = INF
                self._update_vertex(u)
                for s, _ in self._neighbors(u):
                    self._update_vertex(s)
        return n

    # ---- robot/map updates ----
    def update_start(self, new_start):
        if new_start == self.start:
            return
        self.km += math.hypot(self.start[0] - new_start[0], self.start[1] - new_start[1])
        self.start = new_start

    def set_blocked(self, new_blocked, changed, new_cost=None):
        """Apply a new blocked grid (and optional cost grid); `changed` = iterable of (r,c) whose
        blocked state or entry cost changed."""
        self.blocked = new_blocked
        if new_cost is not None:
            self.cost = new_cost
        for cell in changed:
            self._update_vertex(cell)
            for s, _ in self._neighbors(cell):
                self._update_vertex(s)

    def extract_path(self, max_len=4000):
        """Greedy descent of g from start to goal; None if no path."""
        if self.g[self.start] == INF and self.rhs[self.start] == INF:
            return None
        cur = self.start
        path = [cur]
        seen = {cur}
        while cur != self.goal and len(path) < max_len:
            best, bestv = None, INF
            for s, cost in self._neighbors(cur):
                c = self._edge(s, cost)
                if c < INF:
                    v = c + self.g[s]
                    if v < bestv:
                        bestv, best = v, s
            if best is None or best in seen or bestv == INF:
                break
            path.append(best)
            seen.add(best)
            cur = best
        return path if cur == self.goal else None
