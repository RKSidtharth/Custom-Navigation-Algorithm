"""Exact route certificates for serialized uniform-grid map updates."""
from dataclasses import replace
from itertools import pairwise
from math import sqrt
from time import perf_counter

import numpy as np

from algorithms.adaptive.certified_direct import CertifiedDirect
from algorithms.grid_search import jps
from core.geometry import octile
from core.interfaces import SearchStatistics
from core.metrics import result


class RouteController(CertifiedDirect):
    """Retain one path and an optional bounded index of its edge dependencies."""

    def __init__(self, grid, *, index_limit=4096, repair=True, openings=True,
                 direct=True, fallback="jps"):
        super().__init__(grid)
        if not isinstance(index_limit, int) or index_limit < 0:
            raise ValueError("index_limit must be a nonnegative integer")
        if fallback not in ("jps", "astar"):
            raise ValueError("unknown fallback")
        self.index_limit = index_limit
        self.repair = repair
        self.openings = openings
        self.direct = direct
        self.fallback = fallback
        self.dependencies = {}
        self.changes = {}
        self.offset = 0
        self.controller_seconds = 0.0
        self.last_search_seconds = 0.0

    def _retain(self, path):
        self.route = path
        self.offset = 0
        self.dependencies.clear()
        if 3 * len(path) > self.index_limit:
            return
        for i, (a, b) in enumerate(pairwise(path)):
            self.dependencies[b] = i
            if a[0] != b[0] and a[1] != b[1]:
                self.dependencies[a[0], b[1]] = i
                self.dependencies[b[0], a[1]] = i

    def set_obstacle(self, cell, blocked):
        if not self.grid.in_bounds(cell):
            raise ValueError("cell outside grid")
        cell = tuple(map(int, cell))
        blocked = bool(blocked)
        if self.grid.free(cell) == (not blocked):
            return
        self.grid.set_obstacle(cell, blocked)
        if self.route:
            if cell in self.changes:
                del self.changes[cell]  # binary toggle restored the previous state
            elif len(self.changes) < max(1, len(self.route)):
                self.changes[cell] = blocked
            else:
                self._retain(())
                self.changes.clear()
                self.invalidated += 1

    def _legal(self, a, b):
        return self.grid.step(a, (b[0]-a[0], b[1]-a[1])) == b

    def _swap(self, path):
        # Swap two consecutive unit moves around a damaged edge. A complete
        # edge check also catches any other damage and diagonal flank changes.
        bad = next((i for i, (a, b) in enumerate(pairwise(path))
                    if not self._legal(a, b)), None)
        if bad is None:
            return path
        for i in (bad-1, bad):
            if i < 0 or i+2 >= len(path):
                continue
            a, b, c = path[i:i+3]
            mid = (a[0]+c[0]-b[0], a[1]+c[1]-b[1])
            trial = path[:i+1] + (mid,) + path[i+2:]
            if all(self._legal(u, v) for u, v in pairwise(trial)):
                return trial
        return None

    def _reuse(self, start, goal):
        if not self.route or self.route[-1] != goal:
            return None
        try:
            pos = self.route.index(start, self.offset)
        except ValueError:
            return None
        path = self.route[pos:]
        diagonals = sum(a[0]!=b[0] and a[1]!=b[1] for a,b in pairwise(path))
        cost = len(path)-1 + diagonals*(sqrt(2)-1)
        damaged = False
        for cell, blocked in self.changes.items():
            if blocked:
                damaged |= not self.dependencies or self.dependencies.get(cell,-1) >= pos
            elif not self.openings:
                return None
            elif cost > octile(start,goal)+1e-10:
                # Even an edge enabled only through a cleared diagonal flank
                # can be detoured via that flank for at most 2-sqrt(2) extra.
                bound = octile(start,cell)+octile(cell,goal)-(2-sqrt(2))
                if bound <= cost+1e-10:
                    return None
        self.mode = "suffix"
        if damaged:
            if self.repair:
                trial = self._swap(path)
            else:
                trial = path if all(self._legal(a,b) for a,b in pairwise(path)) else None
            if trial is None:
                return None
            if trial is not path:
                self._retain(trial)
                self.mode = "swap"
                return trial,cost
        self.offset = pos
        return path,cost

    def _search_grid(self, start, goal):
        from algorithms.grid_search import astar
        planner = astar if self.fallback == "astar" else jps
        return planner.plan(self.grid, start, goal)

    def plan(self, start, goal):
        started = perf_counter()
        self.last_search_seconds = 0.0
        error = self.grid.endpoint_error(start,goal)
        if error:
            self.mode = "invalid"
            self.controller_seconds = perf_counter()-started
            return result("route_controller",started,error=error)
        start,goal = tuple(map(int,start)),tuple(map(int,goal))
        reuse = self._reuse(start,goal)
        self.changes.clear()
        if reuse is not None:
            self.hits += 1
            self.controller_seconds = perf_counter()-started
            return result("route_controller",started,*reuse,
                          statistics=SearchStatistics(0,0,0))
        self.misses += 1
        r0,r1 = sorted((start[0],goal[0]))
        c0,c1 = sorted((start[1],goal[1]))
        if self.direct and not np.any(self.grid._occupancy[r0:r1+1,c0:c1+1]):
            self.mode = "direct"
            answer = self._direct_or_search(self.grid,start,goal)
        else:
            self.mode = self.fallback
            before = perf_counter()
            answer = self._search_grid(start, goal)
            self.last_search_seconds = perf_counter()-before
        self._retain(answer.path)
        elapsed = perf_counter()-started
        self.controller_seconds = elapsed-self.last_search_seconds
        return replace(answer,algorithm="route_controller",planning_time=elapsed)
