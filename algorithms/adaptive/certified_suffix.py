"""Reuse a previously optimal route suffix under monotone obstacle insertions."""
from itertools import pairwise
from time import perf_counter
from dataclasses import replace
from core.interfaces import SearchStatistics
from core.metrics import result
from algorithms.grid_search import astar, jps


class CertifiedSuffix:
    def __init__(self, grid, *, backend="jps", reuse=True):
        if backend not in ("jps","astar"):
            raise ValueError("unsupported search backend")
        if (grid.connectivity, grid.cardinal_cost, grid.diagonal_cost) != (8, 1, 2**0.5):
            raise ValueError("requires standard eight-connected movement costs")
        self.grid = grid.copy()
        self.search = jps.plan if backend == "jps" else astar.plan
        self.reuse = reuse
        self.route = ()
        self.dirty = False
        self.mode = "empty"
        self.hits = self.misses = self.invalidated = 0

    def set_obstacle(self, cell, blocked):
        if not self.grid.in_bounds(cell):
            raise ValueError("cell outside grid")
        if self.grid.free(cell) == (not blocked):
            return
        self.grid.set_obstacle(cell, blocked)
        if blocked:
            self.dirty = True
        else:
            self.invalidated += bool(self.route)
            self.route = ()

    def plan(self, start, goal):
        started = perf_counter()
        if self.route and self.route[-1] == goal and self.grid.free(start):
            try:
                index = self.route.index(start)
            except ValueError:
                index = None
            if index is not None:
                suffix = self.route[index:]
                if not self.dirty or all(
                    self.grid.step(a,(b[0]-a[0],b[1]-a[1])) == b for a,b in pairwise(suffix)
                ):
                    self.route = suffix
                    self.dirty = False
                    self.mode = "suffix"
                    self.hits += 1
                    diagonal = sum(a[0]!=b[0] and a[1]!=b[1] for a,b in pairwise(suffix))
                    cost = len(suffix)-1-diagonal + diagonal*self.grid.diagonal_cost
                    return result("certified_suffix", started, suffix, cost,
                                  statistics=SearchStatistics(nodes_expanded=0,nodes_generated=0,max_open_size=0))
        self.misses += 1
        self.mode = "search"
        answer = self.search(self.grid,start,goal)
        self.route = answer.path if self.reuse else ()
        self.dirty = False
        return replace(answer,algorithm="certified_suffix",planning_time=perf_counter()-started)
