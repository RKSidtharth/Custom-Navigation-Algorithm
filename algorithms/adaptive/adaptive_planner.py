"""Bounded, length-admitted cardinal scan reuse for sequential occupancy edits."""

from algorithms.grid_search.jps import _forced, _search
from core.grid_map import GridMap
from core.interfaces import Cell, PlanResult


class AdaptivePlanner:
    def __init__(self, grid: GridMap, *, min_length=8, capacity=8192, full_flush=False):
        if min_length < 0 or capacity < 0:
            raise ValueError("threshold and capacity must be nonnegative")
        self._grid = grid.copy()
        self.min_length = min_length
        self.capacity = capacity
        self.full_flush = full_flush
        self._cache = {}
        self.hits = self.misses = self.invalidated = 0

    def set_obstacle(self, cell: Cell, blocked: bool):
        if not self._grid.in_bounds(cell):
            raise ValueError("cell outside grid")
        if self._grid.free(cell) == (not blocked):
            return
        self._grid.set_obstacle(cell, blocked)
        for key in list(self._cache):
            origin, direction = key
            axis = 1 if direction[0] else 0
            if self.full_flush or abs(origin[axis] - int(cell[axis])) <= 1:
                del self._cache[key]
                self.invalidated += 1

    def _scan(self, origin, direction, goal):
        key = origin, direction
        entry = self._cache.get(key)
        dr, dc = direction
        if entry is None:
            self.misses += 1
            cell = origin
            length, forced = 0, False
            while (cell := self._grid.step(cell, direction)) is not None:
                length += 1
                if next(_forced(self._grid, cell, direction), None) is not None:
                    forced = True
                    break
            entry = length, forced
            if self.capacity and length >= self.min_length:
                if len(self._cache) >= self.capacity:
                    del self._cache[next(iter(self._cache))]
                self._cache[key] = entry
        else:
            self.hits += 1
        length, forced = entry
        t = (int(goal[0]) - origin[0]) * dr + (int(goal[1]) - origin[1]) * dc
        if 1 <= t <= length and (origin[0] + t*dr, origin[1] + t*dc) == goal:
            return goal
        if forced:
            return origin[0] + length*dr, origin[1] + length*dc
        return None

    def plan(self, start: Cell, goal: Cell) -> PlanResult:
        return _search(self._grid, start, goal, "adaptive", self._scan)


def plan(grid, start, goal):
    return AdaptivePlanner(grid).plan(start, goal)
