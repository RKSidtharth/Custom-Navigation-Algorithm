"""Phase 2. Route certificates and lazily indexed JPS scan lines."""
from bisect import bisect_right
from time import perf_counter
import numpy as np

from algorithms.adaptive.route_controller import RouteController
from algorithms.grid_search.jps import _search
from core.geometry import octile
from core.interfaces import SearchStatistics
from core.metrics import result


class HybridPlanner(RouteController):
    def __init__(self, grid, *, capacity=512, feedback=True, **options):
        super().__init__(grid, **options)
        if capacity < 0:
            raise ValueError("negative capacity")
        self.capacity = capacity
        self.lines = {}
        self.feedback = feedback
        self.cooldown = 0
        self.probes = self.failed_probes = self.line_hits = 0

    def set_obstacle(self, cell, blocked):
        if not self.grid.in_bounds(cell):
            raise ValueError("cell outside grid")
        if self.grid.free(cell) == (not blocked):
            return
        super().set_obstacle(cell, blocked)
        # A cardinal scan reads its line and the two parallel neighbors.
        for axis, index in enumerate(cell):
            for line in range(int(index)-1, int(index)+2):
                for sign in (-1, 1):
                    self.lines.pop((axis, line, sign), None)

    def _scan(self, origin, direction, goal):
        axis = int(bool(direction[0]))
        line, sign = origin[axis], direction[1-axis]
        key = axis, line, sign
        data = self.lines.get(key)
        grid = self.grid._occupancy
        view = grid if axis == 0 else grid.T
        length = view.shape[1]
        if data is None:
            blocked = view[line, ::sign]
            events = blocked.copy()
            for side in (line-1, line+1):
                if 0 <= side < view.shape[0]:
                    flank = view[side, ::sign]
                    events[1:] |= flank[:-1] & ~flank[1:]
            data = np.flatnonzero(events).tolist()
            if self.capacity:
                if len(self.lines) >= self.capacity:
                    self.lines.pop(next(iter(self.lines)))
                self.lines[key] = data
        else:
            self.line_hits += 1
        pos = origin[1-axis] if sign > 0 else length-1-origin[1-axis]
        i = bisect_right(data, pos)
        end = data[i] if i < len(data) else length
        distance = (goal[1-axis]-origin[1-axis])*sign
        if goal[axis] == line and 0 < distance <= end-pos:
            return goal
        if end == length:
            return None
        target = tuple(x + d*(end-pos) for x,d in zip(origin,direction))
        return None if grid[target] else target

    def _search_grid(self, start, goal):
        if self.fallback == "astar":
            return super()._search_grid(start, goal)
        # Speculate on a diagonal-first route even with clutter in the box.
        # Back off after a failed probe in proportion to measured search cost.
        if self.feedback and self.direct and self.cooldown == 0:
            before = perf_counter()
            self.probes += 1
            path = [start]
            while path[-1] != goal:
                step = tuple((y > x)-(y < x) for x,y in zip(path[-1],goal))
                nxt = self.grid.step(path[-1], step)
                if nxt is None:
                    break
                path.append(nxt)
            if path[-1] == goal:
                self.mode = "probe"
                return result("probe", before, path, octile(start,goal),
                              statistics=SearchStatistics(0,0,0))
            self.failed_probes += 1
            elapsed = perf_counter()-before
            before = perf_counter()
            answer = _search(self.grid, start, goal, "indexed", self._scan)
            self.cooldown = min(16, 1+int(10*elapsed/max(perf_counter()-before, 1e-9)))
            return answer
        self.cooldown = max(0, self.cooldown-1)
        return _search(self.grid, start, goal, "indexed", self._scan)
