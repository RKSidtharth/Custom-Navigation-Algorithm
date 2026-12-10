"""D* Lite with moving start and incremental obstacle updates."""

from math import inf, isclose
from time import perf_counter

from core.geometry import grid_heuristic
from core.grid_map import GridMap
from core.interfaces import Cell, PlanResult, SearchStatistics
from core.metrics import result
from core.priority_queue import PriorityQueue


class DStarLite:
    """Plan repeatedly toward a fixed goal on a privately owned grid."""

    def __init__(self, grid: GridMap, start: Cell, goal: Cell):
        error = grid.endpoint_error(start, goal)
        if error:
            raise ValueError(error)
        self._grid = grid.copy()
        self.start, self.goal = (int(start[0]), int(start[1])), (int(goal[0]), int(goal[1]))
        self._heuristic = grid_heuristic(self._grid)
        self._g: dict[Cell, float] = {}
        self._rhs = {self.goal: 0.0}
        self._offset = 0.0
        self._open = PriorityQueue()
        self._open.set(self.goal, self._key(self.goal))

    def _key(self, cell: Cell) -> tuple[float, float]:
        value = min(self._g.get(cell, inf), self._rhs.get(cell, inf))
        return value + self._heuristic(self.start, cell) + self._offset, value

    def _update_vertex(self, cell: Cell) -> None:
        if cell != self.goal:
            self._rhs[cell] = min(
                (weight + self._g.get(neighbor, inf)
                 for neighbor, weight in self._grid.neighbors(cell)),
                default=inf,
            )
        self._open.discard(cell)
        if self._g.get(cell, inf) != self._rhs.get(cell, inf):
            self._open.set(cell, self._key(cell))

    def move_start(self, start: Cell) -> None:
        """Move the query start and preserve prior search work."""
        if not self._grid.free(start):
            raise ValueError("start must be an in-bounds free cell")
        start = int(start[0]), int(start[1])
        self._offset += self._heuristic(self.start, start)
        self.start = start

    def set_obstacle(self, cell: Cell, blocked: bool) -> None:
        """Repair vertices whose outgoing or diagonal-clearance edges change."""
        if cell in (self.start, self.goal):
            raise ValueError("cannot update the current start or goal cell")
        if not self._grid.in_bounds(cell):
            raise ValueError("obstacle cell out of bounds")
        if self._grid.free(cell) == (not blocked):
            return
        self._grid.set_obstacle(cell, blocked)
        row, col = map(int, cell)
        for r in range(max(0, row - 1), min(self._grid.shape[0], row + 2)):
            for c in range(max(0, col - 1), min(self._grid.shape[1], col + 2)):
                self._update_vertex((r, c))

    def _compute_shortest_path(self) -> SearchStatistics:
        expanded, peak = 0, len(self._open)
        while self._open:
            first = self._open.peek()[0]
            start_first = self._key(self.start)[0]
            consistent = self._rhs.get(self.start, inf) == self._g.get(self.start, inf)
            # Repair equal first keys too, so rounding cannot hide a tied predecessor.
            if consistent and first > start_first and not isclose(first, start_first, rel_tol=1e-12):
                break
            old_key, cell = self._open.pop()
            new_key = self._key(cell)
            if old_key < new_key:
                self._open.set(cell, new_key)
            else:
                expanded += 1
                rhs = self._rhs.get(cell, inf)
                if self._g.get(cell, inf) > rhs:
                    self._g[cell] = rhs
                else:
                    self._g.pop(cell, None)
                    self._update_vertex(cell)
                for neighbor, _ in self._grid.neighbors(cell):
                    self._update_vertex(neighbor)
            peak = max(peak, len(self._open))
        return SearchStatistics(nodes_expanded=expanded, max_open_size=peak)

    def _plan(self, started: float) -> PlanResult[Cell]:
        stats = self._compute_shortest_path()
        if self._g.get(self.start, inf) == inf:
            return result("dstar_lite", started, error="goal unreachable", statistics=stats)
        path = [self.start]
        cost = 0.0
        while path[-1] != self.goal:
            neighbor, weight = min(
                self._grid.neighbors(path[-1]),
                key=lambda edge: edge[1] + self._g.get(edge[0], inf),
            )
            path.append(neighbor)
            cost += weight
        return result("dstar_lite", started, path, cost, statistics=stats)

    def plan(self) -> PlanResult[Cell]:
        """Repair shortest-path values and return a path from the current start."""
        return self._plan(perf_counter())


def plan(grid: GridMap, start: Cell, goal: Cell) -> PlanResult[Cell]:
    """Construct a D* Lite planner and run its first query."""
    started = perf_counter()
    try:
        planner = DStarLite(grid, start, goal)
    except ValueError as error:
        return result("dstar_lite", started, error=str(error))
    return planner._plan(started)
