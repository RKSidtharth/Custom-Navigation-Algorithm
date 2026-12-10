"""Greedy best-first graph search."""

from time import perf_counter

from core.geometry import Heuristic, grid_heuristic
from core.grid_map import GridMap
from core.interfaces import Cell, PlanResult, SearchStatistics
from core.metrics import result
from core.path import reconstruct
from core.priority_queue import PriorityQueue


def plan(grid: GridMap, start: Cell, goal: Cell, *,
         heuristic: Heuristic | None = None) -> PlanResult[Cell]:
    """Search in order of estimated distance to goal."""
    started = perf_counter()
    error = grid.endpoint_error(start, goal)
    if error:
        return result("greedy", started, error=error)
    start, goal = (int(start[0]), int(start[1])), (int(goal[0]), int(goal[1]))
    estimate = grid_heuristic(grid) if heuristic is None else heuristic
    queue = PriorityQueue()
    queue.set(start, (estimate(start, goal),))
    costs, parents = {start: 0.0}, {}
    expanded, peak = 0, 1
    while queue:
        _, node = queue.pop()
        expanded += 1
        if node == goal:
            return result("greedy", started, reconstruct(parents, goal), costs[goal],
                          statistics=SearchStatistics(expanded, len(costs), peak))
        for neighbor, weight in grid.neighbors(node):
            if neighbor in costs:
                continue
            costs[neighbor] = costs[node] + weight
            parents[neighbor] = node
            queue.set(neighbor, (estimate(neighbor, goal),))
        peak = max(peak, len(queue))
    return result("greedy", started, error="goal unreachable",
                  statistics=SearchStatistics(expanded, len(costs), peak))
