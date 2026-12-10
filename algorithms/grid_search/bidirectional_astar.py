"""Bidirectional A* with balanced potentials and a cost lower bound."""

from math import inf
from time import perf_counter

from core.geometry import grid_heuristic
from core.grid_map import GridMap
from core.interfaces import Cell, PlanResult, SearchStatistics
from core.metrics import result
from core.path import reconstruct
from core.priority_queue import PriorityQueue


def plan(grid: GridMap, start: Cell, goal: Cell) -> PlanResult[Cell]:
    """Search both directions on the undirected grid using a consistent potential."""
    started = perf_counter()
    name = "bidirectional_astar"
    error = grid.endpoint_error(start, goal)
    if error:
        return result(name, started, error=error)
    start, goal = (int(start[0]), int(start[1])), (int(goal[0]), int(goal[1]))
    if start == goal:
        return result(name, started, [start], 0.0,
                      statistics=SearchStatistics(0, 1, 0))
    heuristic = grid_heuristic(grid)

    def potential(cell: Cell) -> float:
        return (heuristic(cell, goal) - heuristic(start, cell)) / 2

    queues = PriorityQueue(), PriorityQueue()
    queues[0].set(start, (potential(start), 0))
    queues[1].set(goal, (-potential(goal), 0))
    costs = {start: 0.0}, {goal: 0.0}
    parents = {}, {}
    meeting, best = None, inf
    expanded, generated, peak = 0, 2, 2
    while queues[0] and queues[1]:
        forward, backward = (queue.peek()[0] for queue in queues)
        if forward + backward >= best:
            break
        side = int(backward < forward)
        other = 1 - side
        sign = 1 if side == 0 else -1
        _, node = queues[side].pop()
        expanded += 1
        for neighbor, weight in grid.neighbors(node):
            candidate = costs[side][node] + weight
            if candidate >= costs[side].get(neighbor, inf):
                continue
            costs[side][neighbor] = candidate
            parents[side][neighbor] = node
            queues[side].set(neighbor, (candidate + sign * potential(neighbor), -candidate))
            generated += 1
            joined_cost = candidate + costs[other].get(neighbor, inf)
            if joined_cost < best:
                meeting, best = neighbor, joined_cost
        peak = max(peak, len(queues[0]) + len(queues[1]))
    stats = SearchStatistics(expanded, generated, peak)
    if meeting is None:
        return result(name, started, error="goal unreachable", statistics=stats)
    path = reconstruct(parents[0], meeting)
    path.extend(reversed(reconstruct(parents[1], meeting)[:-1]))
    return result(name, started, path, best, statistics=stats)
