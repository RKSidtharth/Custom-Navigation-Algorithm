"""Basic Theta* using a strict supercover collision test."""

from math import inf, sqrt
from itertools import pairwise
from time import perf_counter

from core.collision_detection import line_of_sight
from core.geometry import euclidean
from core.grid_map import GridMap
from core.interfaces import Cell, PlanResult, SearchStatistics
from core.metrics import result
from core.path import reconstruct
from core.priority_queue import PriorityQueue


def plan(grid: GridMap, start: Cell, goal: Cell) -> PlanResult[Cell]:
    """Find a collision-free any-angle path with Euclidean segment costs."""
    name, started = "theta_star", perf_counter()
    error = grid.endpoint_error(start, goal)
    if error:
        return result(name, started, error=error)
    start, goal = (int(start[0]), int(start[1])), (int(goal[0]), int(goal[1]))
    if (grid.cardinal_cost, grid.diagonal_cost) != (1, sqrt(2)):
        return result(name, started, error="Theta* uses Euclidean segment costs")

    frontier = PriorityQueue()
    frontier.set(start, (euclidean(start, goal), 0))
    costs, parents = {start: 0.0}, {}
    expanded, generated, peak, checks = 0, 1, 1, 0
    while frontier:
        _, node = frontier.pop()
        expanded += 1
        if node == goal:
            stats = SearchStatistics(expanded, generated, peak, line_of_sight_checks=checks)
            path = reconstruct(parents, node)
            cost = sum((euclidean(a, b) for a, b in pairwise(path)), 0.0)
            return result(name, started, path, cost, statistics=stats)
        for neighbor, weight in grid.neighbors(node):
            parent = node
            candidate = costs[node] + weight
            if node in parents:
                ancestor = parents[node]
                shortcut = costs[ancestor] + euclidean(ancestor, neighbor)
                if shortcut <= candidate:
                    checks += 1
                    if line_of_sight(grid, ancestor, neighbor):
                        parent, candidate = ancestor, shortcut
            if candidate < costs.get(neighbor, inf):
                costs[neighbor] = candidate
                parents[neighbor] = parent
                frontier.set(neighbor, (candidate + euclidean(neighbor, goal), -candidate))
                generated += 1
        peak = max(peak, len(frontier))
    stats = SearchStatistics(expanded, generated, peak, line_of_sight_checks=checks)
    return result(name, started, error="goal unreachable", statistics=stats)
