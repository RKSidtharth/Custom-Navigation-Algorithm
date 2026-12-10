"""Online jump-point search with strict no-corner-cutting pruning."""

from itertools import pairwise
from math import sqrt
from time import perf_counter

from core.geometry import octile
from core.grid_map import GridMap
from core.interfaces import Cell, PlanResult
from core.metrics import result

from ._best_first import best_first


def _direction(a: Cell, b: Cell) -> Cell:
    return (int(b[0] > a[0]) - int(b[0] < a[0]),
            int(b[1] > a[1]) - int(b[1] < a[1]))


def _forced(grid: GridMap, cell: Cell, direction: Cell):
    row, col = cell
    dr, dc = direction
    for sr, sc in ((-dc, dr), (dc, -dr)):
        if grid.free((row + sr, col + sc)) and not grid.free((row - dr + sr, col - dc + sc)):
            yield sr, sc
            yield dr + sr, dc + sc


def plan(grid: GridMap, start: Cell, goal: Cell) -> PlanResult[Cell]:
    """Find an optimal grid path for the standard eight-connected movement costs."""
    return _search(grid, start, goal, "jps")


def _search(grid, start, goal, name, cardinal_scan=None):
    started = perf_counter()
    if (grid.connectivity, grid.cardinal_cost, grid.diagonal_cost) != (8, 1, sqrt(2)):
        return result(name, started, error="JPS requires 8-connected costs 1 and sqrt(2)")

    def jump(node, direction):
        dr, dc = direction
        if cardinal_scan is not None and not (dr and dc):
            return cardinal_scan(node, direction, goal)
        while (node := grid.step(node, direction)) is not None:
            if node == goal:
                return node
            if dr and dc:
                if jump(node, (dr, 0)) is not None or jump(node, (0, dc)) is not None:
                    return node
            elif next(_forced(grid, node, direction), None) is not None:
                return node
        return None

    def successors(node, parent):
        if parent is None:
            directions = grid.directions
        else:
            dr, dc = _direction(parent, node)
            if dr and dc:
                directions = ((dr, dc), (dr, 0), (0, dc))
            else:
                directions = ((dr, dc), *tuple(_forced(grid, node, (dr, dc))))
        for direction in directions:
            target = jump(node, direction)
            if target is not None:
                yield target, octile(node, target)

    compressed = best_first(name, grid, start, goal, octile, successors)
    path = []
    if compressed.success:
        path.append(compressed.path[0])
        for a, b in pairwise(compressed.path):
            dr, dc = _direction(a, b)
            steps = max(abs(a[0] - b[0]), abs(a[1] - b[1]))
            path.extend((a[0] + dr * i, a[1] + dc * i) for i in range(1, steps + 1))
    return result(name, started, path, compressed.path_cost,
                  statistics=compressed.statistics, error=compressed.error)
