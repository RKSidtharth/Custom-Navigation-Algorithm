"""Dijkstra's uniform-cost graph search."""

from core.grid_map import GridMap
from core.interfaces import Cell, PlanResult

from ._best_first import best_first


def plan(grid: GridMap, start: Cell, goal: Cell) -> PlanResult[Cell]:
    """Find a minimum-cost grid path with zero heuristic."""
    return best_first("dijkstra", grid, start, goal, lambda a, b: 0,
                      lambda node, parent: grid.neighbors(node))
