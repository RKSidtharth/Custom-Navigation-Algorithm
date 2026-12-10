"""A* graph search with reopening."""

from core.geometry import Heuristic, grid_heuristic
from core.grid_map import GridMap
from core.interfaces import Cell, PlanResult

from ._best_first import best_first


def plan(grid: GridMap, start: Cell, goal: Cell, *,
         heuristic: Heuristic | None = None) -> PlanResult[Cell]:
    """Find a grid path. Custom optimal heuristics must be admissible and zero at goal."""
    estimate = grid_heuristic(grid) if heuristic is None else heuristic
    return best_first("astar", grid, start, goal, estimate,
                      lambda node, parent: grid.neighbors(node))
