"""Grid distance functions and movement-aware heuristic selection."""

from collections.abc import Callable
from math import hypot, sqrt

from core.grid_map import GridMap
from core.interfaces import Cell

Heuristic = Callable[[Cell, Cell], float]


def manhattan(a: Cell, b: Cell) -> float:
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def euclidean(a: Cell, b: Cell) -> float:
    return hypot(a[0] - b[0], a[1] - b[1])


def chebyshev(a: Cell, b: Cell) -> float:
    return max(abs(a[0] - b[0]), abs(a[1] - b[1]))


def octile(a: Cell, b: Cell) -> float:
    diagonal = min(abs(a[0] - b[0]), abs(a[1] - b[1]))
    return manhattan(a, b) + (sqrt(2) - 2) * diagonal


def grid_heuristic(grid: GridMap) -> Heuristic:
    """Return a consistent lower bound for all supported positive costs."""
    cardinal, diagonal = grid.cardinal_cost, grid.diagonal_cost
    if grid.connectivity == 4 or diagonal >= 2 * cardinal:
        return lambda a, b: cardinal * manhattan(a, b)
    if diagonal < cardinal:
        return lambda a, b: diagonal * chebyshev(a, b)
    return lambda a, b: (
        cardinal * chebyshev(a, b)
        + (diagonal - cardinal) * (manhattan(a, b) - chebyshev(a, b))
    )
