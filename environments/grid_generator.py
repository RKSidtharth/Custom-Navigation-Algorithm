"""Seeded grid scenarios for repeatable planner comparisons."""

import numpy as np

from core.grid_map import GridMap
from core.interfaces import Cell

from .maze_generator import carve_maze
from .obstacle_generator import add_obstacles

GRID_CASES = ("empty", "random", "dense", "maze", "corridor", "multiple_routes", "dead_end")


def generate(case: str, *, width: int = 31, height: int = 23,
             density: float | None = None, seed: int = 7,
             start: Cell | None = None, goal: Cell | None = None,
             connectivity: int = 8) -> tuple[GridMap, Cell, Cell]:
    """Build one grid scenario with free, validated endpoints."""
    if case not in GRID_CASES:
        raise ValueError(f"unknown grid scenario {case!r}")
    if any(not isinstance(size, int) or isinstance(size, bool) or size < 5
           for size in (width, height)):
        raise ValueError("width and height must be integers >= 5")
    if density is not None and not 0 <= density <= 1:
        raise ValueError("obstacle density must be in [0, 1]")
    rng = np.random.default_rng(seed)
    cells = np.zeros((height, width), dtype=bool)
    first, last = (0, 0), (height - 1, width - 1)

    if case in ("random", "dense"):
        probability = density if density is not None else (0.22 if case == "random" else 0.42)
        cells = add_obstacles(cells.shape, probability, rng)
    elif case == "maze":
        cells = carve_maze(cells.shape, rng)
        first = (1, 1)
        last = (height - 2 - (height - 1) % 2, width - 2 - (width - 1) % 2)
    elif case in ("corridor", "dead_end"):
        middle = width // 2
        cells[:] = True
        cells[1, 1:middle + 1] = False
        cells[1:height - 1, middle] = False
        cells[height - 2, middle:width - 1] = False
        first, last = (1, 1), (height - 2, width - 2)
        if case == "dead_end":
            cells[1, middle + 1:width - 1] = False
    elif case == "multiple_routes":
        cells[1:-1, width // 2] = True
        first, last = (height // 2, 0), (height // 2, width - 1)

    grid = GridMap(cells, connectivity=connectivity)
    start = first if start is None else start
    goal = last if goal is None else goal
    for cell in (start, goal):
        grid.set_obstacle(cell, False)
    return grid, start, goal
