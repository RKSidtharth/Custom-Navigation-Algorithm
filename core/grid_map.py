"""Binary occupancy grids with strict diagonal clearance."""

from collections.abc import Iterator
from math import isfinite, sqrt
from numbers import Integral

import numpy as np

from core.interfaces import Cell

CARDINAL = ((-1, 0), (0, -1), (0, 1), (1, 0))
DIAGONAL = ((-1, -1), (-1, 1), (1, -1), (1, 1))


class GridMap:
    """Store occupancy in (row, column) order and validate legal edges."""

    def __init__(self, occupancy, *, connectivity: int = 8,
                 cardinal_cost: float = 1.0, diagonal_cost: float = sqrt(2)):
        array = np.asarray(occupancy)
        if array.ndim != 2 or not array.size or not np.isin(array, (0, 1)).all():
            raise ValueError("occupancy must be a nonempty two-dimensional binary array")
        if connectivity not in (4, 8):
            raise ValueError("connectivity must be 4 or 8")
        if any(not isfinite(cost) or cost <= 0 for cost in (cardinal_cost, diagonal_cost)):
            raise ValueError("movement costs must be finite and positive")
        self._occupancy = array.astype(bool, copy=True)
        self.shape = self._occupancy.shape
        self.connectivity = connectivity
        self.cardinal_cost = cardinal_cost
        self.diagonal_cost = diagonal_cost
        self.directions = CARDINAL + DIAGONAL if connectivity == 8 else CARDINAL

    def in_bounds(self, cell: Cell) -> bool:
        """Check coordinate shape, type and bounds."""
        return (
            isinstance(cell, tuple) and len(cell) == 2
            and all(isinstance(value, Integral) and not isinstance(value, bool) for value in cell)
            and 0 <= cell[0] < self.shape[0] and 0 <= cell[1] < self.shape[1]
        )

    def free(self, cell: Cell) -> bool:
        return self.in_bounds(cell) and not self._occupancy[int(cell[0]), int(cell[1])]

    def endpoint_error(self, start: Cell, goal: Cell) -> str | None:
        for label, cell in (("start", start), ("goal", goal)):
            if not self.free(cell):
                return f"{label} must be an in-bounds free cell"
        return None

    def set_obstacle(self, cell: Cell, blocked: bool) -> None:
        if not self.in_bounds(cell):
            raise ValueError("obstacle cell out of bounds")
        self._occupancy[int(cell[0]), int(cell[1])] = blocked

    def copy(self) -> "GridMap":
        return GridMap(self._occupancy, connectivity=self.connectivity,
                       cardinal_cost=self.cardinal_cost, diagonal_cost=self.diagonal_cost)

    def step(self, source: Cell, direction: Cell) -> Cell | None:
        """Return the legal destination of a step from a free source."""
        row, col = map(int, source)
        dr, dc = direction
        target = row + dr, col + dc
        if not self.free(target):
            return None
        if dr and dc and not (self.free((row + dr, col)) and self.free((row, col + dc))):
            return None
        return target

    def neighbors(self, cell: Cell) -> Iterator[tuple[Cell, float]]:
        if not self.free(cell):
            return
        for dr, dc in self.directions:
            target = self.step(cell, (dr, dc))
            if target is not None:
                cost = self.diagonal_cost if dr and dc else self.cardinal_cost
                yield target, cost
