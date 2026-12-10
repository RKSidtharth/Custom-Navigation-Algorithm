"""Shared coordinates and planner result contract."""

from dataclasses import dataclass
from typing import Generic, TypeVar

Cell = tuple[int, int]
Point = tuple[float, float]
Coordinate = TypeVar("Coordinate", Cell, Point)


@dataclass(frozen=True)
class SearchStatistics:
    """Counts observed during one planning call."""

    nodes_expanded: int | None = None
    nodes_generated: int | None = None
    max_open_size: int | None = None
    collision_checks: int | None = None
    line_of_sight_checks: int | None = None
    tree_vertices: int | None = None


@dataclass(frozen=True)
class PlanResult(Generic[Coordinate]):
    """Path and measurements, with an explanation on failure."""

    algorithm: str
    success: bool
    path: tuple[Coordinate, ...]
    path_cost: float | None
    path_length: float | None
    planning_time: float
    statistics: SearchStatistics
    error: str | None = None
    tree_edges: tuple[tuple[Coordinate, Coordinate], ...] | None = None
