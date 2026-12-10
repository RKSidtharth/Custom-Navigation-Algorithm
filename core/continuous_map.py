"""Continuous point-robot workspace with closed, axis-aligned obstacles."""

from dataclasses import dataclass
from math import isfinite
from numbers import Real

from core.interfaces import Point


@dataclass(frozen=True)
class Rectangle:
    xmin: float
    ymin: float
    xmax: float
    ymax: float

    def __post_init__(self):
        if (not all(map(isfinite, (self.xmin, self.ymin, self.xmax, self.ymax)))
                or self.xmin >= self.xmax or self.ymin >= self.ymax):
            raise ValueError("rectangle must have finite and positive x/y extents")

    def contains(self, point: Point) -> bool:
        x, y = point
        return self.xmin <= x <= self.xmax and self.ymin <= y <= self.ymax

    def intersects_segment(self, a: Point, b: Point) -> bool:
        """Clip the segment parameter interval against each closed slab."""
        enter, leave = 0.0, 1.0
        for origin, end, low, high in (
            (a[0], b[0], self.xmin, self.xmax),
            (a[1], b[1], self.ymin, self.ymax),
        ):
            velocity = end - origin
            if velocity == 0:
                if not low <= origin <= high:
                    return False
                continue
            first, second = sorted(((low - origin) / velocity, (high - origin) / velocity))
            enter, leave = max(enter, first), min(leave, second)
            if enter > leave:
                return False
        return True


class ContinuousMap:
    """A bounded rectangular space with axis-aligned rectangular obstacles."""

    def __init__(self, bounds: Rectangle, obstacles: tuple[Rectangle, ...] = ()):
        self.bounds = bounds
        self.obstacles = tuple(obstacles)

    def free(self, point: Point) -> bool:
        return (
            isinstance(point, tuple) and len(point) == 2
            and all(isinstance(value, Real) and isfinite(value) for value in point)
            and self.bounds.contains(point)
            and not any(obstacle.contains(point) for obstacle in self.obstacles)
        )

    def endpoint_error(self, start: Point, goal: Point) -> str | None:
        for label, point in (("start", start), ("goal", goal)):
            if not self.free(point):
                return f"{label} must be a finite free (x, y) point within bounds"
        return None

    def edge_free(self, a: Point, b: Point) -> bool:
        """Check the full segment. Workspace convexity keeps it in bounds."""
        return (
            self.bounds.contains(a) and self.bounds.contains(b)
            and not any(obstacle.intersects_segment(a, b) for obstacle in self.obstacles)
        )
