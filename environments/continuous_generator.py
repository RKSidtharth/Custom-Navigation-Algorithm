"""Seeded rectangular workspaces for point-robot planning."""

from math import isfinite
from random import Random

from core.continuous_map import ContinuousMap, Rectangle
from core.interfaces import Point

CONTINUOUS_CASES = ("empty", "random", "multiple_routes", "corridor", "blocked")


def generate(case: str, *, width: float = 12, height: float = 10,
             obstacle_count: int = 8, seed: int = 7, start: Point | None = None,
             goal: Point | None = None) -> tuple[ContinuousMap, Point, Point]:
    if case not in CONTINUOUS_CASES:
        raise ValueError(f"unknown continuous scenario {case!r}")
    if not all(isfinite(size) and size > 0 for size in (width, height)):
        raise ValueError("workspace dimensions must be finite and positive")
    if not isinstance(obstacle_count, int) or obstacle_count < 0:
        raise ValueError("obstacle_count must be a nonnegative integer")
    bounds = Rectangle(0, 0, width, height)
    start = (0.08 * width, 0.5 * height) if start is None else start
    goal = (0.92 * width, 0.5 * height) if goal is None else goal
    error = ContinuousMap(bounds).endpoint_error(start, goal)
    if error:
        raise ValueError(error)

    def obstacle(xmin, ymin, xmax, ymax):
        return Rectangle(xmin * width, ymin * height, xmax * width, ymax * height)

    obstacles = []
    if case == "random":
        rng = Random(seed)
        for _ in range(obstacle_count):
            x, y = rng.uniform(0.12, 0.72), rng.uniform(0.04, 0.7)
            block = obstacle(x, y, x + rng.uniform(.04, .18), y + rng.uniform(.04, .22))
            if not block.contains(start) and not block.contains(goal):
                obstacles.append(block)
    elif case == "multiple_routes":
        obstacles = [obstacle(.4, .2, .6, .72)]
    elif case == "corridor":
        obstacles = [obstacle(.4, 0, .57, .46), obstacle(.4, .54, .57, 1)]
    elif case == "blocked":
        obstacles = [obstacle(.45, 0, .55, 1)]
    world = ContinuousMap(bounds, obstacles)
    error = world.endpoint_error(start, goal)
    if error:
        raise ValueError(error)
    return world, start, goal
