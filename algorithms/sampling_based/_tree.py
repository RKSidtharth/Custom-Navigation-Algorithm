"""Tree data shared by the two continuous sampling planners."""

from dataclasses import dataclass, field
from math import dist, isfinite
from random import Random

from core.continuous_map import ContinuousMap
from core.interfaces import Point, SearchStatistics
from core.metrics import result
from core.path import reconstruct


@dataclass
class SamplingTree:
    world: ContinuousMap
    root: Point
    parents: dict[Point, Point] = field(default_factory=dict, init=False)
    costs: dict[Point, float] = field(init=False)
    checks: int = field(default=0, init=False)

    def __post_init__(self):
        self.costs = {self.root: 0.0}

    def edge_free(self, a: Point, b: Point) -> bool:
        self.checks += 1
        return self.world.edge_free(a, b)

    def attach(self, point: Point, parent: Point) -> None:
        self.parents[point] = parent
        self.costs[point] = self.costs[parent] + dist(parent, point)

    def finish(self, name, started, goal, connector=None):
        path, cost = [], None
        if connector is not None:
            path = reconstruct(self.parents, connector)
            if connector != goal:
                path.append(goal)
            cost = sum((dist(a, b) for a, b in zip(path, path[1:])), 0.0)
        stats = SearchStatistics(collision_checks=self.checks, tree_vertices=len(self.costs))
        return result(name, started, path, cost, statistics=stats,
                      error=None if path else "goal not found within iteration budget",
                      tree_edges=tuple((parent, child) for child, parent in self.parents.items()))


def validate_options(step_size: float, max_iterations: int, goal_bias: float) -> None:
    if not isfinite(step_size) or step_size <= 0:
        raise ValueError("step_size must be finite and positive")
    if (not isinstance(max_iterations, int) or isinstance(max_iterations, bool)
            or max_iterations < 1):
        raise ValueError("max_iterations must be a positive integer")
    if not 0 <= goal_bias < 1:
        raise ValueError("goal_bias must be in [0, 1)")


def sample(world: ContinuousMap, goal: Point, goal_bias: float, rng: Random) -> Point:
    bounds = world.bounds
    if rng.random() < goal_bias:
        return goal
    return rng.uniform(bounds.xmin, bounds.xmax), rng.uniform(bounds.ymin, bounds.ymax)


def nearest_vertex(costs: dict[Point, float], target: Point) -> Point:
    """Return the first nearest vertex in insertion order."""
    return min(costs, key=lambda point: dist(point, target))


def steer(a: Point, b: Point, step_size: float) -> Point:
    distance = dist(a, b)
    if distance <= step_size:
        return b
    ratio = step_size / distance
    return a[0] + ratio * (b[0] - a[0]), a[1] + ratio * (b[1] - a[1])
