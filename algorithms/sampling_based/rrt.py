"""Rapidly-exploring random tree in continuous two-dimensional space."""

from math import dist
from random import Random
from time import perf_counter

from core.continuous_map import ContinuousMap
from core.interfaces import PlanResult, Point
from core.metrics import result

from ._tree import SamplingTree, nearest_vertex, sample, steer, validate_options


def plan(world: ContinuousMap, start: Point, goal: Point, *, step_size: float = 1.0,
         max_iterations: int = 2000, goal_bias: float = 0.08,
         seed: int | None = None) -> PlanResult[Point]:
    """Return the first feasible goal connection within the iteration budget."""
    name, started = "rrt", perf_counter()
    validate_options(step_size, max_iterations, goal_bias)
    error = world.endpoint_error(start, goal)
    if error:
        return result(name, started, error=error)
    tree = SamplingTree(world, start)
    if start == goal:
        return tree.finish(name, started, goal, start)
    rng = Random(seed)
    for _ in range(max_iterations):
        target = sample(world, goal, goal_bias, rng)
        nearest = nearest_vertex(tree.costs, target)
        point = steer(nearest, target, step_size)
        if point in tree.costs or not tree.edge_free(nearest, point):
            continue
        tree.attach(point, nearest)
        if point == goal or (dist(point, goal) <= step_size and tree.edge_free(point, goal)):
            if point != goal:
                tree.attach(goal, point)
            return tree.finish(name, started, goal, goal)
    return tree.finish(name, started, goal)
