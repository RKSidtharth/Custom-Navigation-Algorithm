"""RRT* with radius-based neighbors and descendant cost propagation."""

from math import dist, isfinite, log, pi, sqrt
from random import Random
from time import perf_counter

from core.continuous_map import ContinuousMap
from core.interfaces import PlanResult, Point
from core.metrics import result

from ._tree import SamplingTree, nearest_vertex, sample, steer, validate_options


def _rewire(tree, children, point, parent):
    old_parent = tree.parents[point]
    children[old_parent].remove(point)
    tree.attach(point, parent)
    children[parent].add(point)
    pending = [point]
    while pending:
        node = pending.pop()
        for child in children[node]:
            tree.costs[child] = tree.costs[node] + dist(node, child)
            pending.append(child)


def nearby_vertices(costs, point, radius):
    """Return the insertion-ordered linear radius query."""
    distances = [(node, dist(node, point)) for node in costs]
    return [(node, distance) for node, distance in distances if distance <= radius]


def plan(world: ContinuousMap, start: Point, goal: Point, *, step_size: float = 1.0,
         max_iterations: int = 2000, goal_bias: float = 0.08,
         seed: int | None = None, radius_factor: float | None = None) -> PlanResult[Point]:
    """Improve a tree for the full budget and return its cheapest goal connection."""
    name, started = "rrt_star", perf_counter()
    validate_options(step_size, max_iterations, goal_bias)
    if radius_factor is None:
        bounds = world.bounds
        area = (bounds.xmax - bounds.xmin) * (bounds.ymax - bounds.ymin)
        radius_factor = 3.0 * sqrt(area / (pi * (1 - goal_bias)))
    if not isfinite(radius_factor) or radius_factor <= 0:
        raise ValueError("radius_factor must be finite and positive")
    error = world.endpoint_error(start, goal)
    if error:
        return result(name, started, error=error)
    tree = SamplingTree(world, start)
    if start == goal:
        return tree.finish(name, started, goal, start)
    children = {start: set()}
    goal_candidates = []
    rng = Random(seed)

    for _ in range(max_iterations):
        target = sample(world, goal, goal_bias, rng)
        nearest = nearest_vertex(tree.costs, target)
        point = steer(nearest, target, step_size)
        if point in tree.costs or not tree.edge_free(nearest, point):
            continue
        count = len(tree.costs) + 1
        radius = min(step_size, radius_factor * sqrt(log(count) / count))
        neighbors = nearby_vertices(tree.costs, point, radius)
        parent, cheapest = nearest, tree.costs[nearest] + dist(nearest, point)
        for node, distance in neighbors:
            proposed = tree.costs[node] + distance
            if proposed < cheapest and tree.edge_free(node, point):
                parent, cheapest = node, proposed

        tree.attach(point, parent)
        children[parent].add(point)
        children[point] = set()
        for node, distance in neighbors:
            if tree.costs[point] + distance < tree.costs[node] and tree.edge_free(point, node):
                _rewire(tree, children, node, point)

        if point == goal or (dist(point, goal) <= step_size and tree.edge_free(point, goal)):
            goal_candidates.append(point)

    connector = min(goal_candidates, key=lambda point: tree.costs[point] + dist(point, goal),
                    default=None)
    return tree.finish(name, started, goal, connector)
