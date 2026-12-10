from math import dist

import pytest

from algorithms.sampling_based import rrt, rrt_star
from core.continuous_map import ContinuousMap, Rectangle


@pytest.mark.parametrize("planner", [rrt, rrt_star])
@pytest.mark.parametrize(
    "obstacles,start,goal,success",
    [
        ((), (0, 0), (10, 10), True),
        ((Rectangle(4, 2, 6, 8),), (1, 5), (9, 5), True),
        ((Rectangle(4, 0, 5, 4), Rectangle(4, 6, 5, 10)), (1, 5), (9, 5), True),
        ((Rectangle(4, 0, 6, 10),), (1, 5), (9, 5), False),
        ((), (1, 1), (1, 1), True),
        ((), (-1, 1), (1, 1), False),
        ((), (1, 1), (11, 1), False),
    ],
)
def test_sampling_paths_and_every_tree_edge(planner, obstacles, start, goal, success):
    world = ContinuousMap(Rectangle(0, 0, 10, 10), obstacles)
    actual = planner.plan(world, start, goal, seed=42, max_iterations=500)
    assert actual.success == success
    for parent, node in actual.tree_edges or ():
        assert world.edge_free(parent, node)
    if success:
        assert actual.path[0] == start and actual.path[-1] == goal
        edges = list(zip(actual.path, actual.path[1:]))
        assert all(world.edge_free(a, b) for a, b in edges)
        assert actual.path_cost == pytest.approx(sum(dist(a, b) for a, b in edges))


def test_collision_checks_entire_segment_and_closed_boundary():
    world = ContinuousMap(Rectangle(0, 0, 10, 10), (Rectangle(4.1, 1, 4.2, 3),))
    assert not world.edge_free((1, 2), (8, 2))
    assert not world.edge_free((1, 3), (8, 3))
    assert world.edge_free((1, 3.1), (8, 3.1))


def test_rrt_star_rewiring_keeps_a_rooted_tree_and_improves_with_budget():
    world = ContinuousMap(Rectangle(0, 0, 10, 10), (Rectangle(4, 2, 6, 8),))
    start, goal = (1, 5), (9, 5)
    first = rrt_star.plan(world, start, goal, seed=42, max_iterations=500)
    later = rrt_star.plan(world, start, goal, seed=42, max_iterations=1000)
    assert first.success and later.success
    assert later.path_cost <= first.path_cost
    parents = {node: parent for parent, node in later.tree_edges}
    assert len(parents) + 1 == later.statistics.tree_vertices
    for node in parents:
        seen = set()
        while node != start:
            assert node not in seen
            seen.add(node)
            node = parents[node]
