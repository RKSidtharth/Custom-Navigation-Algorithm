import numpy as np
import pytest

from algorithms.grid_search import dijkstra, dstar_lite, jps, theta_star
from core.collision_detection import line_of_sight
from core.grid_map import GridMap


@pytest.mark.parametrize("density", [.04, .2, .4])
def test_jps_matches_dijkstra(density):
    rng = np.random.default_rng(71)
    for _ in range(90):
        occupancy = rng.random((12, 15)) < density
        start, goal = [tuple(p) for p in rng.integers((0, 0), occupancy.shape, (2, 2))]
        occupancy[start] = occupancy[goal] = False
        grid = GridMap(occupancy)
        actual, reference = jps.plan(grid, start, goal), dijkstra.plan(grid, start, goal)
        assert actual.success == reference.success
        if actual.success:
            weights = [dict(grid.neighbors(a))[b] for a, b in zip(actual.path, actual.path[1:])]
            assert sum(weights) == pytest.approx(reference.path_cost)
            assert actual.path_cost == pytest.approx(reference.path_cost)


@pytest.mark.parametrize("connectivity", [4, 8])
def test_incremental_replanning_matches_fresh_dijkstra(connectivity):
    rng = np.random.default_rng(52)
    grid = GridMap(np.zeros((13, 15)), connectivity=connectivity)
    start, goal = (0, 0), (12, 14)
    planner = dstar_lite.DStarLite(grid, start, goal)
    for step in range(150):
        cell = tuple(rng.integers((0, 0), grid.shape))
        if cell not in (start, goal):
            blocked = grid.free(cell)
            planner.set_obstacle(cell, blocked)
            grid.set_obstacle(cell, blocked)
        actual, reference = planner.plan(), dijkstra.plan(grid, start, goal)
        assert actual.success == reference.success
        if actual.success:
            assert actual.path_cost == pytest.approx(reference.path_cost)
            assert all(b in dict(grid.neighbors(a)) for a, b in zip(actual.path, actual.path[1:]))
            if len(actual.path) > 1 and step % 10 == 0:
                start = actual.path[1]
                planner.move_start(start)


def test_theta_star_any_angle_and_corner_clearance():
    grid = GridMap(np.zeros((8, 11)))
    actual = theta_star.plan(grid, (0, 0), (7, 10))
    assert actual.path == ((0, 0), (7, 10))
    grid.set_obstacle((0, 1), True)
    assert not line_of_sight(grid, (0, 0), (1, 1))
    assert not line_of_sight(grid, (1, 1), (0, 0))
    grid.set_obstacle((4, 5), True)
    path = theta_star.plan(grid, (0, 0), (7, 10)).path
    assert len(path) > 2
    assert all(line_of_sight(grid, a, b) for a, b in zip(path, path[1:]))
