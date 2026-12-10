import numpy as np
import pytest

from algorithms.grid_search import astar, bidirectional_astar, dijkstra, greedy
from core.grid_map import GridMap


@pytest.mark.parametrize("connectivity,cardinal,diagonal",
                         [(4, 1, 2), (8, 1, 2**0.5), (8, 1, .5), (8, 1, 3)])
def test_baseline_planners_match_reference(connectivity, cardinal, diagonal):
    rng = np.random.default_rng(15)
    for _ in range(30):
        occupancy = rng.random((9, 12)) < .23
        start, goal = (0, 0), (8, 11)
        occupancy[start] = occupancy[goal] = False
        grid = GridMap(occupancy, connectivity=connectivity, cardinal_cost=cardinal,
                       diagonal_cost=diagonal)
        reference = dijkstra.plan(grid, start, goal)
        for planner in (astar, bidirectional_astar, greedy):
            actual = planner.plan(grid, start, goal)
            assert actual.success == reference.success
            if actual.success:
                weights = [dict(grid.neighbors(a))[b] for a, b in zip(actual.path, actual.path[1:])]
                assert actual.path_cost == pytest.approx(sum(weights))
                if planner is not greedy:
                    assert actual.path_cost == pytest.approx(reference.path_cost)
