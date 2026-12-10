from itertools import product
import numpy as np
import pytest
from algorithms.adaptive.adaptive_planner import AdaptivePlanner
from algorithms.grid_search import dijkstra, jps
from core.grid_map import GridMap


def test_exhaustive_binary_maps():
    cells = list(product(range(2), range(3)))
    for mask in range(64):
        grid = GridMap(np.array([(mask >> i) & 1 for i in range(6)]).reshape(2, 3))
        engine = AdaptivePlanner(grid, min_length=0)
        for start, goal in product(cells, repeat=2):
            got = engine.plan(start, goal)
            ref = dijkstra.plan(grid, start, goal)
            assert got.success == ref.success
            if got.success:
                assert got.path_cost == pytest.approx(ref.path_cost)


def test_edits_and_goal_changes():
    rng = np.random.default_rng(19)
    grid = GridMap(np.zeros((16, 19)))
    engine = AdaptivePlanner(grid, min_length=0, capacity=127)
    for _ in range(120):
        start, goal, edit = [tuple(p) for p in rng.integers((0, 0), grid.shape, (3, 2))]
        blocked = grid.free(edit)
        grid.set_obstacle(edit, blocked)
        engine.set_obstacle(edit, blocked)
        assert engine.plan(start, goal).path == jps.plan(grid, start, goal).path
