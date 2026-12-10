import numpy as np
import pytest

from algorithms.grid_search import dijkstra, dstar_lite
from core.grid_map import GridMap


def test_dstar_repairs_both_edge_clearance_and_disconnection():
    start, goal = (0, 0), (4, 4)
    grid = GridMap(np.zeros((5, 5)))
    engine = dstar_lite.DStarLite(grid, start, goal)

    def check():
        actual = engine.plan()
        reference = dijkstra.plan(grid, engine.start, goal)
        assert actual.success == reference.success
        if actual.success:
            assert actual.path_cost == pytest.approx(reference.path_cost)
        else:
            assert actual.path_cost is None

    check()
    for cell in [(0, 1), (2, 0), (2, 1), (2, 2), (2, 3), (2, 4)]:
        engine.set_obstacle(cell, True)
        grid.set_obstacle(cell, True)
        check()
    assert not engine.plan().success
    engine.set_obstacle((2, 2), False)
    grid.set_obstacle((2, 2), False)
    check()
    reopened = engine.plan()
    assert reopened.success
    engine.move_start(reopened.path[1])
    check()
