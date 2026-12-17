import numpy as np
import pytest
from core.grid_map import GridMap
from algorithms.adaptive.route_controller import RouteController


def make(**options):
    return RouteController(GridMap(np.zeros((4, 4), dtype=bool)), **options)


@pytest.mark.parametrize("limit", [0, 4096])
def test_repair_diagonal_flank(limit):
    planner = make(index_limit=limit)
    first = planner.plan((0, 0), (2, 3))
    planner.set_obstacle((2, 1), True)
    repaired = planner.plan((0, 0), (2, 3))
    assert planner.mode == "swap"
    assert repaired.path_cost == pytest.approx(first.path_cost)
    assert repaired.path == ((0, 0), (1, 1), (1, 2), (2, 3))


def test_open_flank_unlocks_shortcut():
    planner = make()
    planner.set_obstacle((0, 1), True)
    assert planner.plan((0, 0), (1, 1)).path_cost == 2
    planner.set_obstacle((0, 1), False)
    assert planner.plan((0, 0), (1, 1)).path_cost == pytest.approx(2**0.5)


def test_overflow_forgets_route():
    planner = make()
    planner.plan((0, 0), (1, 1))
    for col in range(3):
        planner.set_obstacle((3, col), True)
    assert not planner.route and not planner.changes
    assert planner.plan((0, 0), (1, 1)).success


def test_invalid_endpoint_then_toggle():
    planner = make()
    planner.plan((0, 0), (3, 3))
    planner.set_obstacle((3, 3), True)
    assert not planner.plan((0, 0), (3, 3)).success
    planner.set_obstacle((3, 3), False)
    assert not planner.changes
    assert planner.plan((1, 1), (3, 3)).success
    assert planner.mode == "suffix"


def test_multiple_blocks_disconnect_start():
    planner = make()
    planner.plan((0, 0), (3, 3))
    planner.set_obstacle((0, 1), True)
    planner.set_obstacle((1, 0), True)
    assert not planner.plan((0, 0), (3, 3)).success
