from itertools import pairwise
from math import dist

import numpy as np
import pytest

from benchmarks.benchmark_runner import GRID_PLANNERS, run
from core.collision_detection import line_of_sight
from core.grid_map import GridMap
from environments import continuous_generator, grid_generator


@pytest.mark.parametrize("name", GRID_PLANNERS)
@pytest.mark.parametrize("scenario", ["empty", "random", "maze", "corridor", "multiple_routes",
                                      "dead_end"])
def test_successful_grid_scenarios(name, scenario):
    grid, start, goal = grid_generator.generate(scenario, seed=0, width=16, height=13)
    actual = GRID_PLANNERS[name](grid, start, goal)
    assert actual.success
    assert actual.path[0] == start and actual.path[-1] == goal
    assert all(line_of_sight(grid, a, b) for a, b in pairwise(actual.path))
    if name == "theta_star":
        assert actual.path_cost == pytest.approx(sum(dist(a, b) for a, b in pairwise(actual.path)))
    else:
        weights = [dict(grid.neighbors(a))[b] for a, b in pairwise(actual.path)]
        assert actual.path_cost == pytest.approx(sum(weights))


@pytest.mark.parametrize("name", GRID_PLANNERS)
def test_grid_edges_invalid_and_unreachable(name):
    planner = GRID_PLANNERS[name]
    grid = GridMap([[0, 1], [1, 0]])
    same = planner(grid, (0, 0), (0, 0))
    assert same.success and same.path_cost == 0 and same.path == ((0, 0),)
    assert not planner(grid, (0, 0), (1, 1)).success
    assert "start" in planner(grid, (-1, 0), (1, 1)).error
    assert "goal" in planner(grid, (0, 0), (0, 1)).error
    assert "goal" in planner(grid, (0, 0), (np.uint64(2**64 - 1), 0)).error
    assert not planner(*grid_generator.generate("random", seed=7, width=16, height=13)).success
    open_grid = GridMap([[0, 0, 0], [0, 0, 0]])
    start, goal = (np.uint64(1), np.uint64(2)), (np.uint64(0), np.uint64(0))
    assert planner(open_grid, start, goal).success


def test_world_generators_and_benchmark_rows():
    g1, *_ = grid_generator.generate("dense", seed=44)
    g2, *_ = grid_generator.generate("dense", seed=44)
    assert all(g1.free(cell) == g2.free(cell) for cell in np.ndindex(g1.shape))
    w1, *_ = continuous_generator.generate("random", seed=44)
    w2, *_ = continuous_generator.generate("random", seed=44)
    assert w1.obstacles == w2.obstacles
    rows = list(run(grid_cases=("empty",), continuous_cases=("empty",)))
    assert {row["algorithm"] for row in rows} == {*GRID_PLANNERS, "rrt", "rrt_star"}
    assert all(row["planning_time"] >= 0 and row["success"] for row in rows)
