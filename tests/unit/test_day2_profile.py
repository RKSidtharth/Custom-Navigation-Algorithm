from math import isclose

from benchmarks.benchmark_runner import GRID_PLANNERS
from benchmarks.day2 import grid_case, measure, remaining_costs


def test_jps_profile_preserves_result_and_counts_grid_probes():
    grid, start, goal = grid_case("empty", 16, 0)
    plain = GRID_PLANNERS["jps"](grid, start, goal)
    run, metrics, pops = measure(lambda: GRID_PLANNERS["jps"](grid, start, goal), True, True)
    assert run.path == plain.path
    assert metrics["expanded"] == metrics["queue_pop_calls"] == len(pops) == 2
    assert metrics["grid_step_calls"] > 50
    assert metrics["stale_pops"] == 0
    assert metrics["traced_peak_bytes"] >= metrics["traced_current_bytes"]


def test_offline_reference_and_u_trap_agree_with_dijkstra():
    grid, start, goal = grid_case("u_shape", 40, 0)
    expected = remaining_costs(grid, goal)[start]
    assert isclose(expected, GRID_PLANNERS["dijkstra"](grid, start, goal).path_cost)
    assert isclose(expected, GRID_PLANNERS["astar"](grid, start, goal).path_cost)
