"""Run paired workloads. Invoke as python -m benchmarks.adaptive_trials."""
import csv
from itertools import pairwise
from math import isclose, hypot
from pathlib import Path
from time import perf_counter_ns
from algorithms.grid_search import astar, jps
from algorithms.adaptive.adaptive_planner import AdaptivePlanner
from environments.grid_generator import GRID_CASES, generate


def trial(case, seed):
    grid, start, goal = generate(case, seed=seed)
    engines = {name: AdaptivePlanner(grid, **params) for name, params in (
        ("adaptive", {}), ("flush", {"full_flush": True}),
        ("all_lengths", {"min_length": 0}), ("no_cache", {"capacity": 0}))}
    free = [(r,c) for r in range(23) for c in range(31) if grid.free((r,c))]
    edit = free[len(free)//2]
    for step in range(6):
        dest = free[len(free)//3] if step in (3,4) else goal
        change = step in (2,4)
        if change:
            grid.set_obstacle(edit, step == 2)
        for name in ("astar", "jps", *engines):
            before = perf_counter_ns()
            if name in engines:
                engine = engines[name]
                if change:
                    engine.set_obstacle(edit, step == 2)
                result = engine.plan(start, dest)
            else:
                result = (astar if name == "astar" else jps).plan(grid,start,dest)
            ms = (perf_counter_ns()-before)/1e6
            if name == "astar":
                reference = result
            assert result.success == reference.success
            if result.success:
                assert result.path[0] == start and result.path[-1] == dest
                cost = 0
                for a,b in pairwise(result.path):
                    d = b[0]-a[0], b[1]-a[1]
                    assert max(map(abs,d)) == 1 and grid.step(a,d) == b
                    cost += hypot(*d)
                assert isclose(cost, reference.path_cost) and isclose(cost,result.path_cost)
            yield case,seed,step,name,ms,result.success,result.path_cost


if __name__ == "__main__":
    output = Path("results/adaptive_trials.csv")
    with output.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("map","seed","step","planner","ms","success","cost"))
        for case in GRID_CASES:
            for seed in range(5):
                writer.writerows(trial(case,seed))
