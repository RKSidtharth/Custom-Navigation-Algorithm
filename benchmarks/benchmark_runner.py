"""Run compatible Day 1 workloads and emit one row per planning call."""

import argparse
import csv
from dataclasses import asdict
from pathlib import Path

from algorithms.grid_search import astar, bidirectional_astar, dijkstra, dstar_lite
from algorithms.grid_search import greedy, jps, theta_star
from algorithms.sampling_based import rrt, rrt_star
from environments import continuous_generator, grid_generator

GRID_PLANNERS = {
    module.__name__.rsplit(".", 1)[-1]: module.plan
    for module in (dijkstra, astar, greedy, bidirectional_astar, jps, theta_star, dstar_lite)
}
SAMPLING_PLANNERS = {"rrt": rrt.plan, "rrt_star": rrt_star.plan}


def _record(domain, scenario, seed, dimensions, run):
    row = {"domain": domain, "scenario": scenario, "seed": seed,
           "width": dimensions[0], "height": dimensions[1], **asdict(run.statistics)}
    row.update(algorithm=run.algorithm, success=run.success, path_cost=run.path_cost,
               path_length=run.path_length, planning_time=run.planning_time, error=run.error)
    return row


def run(seeds=(7,), grid_cases=grid_generator.GRID_CASES,
        continuous_cases=continuous_generator.CONTINUOUS_CASES, *,
        max_iterations=800):
    """Yield measurements. Map generation happens before each group of planners."""
    for seed in seeds:
        for case in grid_cases:
            grid, start, goal = grid_generator.generate(case, seed=seed)
            for planner in GRID_PLANNERS.values():
                yield _record("grid", case, seed, grid.shape[::-1], planner(grid, start, goal))
        for case in continuous_cases:
            world, start, goal = continuous_generator.generate(case, seed=seed)
            for planner in SAMPLING_PLANNERS.values():
                planned = planner(world, start, goal, seed=seed, max_iterations=max_iterations)
                yield _record("continuous", case, seed, (world.bounds.xmax, world.bounds.ymax),
                              planned)


def write_csv(rows, output: Path) -> None:
    first = next(rows)
    with output.open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(first), lineterminator="\n")
        writer.writeheader()
        writer.writerow(first)
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", nargs="+", type=int, default=[7])
    parser.add_argument("--max-iterations", type=int, default=800)
    parser.add_argument("--output", type=Path, default=Path("results/day1_smoke.csv"))
    args = parser.parse_args()
    write_csv(run(args.seeds, max_iterations=args.max_iterations), args.output)


if __name__ == "__main__":
    main()
