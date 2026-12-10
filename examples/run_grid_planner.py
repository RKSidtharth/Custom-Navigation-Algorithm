"""Run a grid planner on a generated scenario."""

import argparse
from dataclasses import asdict
import json

from benchmarks.benchmark_runner import GRID_PLANNERS
from environments.grid_generator import GRID_CASES, generate


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--algorithm", choices=GRID_PLANNERS, default="astar")
    parser.add_argument("--scenario", choices=GRID_CASES, default="multiple_routes")
    parser.add_argument("--seed", type=int, default=7)
    args = parser.parse_args()
    grid, start, goal = generate(args.scenario, seed=args.seed)
    run = GRID_PLANNERS[args.algorithm](grid, start, goal)
    print(json.dumps(asdict(run), indent=2))


if __name__ == "__main__":
    main()
