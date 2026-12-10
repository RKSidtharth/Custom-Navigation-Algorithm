"""Run a sampling planner on a generated continuous workspace."""

import argparse
from dataclasses import asdict
import json

from benchmarks.benchmark_runner import SAMPLING_PLANNERS
from environments.continuous_generator import CONTINUOUS_CASES, generate


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--algorithm", choices=SAMPLING_PLANNERS, default="rrt")
    parser.add_argument("--scenario", choices=CONTINUOUS_CASES, default="multiple_routes")
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--max-iterations", type=int, default=800)
    args = parser.parse_args()
    world, start, goal = generate(args.scenario, seed=args.seed)
    run = SAMPLING_PLANNERS[args.algorithm](
        world, start, goal, seed=args.seed, max_iterations=args.max_iterations)
    payload = asdict(run)
    payload.pop("tree_edges")
    print(json.dumps(payload, indent=2))


if __name__ == "__main__":
    main()
