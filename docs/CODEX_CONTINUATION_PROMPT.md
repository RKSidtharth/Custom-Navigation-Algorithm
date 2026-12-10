# Continue the navigation research sprint

Build a robotics navigation research platform with classical planners,
large-scale reproducible benchmarks, an adaptive planner, mathematical
and experimental validation, an interactive visualization, and ROS 2
Humble/Gazebo integration. Maintain a public GitHub repository under
RKSidtharth and checkpoint tested milestones.

## Inspect the actual repository first

Run `git status --short`, `git log -5 --oneline`,
`git rev-parse HEAD`, and `git remote -v`. Read
`docs/PROJECT_STATUS.md`, `docs/BUG_TRACKER.md`, the Day 1 report, and the
relevant code before editing. The last implementation and measurement
commit is `2bb9c0d285949b90cc2fc0dc059f4e598e3b430f`. The following
documentation commit is the final Day 1 checkpoint. The packaged
working tree has no pending changes.

## Current implementation

- `core/` holds occupancy models, collision geometry, heuristics,
  priority queues, path reconstruction and the common `PlanResult`.
- `algorithms/grid_search/` holds seven planners with
  `plan(grid, start, goal)`. `DStarLite.plan()` can be called after
  `move_start` or `set_obstacle` while reusing prior state.
- `algorithms/sampling_based/` holds RRT and RRT* with
  `plan(world, start, goal, seed=..., max_iterations=...)`.
- `environments/`, `tests/` and `examples/` hold deterministic map
  scenarios, the pytest suite and runnable demos.
- `benchmarks.benchmark_runner.run` yields result rows. The recorded
  177 runs are in `results/day1_smoke.csv`.

Install Python 3.10+, NumPy, pytest, and the optional analysis dependencies
with `python -m pip install -r requirements.txt` in a virtual environment.
`python -m pytest -q` passed 77 tests, and
`python -m benchmarks.smoke_test` passed 11 workloads. All nine CLI examples
ran. No planner failures remain from the test suite. See the theory and
bug tracker for limitations. Keep the strict diagonal rules and JPS
movement assumptions when comparing graph costs. RRT*'s theoretical
convergence assumptions merit separate study for this implementation.

## Outstanding work

1. GitHub was not authenticated and the public lookup returned 404.
   Follow `docs/publishing.md` after authentication, verify the exact
   pushed commit, then tag Day 1 only after the release checks pass.
2. Verify the install and tests on the Ubuntu 22.04 target.
3. Extend benchmarks for Day 2 with size, seed and repetition
   parameters. Keep environment generation outside timing. Add
   controlled dynamic updates and measure D* Lite repair against
   fresh search. Separate JPS scan cost from heap work and measure
   sampling search and collision-check overhead.
4. Record the experiment configuration, aggregate distributions,
   document bottlenecks with evidence, and checkpoint. Continue with
   the adaptive planner, validation, visualization and ROS 2 integration
   in later phases.

## Day 2 continuation

The Day 2 implementation checkpoint is `34be687`. Read
[Day 2 results](DAY2_RESULTS_ANALYSIS.md) for measured scope and
[Day 3 direction](DAY3_CUSTOM_PLANNER_DIRECTION.md) for the proposed
research experiment. The runner saves one CSV per suite, JSON metadata
and structure traces under `results/day2/`. Use a fresh output directory
for new runs. The Day 1 CSV remains an independent smoke record.
Check the local commit history and GitHub authorization before publishing.

## Private research review, 9 December 2026

Start at experiments/benchmark/README.md and docs/INDEPENDENT_TECHNICAL_AUDIT.md. Verify historical disclosure with the owner before any public release. Next experiment: matched byte budgets and update rates against the published orthogonal jump cache on an embedded CPU.

## D* Lite competition checkpoint

Read COMPETITION_CHECKPOINT.md and FINAL_HOSTILE_REVIEW.md. Next: replay recorded onboard maps, with each robot following its own route; measure actual callback-to-path latency, RSS, stale-map handling, and deadline misses. Keep the release private.
