# Adaptive Navigation Algorithm Lab

**Can a mobile robot avoid a fresh search when its map changes?** This Python research project studies certified route reuse, optimality-aware navigation and the cost of replanning on dynamic occupancy grids. It includes nine classical planners, adaptive variants, a search viewer, a ROS 2 bridge, and the raw measurements behind the comparisons.

![Example paths produced by A*, Theta* and RRT*](docs/day1_paths.png)

## Run the lab

Use Python 3.10 or newer. The benchmark scripts that pin a CPU, read process memory or enforce signal-based deadlines require Linux. From the repository root:

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python -m pytest -q
python -m examples.run_adaptive_planner
```

To edit obstacles, change endpoints and replay actual search events, launch the viewer in a graphical session:

```bash
python -m examples.navigation_viewer
```

## How the planner decides

**Certified Suffix + JPS** retains the last successful route. When the start moves along that route and the goal stays fixed, it can reuse the remaining segment. Adding obstacles can only restrict the set of legal paths. If every remaining edge is still legal, including both flanks of each diagonal, the old shortest segment is still shortest. Removing an obstacle can open a shortcut, so the planner discards its certificate. A failed check triggers a fresh Jump Point Search.

The experimental **direct-route check** tries one diagonal-then-axial path before fallback. If each edge is legal, that route attains the obstacle-free octile lower bound and can be returned immediately. A blocked candidate incurs extra work. A separate adaptive JPS implementation retains cardinal scan results between requests and invalidates affected entries when occupancy changes. [Algorithm specification](docs/NEW_ALGORITHM_SPECIFICATION.md) · [Correctness argument](docs/NEW_ALGORITHM_CORRECTNESS.md)

| Component | Role |
|---|---|
| [Core](core/) and [environments](environments/) | Grid and continuous geometry, collision checks, result types and seeded worlds |
| [Grid planners](algorithms/grid_search/) | Dijkstra, A*, greedy best-first, bidirectional A*, JPS, Theta* and D* Lite |
| [Sampling planners](algorithms/sampling_based/) | RRT and RRT* in continuous space |
| [Adaptive planners](algorithms/adaptive/) | Directional scan caching, route-suffix certification and the experimental direct-route check |
| [Benchmarks](benchmarks/) and [experiments](experiments/) | Smoke workloads, independent oracles, ablations, paired timing, memory profiles and closed-loop comparisons |
| [Tests](tests/), [integration](integration/) and [ROS 2](ros2/) | Unit and integration checks, occupancy conversion, map updates and a ROS path publisher |

## What the experiments found

| Workload | Recorded result | Engineering implication |
|---|---|---|
| Moving start, fixed goal, one newly occupied cell | Certified Suffix + JPS had **0.173 ms median** versus **1.403 ms** for stock D* Lite over 687 observations on 20 held-out seeds | Reusing a still-valid route avoided most fresh searches. The choice of which prior route the robot follows affected the ranking. |
| Cold start on empty 25 × 25 maps | The direct-route check reduced median latency from **5.577 to 0.346 ms** | A legal route attaining the lower bound avoids open-space JPS scans. |
| Cold start at 40% random occupancy | The same change increased median latency from **0.838 to 1.150 ms** | A failed check adds work before fallback. |
| Independent closed-loop grid navigation | Original and experimental planners each reached the goal in **36 of 48** point-robot episodes | Lower median computation time did not improve completion in this workload. |

![Paired differences in cold-start latency for the experimental and original planners](experiments/tournament/cold_start.png)

The fixed-input competition gives each grid planner identical maps, edits and endpoints. Closed-loop experiments instead let each planner select the robot's next step. Eight-connected grid paths use unit cardinal costs, diagonal costs of √2 and strict corner clearance. Theta* can take visible any-angle shortcuts. Continuous RRT and RRT* comparisons record first-solution and refinement behavior under shared search budgets. Their path lengths belong to a different motion model. [Competition results](docs/ALL_PLANNER_COMPETITION.md) · [D* Lite comparison](docs/PERFORMANCE_ACCEPTANCE_REPORT.md) · [Memory accounting](docs/EQUAL_MEMORY_BENCHMARK.md)

## Reproduce and inspect

| Investigation | Entry point | Archived evidence |
|---|---|---|
| Classical baseline workloads | [Day 2 methodology](docs/DAY2_EXPERIMENTAL_METHODOLOGY.md) | [Baseline measurements and plots](results/day2/) |
| Adaptive cache and oracle tests | [Validation instructions](experiments/benchmark/README.md) | [Held-out requests](experiments/benchmark/holdout.csv) |
| D* Lite and route reuse | [Competition instructions](experiments/competition/README.md) | [Primary measurements](experiments/competition/primary.csv) |
| All-planner tournament | [Tournament instructions](experiments/tournament/README.md) | [Per-family results](experiments/tournament/fixed_summary.csv) and [closed-loop episodes](experiments/tournament/closed_episodes.csv) |

Run experiments in a separate checkout to preserve the archived CSVs. Linux host load, interpreter version, map family and warm state affect absolute timing. The tournament separates profiling from latency measurement and records censored timeouts. The recorded suite passed 87 tests, and the experimental planner passed 23,040 independent small-grid comparisons. These checks cover the tested implementations and movement model.

## Robotics integration and next validation

The ROS 2 bridge accepts an axis-aligned occupancy grid and start/goal poses and publishes a path. Its adapter handles compatible map changes, geometry resets and unknown occupancy. The experiments assume serialized edits and point-robot geometry unless a footprint is explicitly modeled. Live ROS 2, Nav2, Gazebo and physical robot navigation remain unverified. The next validation is to replay recorded robot map updates on the target processor and measure callback-to-path latency, memory and deadline misses while each controller follows its own route. [Robotics validation report](docs/ROBOTICS_VALIDATION_REPORT.md)
