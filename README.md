# Adaptive Navigation Algorithm Lab

How much does a rover need to know before it can navigate a warehouse? This Python and C++ lab compares path planning, predictive control and perception on matched simulated journeys. You can replay a scan stream, inspect recorded failures and rerun the experiments.

![Simulated warehouse alongside the map inferred from raw LiDAR](experiments/phase9/LiDAR-replay.gif)

## Start with the latest experiment

Across 2,400 runs on four held-out layouts, the rover reached **2,211 goals** using raw LiDAR and a known shelf map. The simulator-labeled reference reached the same number of goals. Contacts rose from 36 to 42. Starting with only the boundary and no interior shelf map led to 2,141 arrivals, 38 contacts and 221 timeouts.

[Phase 9 results](experiments/phase9/Phase9-results.txt) · [Raw trial data](experiments/phase9/unseen.csv) · [Perception code](algorithms/physics/perception.hpp)

Try a recorded scan stream from the repository root with a C++17 compiler. The input provides an estimated pose and 72 ranges per scan. No obstacle IDs are supplied.

```bash
g++ -std=c++17 -O2 experiments/phase9/stream.cpp -o /tmp/navigation-tracker
/tmp/navigation-tracker < experiments/phase9/logs/97001_ranges.csv > /tmp/tracks.csv
head /tmp/tracks.csv
```

## Nine research phases

| Phase | Research question | Evidence |
|---|---|---|
| [1 · Route reuse](experiments/phase1/README.md) | When can an old path remain optimal after a map change? | [Results](experiments/phase1/Phase1-results.txt) |
| [2 · Hybrid planning](experiments/phase2/README.md) | Can indexed scans reduce replanning time? | [Results](experiments/phase2/Phase2-results.txt) |
| [3 · Prediction](experiments/phase3/README.md) | Can a robot wait for a moving obstacle to pass? | [Results](experiments/phase3/Phase3-results.txt) |
| [4 · Uncertainty](experiments/phase4/README.md) | How do noisy observations affect braking? | [Results](experiments/phase4/Phase4-results.txt) |
| [5 · Warehouse control](experiments/phase5/README.md) | When do reversing and rerouting help? | [Results](experiments/phase5/Phase5-results.txt) |
| [6 · Vehicle physics](experiments/phase6/README.md) | How do wheel slip and delayed LiDAR affect arrival rates? | [Results](experiments/phase6/Phase6-results.txt) |
| [7 · Fault recovery](experiments/phase7/README.md) | Can sensor fusion handle missing scans and faulty localization? | [Results](experiments/phase7/Phase7-results.txt) |
| [8 · Learning](experiments/phase8/README.md) | Does a learned controller selector beat a fixed schedule? | [Results](experiments/phase8/Phase8-results.txt) |
| [9 · Perception](experiments/phase9/README.md) | Can the rover track obstacles and build its own shelf map? | [Results](experiments/phase9/Phase9-results.txt) |

The phases use different workloads. Compare controllers within a phase. Phase 8 found that a fixed switch from cautious to standard control slightly outperformed its learned alternative. Phase 9 uses that fixed schedule. The experiments use simulated sensors, known warehouse boundaries and synthetic localization. Physical robot performance and live Gazebo execution remain unverified.

## Run the lab

Use Python 3.10 or newer. The full suite also needs GCC with C++17 and OpenMP. Install DejaVu Sans to regenerate animations. The benchmark scripts that pin a CPU, read process memory or enforce signal-based deadlines require Linux. From the repository root:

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

Run experiments in a separate checkout to preserve the archived CSVs. Linux host load, interpreter version, map family and warm state affect absolute timing. The tournament separates profiling from latency measurement and records censored timeouts. The earlier tournament suite passed 87 tests, and the experimental planner passed 23,040 independent small-grid comparisons. These checks cover the tested implementations and movement model.

## Robotics integration and next validation

The ROS 2 bridge accepts an axis-aligned occupancy grid and start/goal poses and publishes a path. Its adapter handles compatible map changes, geometry resets and unknown occupancy. The experiments assume serialized edits and point-robot geometry unless a footprint is explicitly modeled. Live ROS 2, Nav2, Gazebo and physical robot navigation remain unverified. The next validation is to replay recorded robot map updates on the target processor and measure callback-to-path latency, memory and deadline misses while each controller follows its own route. [Robotics validation report](docs/ROBOTICS_VALIDATION_REPORT.md)
