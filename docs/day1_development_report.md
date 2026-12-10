# Day 1 development report

## Implementation

Implemented nine planners in Python. Dijkstra, A*, Greedy Best-First,
bidirectional A*, JPS, Theta* and D* Lite use NumPy-backed grids with strict
diagonal clearance. RRT and RRT* use full-segment collision checks against
closed rectangles in a continuous workspace. All planners use the same
result contract. The incremental D* Lite API retains planning state across
start moves and obstacle insertions or removals.

## Verification

| Check | Result |
| --- | --- |
| pytest suite | 77 passed, zero failed |
| Smoke workloads | 11 passed, including known blocked cases |
| Executable planner examples | All nine returned valid paths on their default scenarios |
| Baseline comparison | A* and bidirectional A* agreed with Dijkstra on 120 seeded grid queries across four cost models |
| JPS comparison | Cost and reachability agreed with Dijkstra on 270 seeded grid queries |
| D* Lite comparison | 300 incremental query iterations checked against fresh Dijkstra plans, plus an explicit disconnect and reconnect |
| Continuous edges | Every exposed RRT and RRT* tree edge and returned path segment passed collision validation on the tested cases |

The development environment was Debian 13, Python 3.12.14, NumPy 2.3.5,
Matplotlib 3.10.8 and pytest 9.2.0. Ubuntu 22.04 has not been verified.
The [assumptions](assumptions.md) describe supported models, and the [algorithm
notes](algorithm_theory.md) give the scope of the guarantees.

## Measured examples

The [smoke data](../results/day1_smoke.csv) contains 177 planning calls
for seeds 7, 19 and 44. There were 143 successful paths and 34 expected
unreachable or exhausted queries as recorded by the planners. The table
shows the multiple-route scenario at seed 7. Grid costs and continuous
costs use distinct workspaces.

| Planner | Cost | Wall time (ms) | Expanded grid states | Tree vertices |
| --- | ---: | ---: | ---: | ---: |
| Dijkstra | 39.113 | 21.801 | 692 | |
| A* | 39.113 | 16.153 | 316 | |
| Greedy | 44.971 | 3.967 | 88 | |
| Bidirectional A* | 39.113 | 23.712 | 600 | |
| JPS | 39.113 | 5.779 | 5 | |
| Theta* | 37.202 | 75.709 | 314 | |
| D* Lite | 39.113 | 130.932 | 373 | |
| RRT | 16.693 | 0.934 | | 68 |
| RRT* | 12.065 | 91.260 | | 641 |

JPS expanded only five jump states on this map. Its count excludes
cells visited during scans, so Day 2 should instrument those visits.
Theta* ran 2,357 line-of-sight checks and returned a shorter route than
the adjacency-constrained planners. RRT* returned a shorter route than
RRT in this example and spent the full budget refining the tree.
D* Lite timing covers a cold query with a private map copy, so it does
not measure the cost of an incremental repair. These are individual
measurements. Use repeated trials for latency comparisons.

## Continuation and release

The local engine is ready for Day 2 workload expansion. Start with
matched seeds, multiple sizes and repeated runs. Measure JPS scan work,
D* Lite repairs after controlled update patterns, Theta* visibility
checks and nearest-neighbor work for RRT and RRT*. Keep finite sampling
results and graph optimality comparisons scoped to their respective models.

The final code and measurements checkpoint is
`2bb9c0d285949b90cc2fc0dc059f4e598e3b430f`. The documentation checkpoint
follows it. `git rev-parse HEAD` returns the exact packaged commit.
The GitHub CLI was signed out and the unauthenticated API probe returned
404. Public repository creation or verification, pushing and tagging
remain pending. [Publishing steps](publishing.md)
