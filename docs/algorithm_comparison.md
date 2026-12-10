# Day 1 planner comparison

| Research question | Comparison |
| --- | --- |
| Does the heuristic preserve grid cost? | Compare Dijkstra, A* and bidirectional A* on identical weighted grids. |
| When does pruning reduce work? | Compare JPS and A* on default eight-connected grids. Record runtime as well as expansion count. |
| How much does arbitrary heading help? | Compare Theta* with A* using Euclidean path length on the same map. Verify every segment. |
| Do obstacle updates justify retained state? | Compare stateful D* Lite with fresh Dijkstra on the same map sequence and start updates. |
| Does refinement improve continuous path cost? | Compare RRT* at increasing budgets on the same stream and report first-solution RRT separately. |

The smoke CSV contains seed, environment, dimensions, costs, times and
applicable counters. Day 2 needs repeated trials, latency distributions
and workload-specific counters for JPS scans, line-of-sight calls,
incremental repair and nearest-neighbor search.
