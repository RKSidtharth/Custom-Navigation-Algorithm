# Paired benchmark on held-out queries

Nine configurations × 45 map/seed schedules × five requests. The reference was fresh Dijkstra. Times below include map-copy setup on the first request and planner-side edits. Wall times exclude validation. All successful paths passed edge, endpoint and cost checks. Dataset geometry can repeat for deterministic generators. CPU, edits, frontier counts, gaps, and cache entries are in the raw CSV.

| Planner | n | Reachable | Mean ms | Median ms | SD ms | Median expansions |
|---|---:|---:|---:|---:|---:|---:|
| jps | 225 | 188 | 13.276 | 5.131 | 17.387 | 10 |
| all_lengths | 225 | 188 | 4.694 | 1.540 | 8.430 | 10 |
| astar | 225 | 188 | 12.732 | 5.179 | 16.986 | 117 |
| bidirectional_astar | 225 | 188 | 17.511 | 6.414 | 28.183 | 116 |
| original | 225 | 188 | 7.572 | 3.439 | 10.712 | 10 |
| dijkstra | 225 | 188 | 42.237 | 16.294 | 54.122 | 362 |
| greedy | 225 | 188 | 4.961 | 2.629 | 8.859 | 61 |
| flush | 225 | 188 | 10.365 | 4.513 | 13.541 | 10 |
| no_cache | 225 | 188 | 12.948 | 5.790 | 15.298 | 10 |

For the five independent seed schedules, sum work across the nine map configurations and five requests, then compare paired times. The mean difference is original minus comparator in milliseconds per full seed schedule. Percentile intervals resample the five seed blocks with replacement. The exact two-sided sign test has low power (minimum p=0.0625). The intervals are descriptive and conditional on this synthetic map mix.

| Comparator | Mean difference ms | Bootstrap 95% interval | Sign-test p |
|---|---:|---:|---:|
| astar | -232.2 | [-329.9, -141.5] | 0.0625 |
| jps | -256.7 | [-355.7, -178.7] | 0.0625 |
| all_lengths | 129.5 | [89.3, 168.6] | 0.0625 |
| no_cache | -241.9 | [-259.1, -230.9] | 0.0625 |
| flush | -125.7 | [-161.5, -89.9] | 0.0625 |

A timeout cutoff was not configured. Unreachable queries are legitimate outcomes. See profiles.json for cold/warm traced peak allocations on separate runs. Tracemalloc excludes warm pre-existing cache bytes. Queue pushes equal generated states in shared best-first, as each relaxation pushes one entry. There is no explicit CLOSED container. Unique popped states are a proxy only. Continuous planners and Theta* use different path models; see the separate Day 2 sampling and visibility results. D* Lite’s stateful repair appears separately in results/day2/dynamic.csv.

Median elapsed ms by query type

| Step | JPS | Original | All lengths |
|---|---:|---:|---:|
| cold | 8.039 | 8.261 | 6.894 |
| warm | 6.605 | 2.169 | 0.715 |
| insert obstacle | 5.056 | 3.875 | 1.719 |
| change goal | 2.781 | 1.144 | 0.467 |
| restore obstacle and goal | 11.856 | 3.974 | 2.004 |
