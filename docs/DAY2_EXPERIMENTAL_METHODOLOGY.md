# Day 2 experimental methodology

Run from the project root in the installed Python environment. Use a fresh output directory for each replication. The runner flushes each row before proceeding, and retains unsuccessful queries.

```bash
python -m benchmarks.smoke_test
for suite in scale dynamic structure density sampling repair_profile; do
  python -m benchmarks.day2 "$suite" results/day2-replication
done
python -m benchmarks.day2_analysis results/day2-replication
```

| Suite | Workload and attribution |
| --- | --- |
| Density | 100×100 grids at five Bernoulli obstacle probabilities from 5% to 40%. Seeds 0–29 repeat across conditions. Five comparable graph planners share endpoints and occupancy. Profiles cover seeds 0, 10, 20. Dijkstra supplies the reachability reference and optimal cost where applicable. |
| Structure | All seven grid-based planners on seven 100×100 scenarios with seeds 0–2. Several shapes are deterministic across seeds. Seed zero includes offline exact costs for A*/Greedy heuristic slack and queue-pop maps. |
| Scale | A* and JPS on one empty diagonal query at each of 100, 250, 500 and 1000 cells square. Isolated memory and profile runs are paired with plain runs. This isolates cardinal scan work under a simple geometry. Results do not describe cluttered-map scaling. |
| Dynamic | D* Lite and fresh A* after inserting or removing a horizontal group with one, half a map side, or a full side of blocked cells. Sizes are 100 and 250. Same start, goal, final map and movement rule. Timing includes D* Lite update application separately. |
| Repair profile | Replay the three 100×100 dynamic edit sizes on paired warmed D* Lite instances. Profile edit application and path repair together and count updates and retained finite labels. |
| Sampling | RRT and RRT* share three continuous scenarios, 12 random streams, budgets of 150 and 600 attempts and the default steering parameters. The blocked wall provides known infeasibility. Other failures denote exhaustion. Compare first-solution RRT with full-budget RRT* at equal iteration caps. |

The runner validates each successful path and checks grid costs against the reference where the mathematical objectives match. Theta* may produce arbitrary visible segments. Sampling planners solve a point-robot rectangle problem. Neither group's costs are pooled with the discrete graph comparison.

Statistical summaries include successful path costs and timing for all recorded outcomes. Bootstrap intervals describe the mean when there are at least 10 observations. Density timing comparisons pair successful queries by seed. The single-map scale and dynamic results are descriptive. Execution order is fixed and only one experiment process runs at a time. The runtime samples do not establish hardware-independent speedups.
