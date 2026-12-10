# Day 2 results analysis

## Open-grid scan scaling

| Grid side | A* attempted steps | JPS attempted steps | A* seconds | JPS seconds |
| ---: | ---: | ---: | ---: | ---: |
| 100 | 792 | 10,202 | 0.0043 | 0.0845 |
| 250 | 1,992 | 63,002 | 0.0112 | 0.6430 |
| 500 | 3,992 | 251,002 | 0.0296 | 2.4622 |
| 1000 | 7,992 | 1,002,002 | 0.0555 | 9.8672 |

Each JPS search expanded two jump states. A* expanded one state per
diagonal position. The JPS scan checks cardinal continuations from
successive diagonal cells, repeatedly traversing broad open strips.
The measured counts grow quadratically in this geometry, consistent
with probing two straight rays from each diagonal position. The
A* step counts grow linearly here. Both match the same reference
path cost within tolerance. The 1000-cell JPS profiled rerun plus
trace processing took 34.86 s versus 9.87 s unprofiled. Interpret
runtime comparisons using plain timings. [Scale measurements](../results/day2/scale.csv)

For a side length n, five start directions immediately fail, two
cardinal directions each attempt n steps, and the diagonal attempts
n−1 steps. From diagonal position i, for i = 1 through n−2, each
cardinal probe attempts n−i steps including its terminal rejection.
This gives 5 + 2n + (n−1) + 2Σ(n−i) = n² + 2n + 2 grid step
attempts for this implementation and query. The count excludes extra
occupancy checks inside a step or forced-neighbor test.

## Geometry and search guidance

On the 100×100 multiple-route scenario at seed zero, Theta* performed
36,381 line-of-sight checks. These accounted for 12.00 s cumulative
of the profiled call, compared with 3.87 s unprofiled total runtime.
Its any-angle path uses a different representation from A*. JPS
attempted 10,154 steps here and A* attempted 32,536. The open-grid
result therefore does not support a general ranking.

On the U-shaped scenario at seed zero, A* had an average heuristic
slack of 51.75 cost units on uniquely popped reachable cells and
made 3,891 pops, of which 3,784 were outside the returned path. The
empty diagonal query had effectively zero slack and 100 pops. The
scenarios differ in topology and endpoints. This comparison identifies
a guidance limitation and does not isolate avoidable expansions.
A* also physically discarded 853 stale keys in the U-shaped case.
[Structure measurements](../results/day2/structure.csv)

## Incremental repair

All 24 post-edit results agreed with their fresh A* counterpart on
reachability and cost where applicable. On the 250×250 grid after
125 obstacle insertions, D* Lite spent 9.46 s repairing plus 0.031 s
applying edits, versus 1.13 s for fresh A*. Removing those obstacles
reduced repair expansions to 126 versus 250 fresh A* expansions,
but update plus repair still took about 0.085 s versus 0.012 s.
The rows answer a fixed-start wall-edit question. A moving robot
with localized changes may present a different trade-off.
[Dynamic measurements](../results/day2/dynamic.csv)

In the separate 100×100 repair profile, inserting 50 cells triggered
31,724 vertex-update calls including edit application and propagation.
Removing the same cells triggered 853 update calls. Of 3,598 finite
labels present before removal, 3,548 had the same value afterward.
That count includes any labels recomputed to their original value.
[Repair profiles](../results/day2/repair_profile.csv)

## Obstacle density and sampling

The 750 density runs cover 150 matched grid queries. At each density
through 30%, all 30 queries were reachable. At 40%, six were reachable.
Among successful matched queries, the median JPS/A* time ratio was
1.83 at 5%, 1.14 at 10%, 0.79 at 20%, and 0.65 at 30%. The six
successful queries at 40% had a ratio of 0.61. The successful 40%
subset is small and selected by reachability. The density results
show that the open-grid JPS penalty depends on the environment.
[Density measurements](../results/day2/density.csv)

On the continuous multiple-route scenario, all 12 seeds succeeded at
both budgets for each sampling planner. At 600 iterations, the RRT*
median cost was 12.37 and its median plain runtime was 48.1 ms.
The RRT medians were 15.05 and 0.64 ms. RRT stops at its first
solution, while RRT* keeps refining. The four 600-iteration RRT*
profiles had median cumulative times of 57.6 ms for nearest
queries, 32.0 ms for radius scans and 12.9 ms for collision checks.
These profiles attribute work within the implementation. Their
component times are not directly comparable to unprofiled elapsed time.
[Sampling measurements](../results/day2/sampling.csv)

## Scope limits

All baseline correctness tests and scenario checks passed across the
1,085 recorded rows, including the six paired repair profiles.
The profiler covers component calls
and inclusive times. It does not measure per-node CLOSED history,
process RSS, off-path geometric distance, or timing broken down into
mutually exclusive components. Large-grid scaling uses one open
diagonal case per size. Larger cluttered cases and replicated dynamic
and scale latency are future experiments.

[Methodology](DAY2_EXPERIMENTAL_METHODOLOGY.md) · [Metric definitions](DAY2_METRIC_DEFINITIONS.md) · [Research gap](RESEARCH_GAP_ANALYSIS.md) · [Statistical summary](../results/day2/summary.csv)
