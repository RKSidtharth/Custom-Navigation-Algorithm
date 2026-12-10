# Stronger dynamic comparators

Fixed-goal 39×39 random maps, density 0.17, ten new seeds, 70 requests per method. Time includes edited-cell handling for both methods and engine setup on the first request. Every reachability and successful cost matched fresh Dijkstra. Median milliseconds:

| Changes | D* Lite | Original | All lengths |
|---:|---:|---:|---:|
| 0 (initial) | 135.57 | 13.99 | 11.72 |
| 1 | 2.12 | 12.91 | 4.97 |
| 4 | 8.90 | 15.09 | 6.45 |
| 16 | 92.59 | 14.13 | 10.67 |

The D* Lite crossover is conditional on this fixed-goal series and Python implementation. Dynamic obstacle sensing, moving-start control and ROS delivery latency were outside the timing.

In a separate experiment, ten new seeds, four map families and four requests per map gave 480 runs. Compared the published orthogonal-cache idea (on-demand suffix reuse, backfilling traversed cells and clearing entries in either edited stripe) against our two origin-only policies. Used the same unweighted JPS search, including strict corner checks. The backfill code is a local adaptation of the cache, not the full authors' planner. All successful costs matched Dijkstra. Timings exclude initial construction.

| Family | Original median ms | All lengths ms | Backfill ms | Median resident entries: original / all / backfill |
|---|---:|---:|---:|---|
| Random | 22.36 | 8.42 | 9.72 | 1.5 / 605 / 901.5 |
| Maze | 6.56 | 3.74 | 4.46 | 5 / 229 / 369.5 |
| Empty | 4.32 | 4.42 | 2.46 | 80.5 / 105 / 1764.5 |
| Corridor | 0.32 | 0.34 | 0.43 | 3 / 8 / 79.5 |

The storage-policy distinction changes the speed/space tradeoff. Backfill had the fastest empty-map median, while origin-only all-length admission used fewer entries and was fastest on random and maze cases. The original threshold was fastest on corridors. Entries do not measure actual memory bytes. Neither implementation has been optimized against the other under the same byte budget.
