# Phase 1 • Adaptive route controller

The controller answers one question after each map change. Can we prove a route is still optimal without running a fresh search?

## Try a local repair

Run from the repository root after installing the project dependencies.

```python
import numpy as np
from core.grid_map import GridMap
from algorithms.adaptive.route_controller import RouteController

planner = RouteController(GridMap(np.zeros((4, 4), dtype=bool)))
for cell in [None, (2, 1), (0, 1)]:
    if cell is not None:
        planner.set_obstacle(cell, True)
    answer = planner.plan((0, 0), (2, 3))
    print(planner.mode, answer.path, answer.path_cost)
```

The first path crosses a clear rectangle. The first edit blocks a cell beside a diagonal, making that move illegal. Swapping two moves repairs the route at equal cost. The next edit triggers a new search.

## Decision rules

Use binary occupancy, eight neighbors, unit axial cost and diagonal cost √2. Corner cutting is forbidden. Send all changes through set_obstacle and serialize updates with planning. The planner owns a copy of the grid.

1. Find the current start on the retained optimal route to the same goal. Its remaining segment is optimal by the shortest path substructure property.
2. Insertions cannot shorten a path. An index records the last edge requiring each cell, including the two flanks of a diagonal. If the index would exceed its entry budget, verify the edges directly. Net toggles cancel. A batch larger than the route can discard the cache.
3. Removals cannot improve a route already at the octile lower bound. Otherwise each cleared cell p must satisfy d(start,p) + d(p,goal) − (2 − √2) > route cost, with a numerical margin. Here d is octile distance. A newly possible shortcut must visit a cleared cell or use it as a diagonal flank. Replacing that diagonal with two axial moves via p adds only 2 − √2. This explains the correction in the bound.
4. For a damaged path try swapping two adjacent moves near the first broken edge. Check every resulting edge. The move costs are unchanged. This is a limited repair, not a general incremental search.
5. On failure, construct a shortest path directly when the entire endpoint rectangle is clear. Otherwise run Jump Point Search. A* is an explicit alternative. The development timing fit selected only a narrow occupancy interval for A*, so automatic density switching was left out.

The algorithm records elapsed time but does not adapt to a real-time deadline. The index limit bounds entries, not process memory. Planner selection is deterministic. This experimental class leaves the existing default planner unchanged.

## Reproduce on Linux

```bash
python -m pytest -q
python -m experiments.phase1.validate > experiments/phase1/validation.txt
python -m experiments.phase1.bench
python -m experiments.phase1.report > experiments/phase1/Phase1-results.txt
```

These commands replace the corresponding measurement files. Run without Python optimization so assertions stay enabled. Optional development runs use experiments.phase1.calibrate followed by experiments.phase1.policy. They use separate seeds and 31×31 grids.

[Results](Phase1-results.txt) • [Raw requests](requests.csv) • [Controller](../../algorithms/adaptive/route_controller.py)

The benchmark pins the process to one available CPU. After one warmup seed, 12 held-out seeds each cover eight 25×25 map families with two repetitions. Each sequence includes a cold start, repeat, insertion, opening, start update, blockage and restoration. A reference A* route defines the edits for all methods. Some endpoints can be disconnected and some edits may have no effect. Planner order is shuffled. The timer covers construction on cold start, map edits and planning. Oracle checks run outside the timer.

The cert and direct rows use CertifiedSuffix and CertifiedDirect. Other comparisons use D* Lite, DeferredDStar and AdaptivePlanner with minimum length zero. The remaining rows change one controller option each. Timing intervals reflect seed variability on this host. Shared CPU load and repeated deterministic maps limit generalization. The correctness sweep exhausts 3×3 occupancy patterns and free endpoint pairs, not all possible edit sequences. Larger maps, noisy sensors, continuous motion, robot footprint and physical operation remain untested.

## Reading this run

The controller took 6.29 s versus 7.47 s for CertifiedSuffix and 4.60 s for all_lengths. Opening an off-route cell accounted for about 0.78 s of savings over CertifiedSuffix. The 95% paired interval against CertifiedDirect includes zero. No swap occurred in the timed workload, so the no_swap difference cannot establish a repair benefit. The separate dynamic validation exercised 16 swaps. Keep the existing default and investigate the faster all_lengths implementation on new, larger workloads before promotion.
