# Private all-planner competition

**Decision.** Preserve Certified Suffix + JPS as the baseline. Keep the direct-route version as a separate candidate for open environments. The measurable improvement is in avoiding expensive cold JPS scans when a checked path already achieves the obstacle-free distance. A deployment-wide default switch is unjustified.

## Fixed-input comparison
Eight held-out seeds, 14 families, five requests per configuration, 17×17 grids. Each grid policy saw exactly the same maps and edits. The table pools cold starts, repeats and edits; it describes this mix only. Family-level, reachability-stratified, P99, dispersion, paired differences, intervals and quality results are in experiments/tournament.

| Policy | Median ms | P95 ms | Interpretation |
|---|---:|---:|---|
| Certified Suffix + JPS | 0.173 | 3.592 | Reuses previous route after feasible insertions; reruns JPS after an opening. |
| Experimental direct-route version | 0.169 | 3.511 | A small pooled change hides a strong open-map effect and dense-map regression. |
| Dijkstra | 7.146 | 14.355 | Fresh distance expansion gives the same graph optimum at greater cost here. |
| A* | 1.932 | 5.645 | Fresh heuristic search; zero, Euclidean and octile heuristics also tested separately. |
| Greedy best-first | 0.954 | 3.511 | Slightly lower P95 than original; reachable paths averaged 0.850 cell-cost above graph optimum. |
| Bidirectional A* | 2.359 | 10.872 | Two fresh frontiers; identical optimal costs. |
| JPS | 1.937 | 4.137 | Matches original's fallback but repeats scans across requests. |
| Theta* | 4.631 | 25.365 | Checks visible shortcuts and optimizes over a different set of headings. |
| Stock D* Lite | 0.856 | 28.465 | Pays to maintain incremental state and extract a path. |
| Certified Suffix + A* | 0.197 | 5.301 | Same reuse mechanism; differences arise mainly on misses. |
| All-lengths adaptive JPS | 0.593 | 2.918 | Lower P95 than original despite higher median. |
| Eager guarded D* Lite | 0.339 | 27.205 | Same route guard plus eager changed-cell processing. |
| Deferred guarded D* Lite | 0.147 | 27.707 | Fastest pooled median; substantially larger tail. |

All policies agreed on reachability on 560 requests each (450 reachable). All methods claiming graph optimality agreed with independently implemented Dijkstra. Theta* was checked by segment visibility and its own returned length; Euclidean lengths are not an optimality gap to the grid oracle.

## Why improve the fallback?
1. **Open-map JPS scanning.** On a fresh empty 50×50 diagonal query the original implementation attempted 2,602 grid steps to pop two nodes. This motivated one direct witness before a fallback. The earlier operation profiles distinguish successor scanning from queue overhead.
2. **Repeated full search after a removal.** A removal can introduce a shortcut even far away. The new check can recover an exact shortest route in easy geometry without proving global non-impact of an edit. We retained the conservative removal rule.
3. **Verification and output on repeated requests.** Full suffix validation after an insertion walks the route, even if a changed cell is far away. Existing profiled and guarded controls show reuse already saves most search work. An edit-dependency index adds retained bytes and maintenance; it was not necessary for the observed cold loss.

## Exact mechanism, counterexample and validation
Before JPS fallback the variant tries one monotone path, diagonal steps first and the remaining axial steps second. Let D be the smaller and M the larger absolute coordinate displacement. The empty-grid octile metric is D√2 + M−D. Every legal path in a grid with obstacles has cost at least this metric. If each constructed edge is legal and both corner flanks are free, the returned path attains that lower bound. If this one path fails, another shortest route may exist: run the complete existing fallback. The probe examines at most M steps and holds O(M) temporary points. A long clear prefix ending just before a wall can be wasted in full before fallback. The serialized suffix proof, goal-change rules and original JPS assumptions still apply. Costs use floating point; tests compare with tolerance.

The independent oracle ran 23,040 exhaustive 3×3 queries under edits. The returned edges, corner checks, endpoints and path costs passed; 9,103 requests reused suffixes. The full repository test suite passed 87 tests, with one dependency warning. The proof covers successful direct witnesses; general optimality of fallback remains conditional on underlying JPS pruning.

## Confirmation on unused seeds
Twelve seeds, three randomized-order timing repetitions, six map classes and six dynamic events. On fresh 25×25 empty maps median time fell from 5.577 to 0.346 ms (93.8%). The estimated mean paired seed-level median difference had a 95% bootstrap interval of −6.538 to −5.091 ms. Empty layouts repeat across seeds. On rooms the median fell 16.3%; on random 15% density the interval included zero. At 40% density the median rose from 0.838 to 1.150 ms (37.3% slower), and the paired interval favored the original. This candidate therefore has a demonstrated operating region and a measured failure region. No tuning used final seeds.

The scale experiment tested 50, 100, 250, 500 and 1000 cells per side on straight and diagonal queries. At 1000×1000 the new diagonal result cost 1412.79935 and took 15.64 ms; fresh A* took 75.71 ms. The original hit the common one-second cutoff. No exact speed ratio follows from the censored original time.

## Navigation and continuous-space results
On the discrete closed-loop benchmark every algorithm picked its own path and moved one edge per tick. The original and new variants both completed 36/48 episodes; the original had nine unreachable stops and three newly occupied robot positions. Original/new median planning latencies were 0.065/0.055 ms, with P95 2.554/2.747 ms. The new branch therefore improved the median but not the tail on this mix. Each returned and executed legal edge was checked. Occupied-by-event stops are safety-relevant simulation failures.

In a second closed-loop test, all agents could travel one Euclidean cell per tick on identical continuous geometry. Original and new each completed 20/24 episodes, Theta* 21/24, RRT 10/24 and RRT* 13/24 with 220 sampling iterations per replanning call. A first grid adapter completed zero episodes because it repeatedly pulled the fractional pose back toward an earlier center. The repaired connector skips that center only after a full segment check. Both outputs are retained. Sampling effort, route choices, clearance and arrival failures matter alongside latency. The free-motion runs check point geometry; general vehicle trajectories and continuous-space global optimality are unverified.

On identical static continuous worlds with a 100 ms search budget, RRT and RRT* each solved 24/24 trials. Median successful path lengths were 19.67 and 17.27 cell units. At 10 ms they solved 12/24 and 11/24. RRT stops at first success; RRT* refines through the remaining budget. The raw table records RRT* first-solution observation separately. The grid reference uses the same rectangles but has different motion constraints. These numbers support no claim of universal superiority over sampling-based planners.

## Resources, timing and deployment
The instrumented 25×25 sample measured peak retained engine sizes of 8,600 bytes for original, 8,882 for new, 43,678 for all-lengths JPS and 82,796 for stock D* Lite. Largest traced per-call allocations for original/new were 19,529/25,601 bytes. Deep-size accounting omits some closures and allocator overhead; RSS includes the interpreter. Snapshot block counts are net live blocks, not all transient allocations. GC callback observations occur under tracing. Instrumented times do not feed latency rankings. CPU stress used the same pinned x86 core with and without a competing process; the new pooled median rose from 0.196 to 0.238 ms. Independent verification and common world generation are outside the timed planner boundary. Profiling and offline geometry are sampled and not complete telemetry for every individual timed request.

ROS planner choice certified_direct uses the existing full-map diff adapter. Tests verified unknown-cell blocking, reuse after compatible updates and the diagonal-flank fallback. The bridge handles axis-aligned maps and frame/resolution/origin changes. Standard Nav2, Gazebo, ROS Humble and onboard hardware were unavailable in this environment. No callback timing, physical safety, hard real-time, or patent novelty claim follows. No public release or push.
