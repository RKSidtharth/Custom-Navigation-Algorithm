# Bug tracker

| Status | Finding | Resolution |
| --- | --- | --- |
| Fixed | JPS direction calculation raised on NumPy boolean subtraction. | Normalize accepted grid endpoints and convert direction comparisons to Python integers. |
| Fixed | The seeded random success fixture used a disconnected map. | Keep the seed as a negative test and use a verified reachable seed for the positive test. |
| Open | GitHub publishing and remote verification are pending. | GitHub CLI authentication is required on an authorized machine. |
| Open | Ubuntu 22.04 remains a target environment. | Run the installation and verification suite on Ubuntu 22.04 in a subsequent checkpoint. |

No unresolved planner correctness failures appeared in the completed test
suite. Finite test coverage leaves additional dynamic and extreme numerical
cases to validate on Day 4.

## Day 2 observations

- JPS repeatedly scans overlapping rays in large open grids. Count actual
  step probes in performance comparisons.
- The benchmark records stale heap entries and active replacements.
  Floating-point ties remain a suspected contributor to churn. The data
  do not isolate this effect from genuine cost improvements.
- Static D* Lite runs and repair totals answer different questions.
  Keep obstruction updates separate from the subsequent repair and path
  extraction.

## Private research review, 9 December 2026

Integration gap: the ROS map callback resets cached state on every full map. Open research issues include cold regressions, cache memory accounting, lack of live navigation tests, and timing variance.

## D* Lite competition checkpoint

Known limits: broad near_path selection may choose a route cell; use locality.csv for strictly off-path adjacency. Closures/native bytes are incompletely captured by the allocation envelope. No live ROS callback timings.
