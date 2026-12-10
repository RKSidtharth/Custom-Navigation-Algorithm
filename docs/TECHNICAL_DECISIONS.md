# Technical decisions

- Use a common immutable result for planning and benchmarking. Sampling
  results include tree edges for collision validation and visualization.
- Share the minimum-cost heap loop between Dijkstra, A* and JPS while
  retaining each planner's own heuristic and successor model.
- Apply the JPS pruning rules for strict diagonal clearance. This keeps
  the comparison aligned with the Dijkstra reference.
- Use balanced potentials in bidirectional A* so termination follows a
  lower bound from the two frontiers.
- Keep D* Lite state across map updates. Each instance owns an occupancy
  copy so repairs track every graph mutation.
- Use exact integer boundary traversal for grid visibility and closed
  rectangle clipping for continuous edges. Current models use point robots.
- Use linear nearest-neighbor scans to establish a simple baseline for
  Day 2 profiling. Record tree sizes and segment-check counts.

## Day 2

- Keep plain runtime, profiler timings and traced-memory runs separate.
  Treat cumulative component timings as nested measurements.
- Keep the Day 1 CSV immutable and preserve every Day 2 outcome in a
  separate results directory.
- Separate grid, any-angle, continuous and incremental workloads by
  objective and compare equivalent endpoints and movement semantics.
- Carry forward a testable research direction while retaining JPS+ and
  block-based online JPS as required comparisons.

## Private research review, 9 December 2026

Evaluate min_length=0 as a separate configuration. Keep the original default for reproducibility. Prioritize equal-byte comparison with published alternatives and embedded map-update workloads.

## D* Lite competition checkpoint

Keep original ray-cache policies intact. Reuse one suffix only when optimality follows from monotone graph changes and edge validation. Record trace choice as a potential confound.
