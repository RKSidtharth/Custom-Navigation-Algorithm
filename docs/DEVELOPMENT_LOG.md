# Development log

## Day 1

- Initialized a local repository and established the grid model, shared
  priority queue, metrics and result contract.
- Implemented and cross-checked the baseline grid planners.
- Added strict JPS, Basic Theta*, D* Lite, RRT and RRT*. Checked seeded
  references, both obstacle update directions and continuous tree edges.
- Added seeded environment generation, executable examples, a static
  preview and CSV smoke measurements. Verified 77 tests and 11 smoke
  workloads.
- The unauthenticated GitHub API check returned HTTP 404 for the target.
  GitHub CLI has no login. Prepared the local history for publishing
  once the owner can authenticate.

## Day 2

- Audited the nine Day 1 planners. Added comparative path validation and
  focused measurements of JPS scans, frontier activity, visibility,
  sampled-tree queries and incremental replanning.
- Passed 79 pytest tests and 11 smoke workloads. The Day 2 profiler and
  runner were checkpointed at commit `34be687`.
- The GitHub CLI session is signed out and the unauthenticated repository
  API query returned HTTP 404. The Day 2 commits are preserved locally.

## Private research review, 9 December 2026

Added a Dijkstra-referenced holdout, independent exhaustive 3×3 oracle, cache ablations, published-method adaptation, footprint fixtures, scaling stress, and technical review.

## D* Lite competition checkpoint

Added a route-certificate policy with JPS fallback, A* and guarded D* Lite controls, independent dynamic oracle, byte audit, ROS occupancy differencing and held-out motion tests.
