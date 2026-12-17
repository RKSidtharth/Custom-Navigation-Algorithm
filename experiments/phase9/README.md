# Phase 9 • Raw LiDAR perception and online mapping

![Truth versus perception](LiDAR-replay.gif)

[Report](Phase9-results.txt) · [Perception code](../../algorithms/physics/perception.hpp) · [Standalone tracker](stream.cpp) · [Familiar trials](familiar.csv) · [Unseen trials](unseen.csv)

## What changed

All three modes use the Phase 8 timed fixed switch, cautious for 36 seconds and standard afterward, with Phase 7 filtering. The labeled reference retains the simulator IDs and shelf map. The raw_map controller knows the shelf map but must detect and track moving objects. The raw_unknown controller also builds its own shelf map and route. It knows the exterior boundary, grid alignment, start and goal. The raw controllers receive no object identities or count. The synthetic sensor and separate offline scorer have access to truth.

The raw pipeline accepts a timestamp, estimated acquisition pose and 72 LiDAR ranges. It converts measurements to Cartesian points, removes known wall returns and clusters remaining points with DBSCAN (0.65 m radius, two points including the point itself). A singleton is noise. Candidate centers use the known 0.35 m disc radius. Hungarian assignment pairs detections with predicted positions, allowing unmatched tracks and detections. An alpha-beta filter estimates velocity. Unmatched tracks are retained for up to 1.5 seconds. IDs are temporary track identifiers, not semantic labels.

With an unknown interior, free rays and returns consistent with half-integer shelf faces update a bounded evidence grid. Long straight faces are suppressed before clustering. A monotone grid planner updates the route when an occupancy threshold changes. It treats unseen cells as traversable and heavily penalizes occupied cells. Local control checks the inferred walls and predicted tracks. A separate dynamic layer projects tracks one second ahead for visualization. It is a decaying score, not a calibrated probability. The controller uses continuous track coordinates for its motion checks.

## Results and limits

On the four Phase 8 held-out layouts, raw_map and the labeled reference both arrived in 2,211 of 2,400 trials. Raw_map recorded 42 contacts versus 36. The unknown-interior controller reached 2,141 goals, timed out 221 times and had 38 contacts. This last comparison changes both perception and global routing. It does not isolate a single cause. No production default was changed.

The scorer considers objects with at least two surviving beams in a received scan. Only newly updated tracks are counted as detections. Predicted-only tracks during a gap are excluded. One-to-one scoring uses a 0.55 m gate at the scan timestamp. Metrics are pooled across frames on each controller's own trajectory. Reacquisition counts only objects matched again within six ticks after an intervening scan with zero returns. This excludes longer and never-recovered gaps. Zero returns can result from occlusion, dropout or range. Shelf recall includes every interior shelf cell, even hidden backs and interiors. The replay shows a single successful trial, not the average outcome.

The 12 familiar layouts and four held-out layouts reuse Phase 8 seeds. Their results are paired by seed. Bootstrap intervals use 20,000 paired resamples and do not measure generalization beyond these layouts. Development used 240 different seeds. The earlier development_048.csv and development_065.csv are historical comparisons before the long-face filter. This research assumes aligned shelves, circular objects, a rectangular boundary, synthetic localization fixes and an estimated pose. It does not establish arbitrary-environment SLAM, physical LiDAR operation or robot safety.

## Replay from raw measurements

Run from the repository root with a C++17 compiler. No scene file or obstacle metadata is required by this executable.

```bash
d=experiments/phase9
g++ -std=c++17 -O2 "$d/stream.cpp" -o /tmp/navigation-tracker
/tmp/navigation-tracker < "$d/logs/97001_ranges.csv" > /tmp/tracks.csv
```

Each headerless input row contains time in seconds, estimated x and y in meters, estimated yaw in radians and 72 ranges in meters. Beam zero points forward and angles increase in 5 degree steps in the row-down coordinate system. A dropped beam is -1. The maximum range is 7 meters. The output lists time, generated ID, estimated x/y, velocity x/y and last observation time for each active track.

Four unknown-interior logs cover an arrival (97001), timeout (97002), moving contact (97040) and shelf contact (97921). The state logs are for visualization only. Each row contains time, true x/y/yaw, estimated x/y, latest received scan tick, 345 static evidence values, 345 dynamic scores and zero or more groups of track ID, predicted x/y and last seen time.

## Full reproduction

From the root in a Python 3.10+ virtual environment with GCC, OpenMP, Pillow and DejaVu Sans installed, run the following. This replaces the generated tables, cache, logs and GIF.

```bash
python -m pip install -e '.[dev,analysis]' Pillow
bash experiments/phase9/reproduce.sh
```

The benchmark uses seven threads. Exact reference checks may depend on the C++ standard library and floating-point environment. Tests include 1,000 small assignment problems against brute force, replay without labels, malformed input, track expiry, recovery, map clearing and route updates.
