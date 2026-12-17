# Phase 2 • Hybrid navigation

![Computed paths](gate.png)

The hybrid combines Phase 1 route reuse and local repair with indexed Jump Point Search. A cardinal scan stops at a goal, obstacle or forced neighbor. NumPy identifies the stopping positions along a directed row or column. Binary search retrieves the first one ahead. Each edit evicts both directions of the affected row and column and their immediate neighbors, since a forced neighbor depends on the adjacent lines. The cache holds up to 512 directed lines by default. Memory per line scales with obstacle count.

A clear endpoint rectangle still gives a direct path. Otherwise an optional diagonal-first probe can prove optimality by reaching the octile lower bound. After failure the planner skips 1 to 16 probes based on the ratio of measured probe time to search time. This is a heuristic. It never changes edge costs or relaxes collision checks. Use feedback=False to disable speculative probes. All updates must go through set_obstacle.

## Run from the project root

```bash
python -m pip install -e '.[dev,analysis]'
python -m pytest -q
python -m experiments.phase2.validate > experiments/phase2/validation.txt
python -m experiments.phase2.mixed
python -m experiments.phase2.bench
python -m experiments.phase2.report
python -m experiments.phase2.plot
```

Benchmark commands replace the raw CSVs. Keep assertions enabled. The [report](Phase2-results.txt) compares the hybrid, hybrid without speculative probes, Phase 1 and AdaptivePlanner with min_length=0. The planner mode jps in hybrid rows denotes indexed JPS.

[Mixed trials](mixed.csv) cover 12 new seeds across eight 25×25 families, with seven requests including opening, blocking and moving the start. [Larger trials](requests.csv) use three seeds per size and two corridor settings. Each has a five-row cleared lane, with an extra fixed blockage in one setting. A single obstacle crosses the lane with randomized sideways drift over five snapshots. SciPy Dijkstra independently checks these larger paths with diagonal clearance enforced. The smaller trials use the existing oracle. Each timed sequence includes initialization, edits and planning, excluding oracle and map generation. Method order is shuffled. Timings are single runs per sequence, not real-time guarantees.

The hybrid beat all_lengths in each aggregate. No speculative probe succeeded in the timed workloads. Disabling probes was faster on 250 and 500 in this run. Repeat on broader, less structured maps before changing the default. These snapshots test replanning, not prediction or collision avoidance between updates.

## Optional ROS 2 and Gazebo example

The existing ROS 2 node now accepts planner:=hybrid. With a sourced ROS 2 environment and the Python dependencies installed, run from the repository root.

```bash
export PYTHONPATH="$PWD:$PYTHONPATH"
colcon build --packages-select adaptive_navigation_ros2
source install/setup.bash
ros2 run adaptive_navigation_ros2 grid_planner --ros-args -p planner:=hybrid
```

In separate terminals with ROS 2 sourced, run each command from the project root.

```bash
python3 -m experiments.phase2.demo --publish
ros2 topic echo /plan
ign gazebo experiments/phase2/lane.sdf
```

The publisher sends the closed-gate occupancy grid and repeatedly sends start and goal. The SDF shows the same static wall in Gazebo. Both use a one-meter cell size. The two examples share geometry only. There is no live sensor bridge or velocity controller. ROS 2 and Gazebo were unavailable on the test host. The map adapter was unit tested and the SDF parsed. No hardware was used.
