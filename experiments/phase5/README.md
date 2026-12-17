# Phase 5 • Warehouse navigation

![Example of recovery](warehouse.png)

[Interactive replay](Warehouse-replay.html) · [Report](Phase5-results.txt) · [Paired trials](runs.csv) · [Additional comparison](cautious.csv) · [Verification](validation.txt)

Download the HTML and open it locally. Five handpicked examples include recovery, moving and stationary contact, timeout and intermittent sensing. The viewer draws simulated ground truth. At contact it freezes at the end of the corresponding tick, so between-tick overlap may no longer be visible. The playback logic was tested with mock browser objects. Live browser rendering was unavailable.

## Controller

The [navigator](../../algorithms/adaptive/evasive.py) uses the Phase 2 hybrid planner and its Phase 1 route logic, Phase 3 swept-disc clearance and Phase 4 Kalman tracker. The Phase 4 straight-line braking supervisor is not used. A discrete model predictive controller evaluates a limited set of three-tick command sequences, applies the first action and replans every tick. It scores proximity under constant velocity forecasts, progress toward a waypoint, distance to the global route, reversing and turning. Penalties for forecast contact are finite, so the chosen action can still collide.

The differential-drive kinematic model uses a 0.6 m wheel separation and one-second commands. F and S advance 1 or 0.5 m. B reverses 0.5 m. L and R spin 90 degrees in place. W holds. Commands do not model motor lag, acceleration limits, wheel slip or curved turns. Half-cell movement stays on axial edges. An obstacle track older than three ticks causes a hold until data return. The robot can be struck while waiting.

After six ticks without improving the best straight-line distance to goal, the integrated controller attempts recovery at the next integer cell. It temporarily excludes a waypoint where possible, plans again and restores the map. The reroute count measures successful planning calls, not necessarily distinct paths. Stalls can include legitimate waiting. Sensor recovery counts subsequent translation after a stale hold.

## Experiment

5,100 seeds from 50000 to 55099 each run three policies on matched observations. Three 15 by 23 warehouse layouts vary shelf offsets. Two to four crossing obstacles follow separate aisles, with speed changes or reversals and positions clipped at aisle ends. Observations have known identity, Gaussian noise of 0.04 or 0.12 m per coordinate, zero to two ticks of lag, random missing samples and occasional four-tick outages. The robot and obstacle radii are 0.38 and 0.35 m. The simulator checks the entire relative motion segment. Contacts during rotations count as stationary. Arrival requires three additional stationary ticks within the 60-tick limit.

- Restricted uses a 1.5 standard deviation margin and can steer but cannot reverse or request stall recovery.
- Cautious uses 2.5 standard deviations and a stronger near-term penalty, still without reverse or route recovery.
- Integrated keeps cautious scoring and adds reverse commands and global recovery.

The integrated controller achieved 63 more arrivals than cautious. Moving contacts rose from 132 to 141, stationary contacts fell from 79 to 39, and timeouts fell from 141 to 109. The joint recovery features cannot be credited individually from this comparison. The earlier phases used different tasks. These results do not establish hardware safety or performance in ROS 2 or Gazebo.

## Reproduce

From the project root, with Python assertions enabled, run the following. The two benchmarks replace their CSVs and use seven worker processes each.

```bash
python -m pip install -e '.[dev,analysis]'
python -m pytest -q
python -m experiments.phase5.bench
python -m experiments.phase5.ablate
python -m experiments.phase5.report
python -m experiments.phase5.verify
python -m experiments.phase5.view
python -m experiments.phase5.plot
```

The independent geometry checks replay every seventeenth seed for all three methods. They reconstruct motion from wheel velocities, check shelf clearance and compare closest approach against a triangle-area calculation. Paired bootstrap intervals use 10,000 draws of the within-seed arrival difference. They describe sampling variability for the tested synthetic distribution.
