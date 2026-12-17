# Phase 4 • Uncertainty and braking at crossings

![Observed outcomes](outcomes.png)

[Controller](../../algorithms/adaptive/uncertain.py) · [Raw trials](trials.csv) · [Results](Phase4-results.txt) · [Numerical checks](validation.txt)

## Scope

This experiment adds a longitudinal speed supervisor for one already cleared straight segment. It runs separately from the Phase 3 grid planner. The new effort isolates the effect of position uncertainty while keeping the tracking and braking models fixed. Phase 3 used different motion, scenario and termination rules, so its arrival rates are not directly comparable.

One Kalman filter per known obstacle ID estimates horizontal and vertical position and velocity. Each axis has independent Gaussian position noise and a constant velocity model with independent acceleration innovations (standard deviation 0.065). Measurements are processed at acquisition time and forecast to the decision tick. The position covariance grows during missing samples. No association, occlusion geometry or unknown objects are modeled.

The three policies use the same predicted centers and add zero, one or two position standard deviations to the combined disc radii. The multiplier is an experimental buffer. It has no calibrated collision probability, particularly during reversals. The robot moves along positive x at y=0. For a one-second tick, speeds are 0, 0.5 or 1 m/s and acceleration magnitude is limited to 0.5 m/s². Each candidate must leave room to brake before the goal. The fastest acceptable command wins after checking the command, full braking trajectory and three stopped ticks against all tracks. The chord approximation adds |acceleration|/8 for each unit tick. When all candidates fail, the supervisor brakes as hard as allowed and reassesses next tick. It cannot swerve or reverse. Braking may still result in contact.

## Reproduce in the repository root

Use Python 3.10 or later with assertions enabled. The benchmark and plot commands overwrite their respective outputs.

```bash
python -m pip install -e '.[dev,analysis]'
python -m pytest -q
python -m experiments.phase4.verify
python -m experiments.phase4.bench
python -m experiments.phase4.report
python -m experiments.phase4.plot
```

Each of seeds 40000–41199 supplies identical obstacle paths and sensor samples to all three policies. Each run has a 24 m segment, two to five independently crossing discs, observation standard deviation 0.04, 0.12 or 0.22 m and fixed delay of zero to two ticks. After three initial measurements each reading has a 12% dropout probability. Filters receive eight warmup ticks. Obstacle speeds can stay constant, decrease, double or reverse. The robot and obstacles have radii 0.38 and 0.35 m.

The simulator evaluates true continuous separation within each tick, including at rest, by testing extrema of squared distance near possible contact. Far-away pairs use an endpoint shortcut for classification only. The verification script compares classifications against independent polynomial roots. A contact ends the trial. Arrival requires four additional stationary ticks at the goal. Trials time out after 65 ticks, including dwell. The time comparison uses only the 588 seeds completed by every policy. Ticks represent simulated time, not CPU performance.

## Interpretation

Two sigma produced the most arrivals, with 22 moving contacts, two stationary contacts and 12 timeouts. Relative to no padding, the median completion time on shared successes rose from 35 to 39 ticks. Sensor delay is a priority for follow-up. The two-tick group recorded 12 contacts among 393 trials versus two among 393 without delay. These groups use different seeds, so this is a descriptive comparison. Test the same trajectories at multiple delays before assigning causality.

## Optional ROS 2 and Ignition Gazebo replay

These are visual replays of computed tick poses. Neither backend supplies observations or drives a physical robot. No live simulator was available during development. The generated SDF and frame sequence were tested locally. Use a separate simulation environment. Seed 40008 demonstrates arrival, 40540 stationary contact and 40080 moving contact. For contact runs the last frame is the end of the contact tick and can miss the exact instant of overlap.

For ROS 2, source your environment with rclpy and visualization_msgs available. Set RViz fixed frame to map, add MarkerArray on /phase4_replay/markers, then run the following from the project root.

```bash
python3 -m experiments.phase4.replay ros --seed 40008
```

For Ignition Gazebo, generate the matching world and open it. Only use the dedicated phase4_replay world. The playback script updates visual model poses via the set_pose service.

```bash
python3 -m experiments.phase4.replay world --seed 40008
ign gazebo -r experiments/phase4/crossings.sdf
```

In another terminal from the same root, start playback.

```bash
python3 -m experiments.phase4.replay ign --seed 40008
```

Choose --method mean, one_sigma or two_sigma. Regenerate the world when changing seeds. The visual models have no collision geometry. Wall-clock playback rate depends on service latency. This is a research simulation with no hardware validation.
