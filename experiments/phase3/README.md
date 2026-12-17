# Phase 3 • Predictive crossing experiments

![Two planning strategies at a crossing](crossing.gif)

The replay zooms into ticks 28–42 of seed 6004. The snapshot run freezes at its first detected contact tick. The predictive robot already spent four ticks waiting earlier on the approach.

## Use the planner

```python
from algorithms.adaptive.predictive import PredictivePlanner, Track
from core.grid_map import GridMap

planner = PredictivePlanner(GridMap([[0,0,0]]))
track = Track.observe((-2,1), (-1,1))
route = planner.plan((0,0), (0,2), [track], heading=0, horizon=8)
print(route.actions if route else "No route within limits")
```

The experimental planner operates alongside the Phase 2 planner. It has its own state and movement model. Positions are (row, column), cell centers have integer coordinates and headings 0–3 are east, south, west and north. One tick permits one forward cell, a stationary 90 degree left or right turn, or a wait. A circular footprint has radius 0.38 cells by default. Static obstacles are closed unit squares. Recreate the planner when the static grid changes.

A* searches position, heading and tick. Its lower bound counts Manhattan distance and the minimum turns in empty space. The objective adds tick count, 0.25 times effort and 0.5 times proximity penalty. Forward, turn and wait effort are 1, 0.45 and 0.08. These are illustrative weights, not measured electrical energy. For each action the penalty is the squared positive part of one minus the minimum predicted surface gap. It is not a collision probability.

Tracks use two exact observations one tick apart and constant velocity extrapolation. Projecting relative motion onto the closest point of each tick checks for between-sample contact. Arrival ends evaluation with no dwell requirement. None covers infeasible requests and exhausted search limits. No plan is a failed run. The simulation stops immediately and does not establish whether a stationary robot would remain clear.

## Reproduce

From the repository root, keep Python assertions enabled. Commands overwrite benchmark outputs.

```bash
python -m pip install -e '.[dev,analysis]'
python -m pytest -q
python -m experiments.phase3.check > experiments/phase3/validation.txt
python -m experiments.phase3.bench
python -m experiments.phase3.report
python -m experiments.phase3.replay
```

[Results](Phase3-results.txt) • [Standard trials](trials.csv) • [Acceleration stress test](burst.csv) • [Planner](../../algorithms/adaptive/predictive.py)

Each seed runs three policies. Snapshot assumes the obstacle stays at its current position. Time-only predicts motion with no soft costs. Predictive adds effort and proximity costs. All check the next action at every tick and replan if it becomes invalid. Predictors also replan on observed velocity changes. Each search has 12,000 expansions and the remaining time until grid width plus 25 ticks. The simulator checks actual motion separately. Timing covers planning calls only.

The 240 standard scenarios use seeds 6000–6239 on 32, 64 and 100 cell square grids with a five-row lane, randomized crossing position, speed and timing, and a static detour in half. Half slow to one quarter speed three ticks before nominal crossing. Another 120 seeds (6300–6419) abruptly quadruple speed four ticks before nominal crossing. This structured design deliberately stresses one crossing. Results do not generalize to arbitrary environments. The 300 small-grid comparisons use an independent finite-horizon dynamic program to check minimum cost and reachability.

Among 169 standard scenarios completed by every policy, adding soft costs increased mean minimum gap from 0.507 to 0.826 cells relative to time-only, with a small increase in mean effort. No energy saving over time-only was established. Eight acceleration cases ended without a predictive route. Future work should model braking, velocity uncertainty, sensing delays and continued exposure during a stop. There was no live ROS 2, Gazebo or physical robot trial.
