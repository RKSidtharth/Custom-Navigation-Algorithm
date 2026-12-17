# Phase 8 • Offline reinforcement learning for controller selection

![Matched warehouse comparison](Phase8-comparison.png)

[Report](Phase8-results.txt) · [Policy](policy.txt) · [Action values](q_values.csv) · [Training code](learn.py) · [C++ selector](../../algorithms/physics/selector.hpp)

## Finding

On 2,400 runs in four new warehouse layouts, the learned selector used from the start had 263 contacts and 1,979 arrivals. Cautious MPC had 39 contacts and 2,109 arrivals. Holding cautious control for 36 seconds before allowing learned changes raised arrivals to 2,205 with 37 contacts. The same schedule with a fixed switch to standard MPC reached 2,211 with 36 contacts. Timing explains the strongest gain in these data. There is no demonstrated advantage for learned selection over that simple schedule. All Phase 8 variants remain experimental.

## What the policy controls

The rover follows a Phase 2 global route with Phase 6 nonlinear predictive control, Phase 7 sensor fusion and a separate Phase 7 motion filter. Every two seconds the selector chooses a profile for the next eight 250 ms commands. The three forward speed caps before filtering are 1.15, 0.80 and 0.52 m/s. The moderate and cautious profiles increase the soft clearance target by 0.13 and 0.25 m. Pure pursuit uses the same fusion and downstream filter. The filter can override requested speed or invoke an emergency fallback. The model cannot disable it. Filter constraints are based on a finite forecast set and contacts remain possible.

The 144 discrete contexts combine three delay levels, four risk categories, two shelf clearance categories, two motion categories and three route stages. Risk uses projected closest approach over two seconds, or a stale scan indicator. In order from slowest-changing to fastest-changing table index, the dimensions are delay, risk, tight space, moving, stage. The policy reads no seed, final outcome, hidden obstacle position or layout ID. Timing in the late variants comes from the simulation clock. The selector changes speed and clearance, without learning steering or a new global route.

## Learning and evaluation

- **Training** uses seeds 80000–91999 on 12 shelf layouts. Uniform exploration yielded 212,601 transitions including 826 episodes ending in contact. The transition file records estimated horizontal progress, action, next context and outcome. A terminal state has next index -1.
- **Fitted Q iteration** uses reward equal to estimated progress minus 0.4 per decision. Arrival adds 8, timeout subtracts 15 and contact subtracts the candidate penalty. Future values are discounted by 0.96. Estimates are shrunk toward the pooled state target with weight 30. If any action has fewer than 15 visits the table uses the standard profile. This fallback is not a safety guarantee.
- **Validation** uses 1,200 disjoint seeds 92000–93199. Candidate contact penalties were 30, 100 and 250. Utility is arrivals minus twice the contact count minus 0.003 times total simulated seconds. Penalty 30 and the cautious fixed comparator won their respective validation comparisons. The late variants were added after the initial validation results. Their 36-second threshold was fixed before reading the test outcomes.
- **Evaluation** uses 2,400 fresh seeds 94000–96399 on familiar layouts and 2,400 seeds 97000–99399 on four additional layouts. All seven methods use matched cases. The late variants start cautiously and switch at 36 seconds to learned or standard control. The deadline is 60 seconds including three seconds of goal dwell. Median times use cases completed by every method. Paired intervals resample seeds 20,000 times, conditional on the tested layouts.

Traffic count, lane, speed, crossing time, speed change, scan delay and noise vary. Approximately one fifth of episodes include injected localization and scan failures. The simulator still assumes known obstacle identities, synthetic localization and monotone warehouse routes. The new layouts share the same generator and shelf dimensions. This experiment does not establish performance in other buildings or on a physical rover. No live ROS 2 or Gazebo trial was performed.

## Reproduce

From the repository root in a Python 3.10+ virtual environment with GCC, C++17 and OpenMP available, run the following. The script uses seven workers and replaces Phase 8 measurements and models.

```bash
python -m pip install -e '.[dev,analysis]'
bash experiments/phase8/reproduce.sh
```

The archive includes all [training transitions](transitions.csv), [validation scores](selection.csv), [familiar results](familiar.csv), [unseen results](unseen.csv), [late familiar results](late_familiar.csv) and [late unseen results](late_unseen.csv). The generated scene cache is rebuilt by prepare.py. The model is a text table of 144 integer actions. Codes 0, 1 and 2 select standard, moderate and cautious. To evaluate the stored model without fitting it again, use the following commands from the root.

```bash
python -m experiments.phase8.prepare
d=experiments/phase8
g++ -std=c++17 -O3 -fopenmp "$d/run.cpp" -o /tmp/warehouse8
/tmp/warehouse8 "$d/scenes.dat" 97000 97010 "$d/policy.txt"
/tmp/warehouse8 "$d/scenes.dat" 97000 97010 "$d/policy.txt" --late
```
