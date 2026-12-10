# Reproduce the private validation
Run from the repository root with its Python dependencies installed. In order:

    python -m pytest -q
    python -m experiments.benchmark.holdout
    python -m experiments.benchmark.profile
    python -m experiments.benchmark.analyse
    python -m experiments.benchmark.challenges
    python -m experiments.benchmark.prior_comparator
    python -m experiments.benchmark.large
    python -m experiments.benchmark.robot_grid
    python -m experiments.benchmark.repair

Each module contains fixed input configurations and writes the corresponding CSV or JSON beside the script. Run sequentially on an idle host for timing replication. holdout rebuilds each map for each planner; construction of the adaptive private copy is logged separately and included in report totals. Baseline map generation and validation are outside the timed section. No external downloads, online service, or ROS installation is required for these experiments. Keep previous raw data under version control before rerunning. For Day 2 baseline/sampling studies consult docs/DAY2_EXPERIMENTAL_METHODOLOGY.md.
