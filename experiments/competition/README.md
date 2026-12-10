# Reproduce the D* Lite competition
Use the repository root and its .venv Python. Scripts use the standard library, NumPy, matplotlib, Linux scheduler affinity and /proc. Reuse results/day2 and experiments/benchmark only as historical comparisons. Keep old raw measurements when rerunning. A baseline Git ref snapshot/pre-dstar-competition preserves the earlier work.

1. Run python -m pytest -q. For the Gray-code exhaustive validation run python -m experiments.competition.check.
2. Run bash experiments/competition/run.sh. Then run python -m experiments.competition.suite guarded_dstar experiments/competition/run_1_guarded_dstar.csv and repeat with run_2_guarded_dstar.csv. Development data use the --dev flag.
3. Run python -m experiments.competition.primary. Repeat with --deferred and --dstar-motion for the two stronger comparator checks. Run primary_memory for a separate instrumented replay.
4. Run python -m experiments.competition.bytes_audit NAME for cert, dstar, original and all_lengths. Run the budget, locality, effort and quality modules. Memory and instrumentation runs should be separate from timing. CPU-pinned latency tests should run on an idle CPU.
5. Run python -m experiments.competition.report and python -m experiments.competition.postprocess. The reports and CSV summaries can be inspected without rerunning Python. budget.png shows observed eligible time versus measured byte envelope. Raw tables distinguish cumulative counters from per-request timing. No external simulation or hardware is required for these grid experiments.
