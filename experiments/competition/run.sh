#!/bin/bash
set -eu
cd "$(dirname "$0")/../.."
for round in 1 2; do
 methods=(dstar jps cert all_lengths astar original cert_astar cert_disabled)
 if [[ "$round" == 2 ]]; then methods=(cert_disabled cert_astar original astar all_lengths cert jps dstar); fi
 for name in "${methods[@]}"; do
  .venv/bin/python -m experiments.competition.suite "$name" "experiments/competition/run_${round}_${name}.csv"
 done
done
