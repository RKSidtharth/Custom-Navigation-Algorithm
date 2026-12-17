#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
d=experiments/phase7
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
python -m experiments.phase6.prepare
python -m experiments.phase7.prepare
g++ -std=c++17 -O3 -Wall -Wextra -fopenmp "$d/run.cpp" -o "$tmp/controller"
simulate() {
    "$tmp/controller" "$d/scenes.dat" "$@"
}
simulate 0 100 > "$d/development.csv"
simulate 50000 55100 > "$d/matched.csv"
simulate 70000 73000 > "$d/stress.csv"
simulate 60000 63000 --scheduled > "$d/holdout.csv"
mkdir -p "$d/logs"
for seed in 70229 70055 51389 50162
do
    simulate "$seed" "$((seed+1))" "$d/logs/"
done
python -m experiments.phase7.delay "$tmp/controller"
python -m experiments.phase7.report > "$d/Phase7-results.txt"
python -m experiments.phase7.plot
python -m pytest -q
