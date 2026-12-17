#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
d=experiments/phase9
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
python -m experiments.phase8.prepare
g++ -std=c++17 -O3 -Wall -Wextra -fopenmp "$d/run.cpp" -o "$tmp/bench"
g++ -std=c++17 -O2 "$d/stream.cpp" -o "$tmp/tracker"
run_cases() {
    "$tmp/bench" experiments/phase8/scenes.dat "$@"
}
run_cases 80000 80240 > "$d/development.csv"
run_cases 94000 96400 > "$d/familiar.csv"
run_cases 97000 99400 > "$d/unseen.csv"
mkdir -p "$d/logs"
for seed in 97001 97002 97040 97921
do
    run_cases "$seed" "$((seed+1))" "$d/logs/"
    "$tmp/tracker" < "$d/logs/${seed}_ranges.csv" > "$d/logs/${seed}_tracks.csv"
done
python -m experiments.phase9.report > "$d/Phase9-results.txt"
python -m experiments.phase9.render
python -m pytest -q
