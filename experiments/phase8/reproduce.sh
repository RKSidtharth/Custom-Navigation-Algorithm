#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
d=experiments/phase8
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
python -m experiments.phase8.prepare
g++ -std=c++17 -O3 -Wall -Wextra -fopenmp "$d/run.cpp" -o "$tmp/nav"
"$tmp/nav" "$d/scenes.dat" 80000 92000 train > "$d/transitions.csv"
python -m experiments.phase8.learn "$tmp/nav"
"$tmp/nav" "$d/scenes.dat" 92000 93200 "$d/policy.txt" --late > "$d/late_validation.csv"
"$tmp/nav" "$d/scenes.dat" 94000 96400 "$d/policy.txt" --late > "$d/late_familiar.csv"
"$tmp/nav" "$d/scenes.dat" 97000 99400 "$d/policy.txt" --late > "$d/late_unseen.csv"
python -m experiments.phase8.report > "$d/Phase8-results.txt"
python -m experiments.phase8.plot
python -m pytest -q
