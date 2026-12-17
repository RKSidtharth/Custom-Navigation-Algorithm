#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
d=experiments/phase6
build=$(mktemp -d)
trap 'rm -rf "$build"' EXIT
python -m experiments.phase6.prepare
g++ -std=c++17 -Wall -Wextra -O3 -fopenmp "$d/run.cpp" -o "$build/rover"
"$build/rover" "$d/scenes.dat" 50000 55100 > "$build/results.csv"
mv "$build/results.csv" "$d/results.csv"
mkdir -p "$d/logs"
for seed in 50012 50036 50084 51389
do
    "$build/rover" "$d/scenes.dat" "$seed" "$((seed+1))" "$d/logs/"
done
python -m experiments.phase6.delay "$build/rover"
python -m experiments.phase6.report > "$d/Phase6-results.txt"
python -m experiments.phase6.playback world
python -m experiments.phase6.render
python -m pytest -q
