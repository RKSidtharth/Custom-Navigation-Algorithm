"""Aggregate Day 2 CSVs and render the experiment figures."""

import argparse
from collections import Counter, defaultdict
import csv
import json
from pathlib import Path
from statistics import mean, median, stdev

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

METRICS = ("time_s", "expanded", "generated", "open_peak", "path_cost", "traced_peak_bytes",
           "grid_step_calls", "queue_push_calls", "queue_pop_calls", "stale_pops",
           "off_path_pops", "visibility_seconds", "collision_seconds", "sample_calls",
           "nearest_seconds", "radius_scan_seconds", "tree_vertices", "rewire_calls",
           "heuristic_mean_slack", "update_vertex_calls", "unchanged_finite_labels")


def summarize(values):
    """Report descriptive statistics and a seeded percentile bootstrap for n >= 10."""
    ci = (None, None)
    if len(values) >= 10:
        rng = np.random.default_rng(1701)
        boot = rng.choice(values, size=(2000, len(values)), replace=True).mean(axis=1)
        ci = tuple(float(x) for x in np.quantile(boot, [.025, .975]))
    return dict(n=len(values), mean=mean(values), median=median(values),
                sample_sd=stdev(values) if len(values) > 1 else None,
                minimum=min(values), maximum=max(values), mean_ci_low=ci[0], mean_ci_high=ci[1])


def aggregate(rows):
    groups = defaultdict(list)
    pairs = defaultdict(dict)
    for row in rows:
        key = tuple(row[field] for field in
                    ("suite", "scenario", "size", "nominal_density", "budget", "changed_cells"))
        if row["suite"] in ("density", "sampling"):
            pairs[key][row["seed"], row["algorithm"]] = row
        groups[key + (row["algorithm"],)].append(row)
    for key, group in sorted(groups.items()):
        n = len(group)
        success_rate = sum(r["success"] == "True" for r in group) / n
        for metric in METRICS:
            values = [float(r[metric]) for r in group if r.get(metric)]
            if values:
                yield (*key, metric, success_rate, summarize(values))
        reference = {"density": "astar", "sampling": "rrt"}.get(key[0])
        if reference is None or key[-1] == reference:
            continue
        matched = []
        for row in group:
            other = pairs[key[:-1]].get((row["seed"], reference))
            if other and row["success"] == other["success"] == "True":
                matched.append((row, other))
        if matched:
            time_delta = [float(row["time_s"]) - float(other["time_s"])
                          for row, other in matched]
            ratios = [float(row["time_s"]) / float(other["time_s"]) for row, other in matched]
            cost_delta = [float(row["path_cost"]) - float(other["path_cost"])
                          for row, other in matched]
            yield (*key, f"paired_time_delta_vs_{reference}_s", success_rate, summarize(time_delta))
            yield (*key, f"paired_time_ratio_vs_{reference}", success_rate, summarize(ratios))
            yield (*key, f"paired_cost_delta_vs_{reference}", success_rate, summarize(cost_delta))


def plot(rows, directory):
    scale = [r for r in rows if r["suite"] == "scale"]
    if scale:
        fig, axes = plt.subplots(2, 2, figsize=(10, 7), layout="constrained")
        for axis, metric, label in zip(axes.flat,
            ("time_s", "expanded", "traced_peak_bytes", "grid_step_calls"),
            ("Unprofiled seconds", "Expanded states", "Python allocation peak (bytes)", "Grid step calls")):
            for name in ("astar", "jps"):
                points = sorted((int(r["size"]), float(r[metric])) for r in scale
                                if r["algorithm"] == name and r[metric])
                if points:
                    axis.loglog(*zip(*points), "o-", label=name)
            axis.set(xlabel="Square map side (cells)", ylabel=label)
            axis.legend()
        fig.savefig(directory / "scalability.png", dpi=150)
        plt.close(fig)
    fig, axes = plt.subplots(2, 3, figsize=(13, 8), layout="constrained")
    sampling = [r for r in rows if r["suite"] == "sampling"]
    for name in sorted({r["algorithm"] for r in sampling}):
        subset = [r for r in sampling if r["algorithm"] == name]
        axes[0,0].scatter([float(r["time_s"]) for r in subset if r["path_cost"]],
                          [float(r["path_cost"]) for r in subset if r["path_cost"]], s=14, label=name)
        axes[1,0].scatter([float(r["nearest_seconds"]) for r in subset if r["collision_seconds"]
                           and r["nearest_seconds"]],
                          [float(r["collision_seconds"]) for r in subset if r["collision_seconds"]
                           and r["nearest_seconds"]], s=14, label=name)
    density = [r for r in rows if r["suite"] == "density" and r["success"] == "True"]
    for name in sorted({r["algorithm"] for r in density}):
        axes[0,1].hist([int(r["queue_push_calls"]) for r in density
                        if r["algorithm"] == name and r["queue_push_calls"]],
                       bins=15, histtype="step", label=name)
    structure = [r for r in rows if r["suite"] == "structure"]
    for name in ("astar", "greedy"):
        subset = [r for r in structure if r["algorithm"] == name and r["heuristic_mean_slack"]]
        axes[0,2].scatter([float(r["heuristic_mean_slack"]) for r in subset],
                          [int(r["expanded"]) for r in subset], label=name)
    dynamic = [r for r in rows if r["suite"] == "dynamic" and r["scenario"] == "insert"]
    for name in ("astar", "dstar_lite"):
        subset = [r for r in dynamic if r["algorithm"] == name]
        axes[1,1].scatter([int(r["changed_cells"]) for r in subset],
                          [float(r["time_s"]) + float(r["change_s"] or 0) for r in subset], label=name)
    groups = defaultdict(list)
    for r in structure:
        groups[r["scenario"], r["algorithm"]].append(float(r["time_s"]))
    for name in ("astar", "jps", "theta_star"):
        xs = sorted(s for s, n in groups if n == name)
        axes[1,2].plot(xs, [median(groups[s, name]) for s in xs], "o-", label=name)
    for axis, x, y in zip(axes.flat,
        ("Seconds", "Queue pushes", "Mean heuristic slack", "Nearest-query seconds",
         "Changed cells", "Scenario"),
        ("Path cost", "Profiled queries", "Expanded states", "Collision seconds",
         "Seconds including D* Lite updates", "Median seconds")):
        axis.set(xlabel=x, ylabel=y)
        if axis.get_legend_handles_labels()[0]:
            axis.legend(fontsize="small")
    axes[1,2].tick_params(axis="x", rotation=35)
    fig.savefig(directory / "operations.png", dpi=150)
    plt.close(fig)
    traces = directory / "structure_traces.jsonl"
    if traces.exists():
        fig, axes = plt.subplots(1, 3, figsize=(11, 4), layout="constrained")
        by_algorithm = {}
        for line in traces.read_text().splitlines():
            entry = json.loads(line)
            if entry["scenario"] == "u_shape":
                by_algorithm[entry["algorithm"]] = entry["cells"]
        from benchmarks.day2 import grid_case
        grid, start, goal = grid_case("u_shape", 100, 0)
        for axis, name in zip(axes, ("dijkstra", "astar", "jps")):
            counts = np.zeros(grid.shape)
            for cell, count in Counter(map(tuple, by_algorithm.get(name, ()))).items():
                counts[cell] = count
            axis.imshow(grid._occupancy, cmap="Greys", interpolation="nearest")
            axis.imshow(np.ma.masked_equal(counts, 0), cmap="autumn", alpha=.8,
                        interpolation="nearest", vmin=1, vmax=max(2, counts.max()))
            axis.scatter([start[1], goal[1]], [start[0], goal[0]], c=["green", "blue"], s=25)
            axis.set_title(f"{name} queue pops")
        fig.savefig(directory / "search_heatmap.png", dpi=150)
        plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    rows = []
    for suite in ("density", "structure", "scale", "sampling", "dynamic", "repair_profile"):
        path = args.directory / f"{suite}.csv"
        if path.exists():
            with path.open() as handle:
                rows.extend(csv.DictReader(handle))
    with (args.directory / "summary.csv").open("w", newline="") as handle:
        writer = csv.writer(handle, lineterminator="\n")
        writer.writerow(("suite", "scenario", "size", "density", "budget", "changed_cells",
                         "algorithm", "metric", "success_rate", "n", "mean", "median", "sample_sd",
                         "minimum", "maximum", "mean_ci_low", "mean_ci_high"))
        for *key, values in aggregate(rows):
            writer.writerow((*key, *values.values()))
    plot(rows, args.directory)


if __name__ == "__main__":
    main()
