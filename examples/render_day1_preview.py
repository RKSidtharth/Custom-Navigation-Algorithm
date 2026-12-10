"""Render reproducible sample paths for the Day 1 report."""

import argparse
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import numpy as np

from algorithms.grid_search import astar, theta_star
from algorithms.sampling_based import rrt_star
from environments import continuous_generator, grid_generator


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("docs/day1_paths.png"))
    args = parser.parse_args()
    fig, axes = plt.subplots(1, 3, figsize=(12, 4), layout="constrained")
    fig.suptitle("Sample paths from the Day 1 navigation engine", fontsize=15)

    grid, start, goal = grid_generator.generate(
        "random", seed=0, width=24, height=16, start=(2, 1), goal=(13, 23),
    )
    cells = np.array([[not grid.free((r, c)) for c in range(grid.shape[1])]
                      for r in range(grid.shape[0])])
    for axis, planner, label in zip(axes, (astar, theta_star), ("A*", "Theta*")):
        planned = planner.plan(grid, start, goal)
        if not planned.success:
            raise RuntimeError(f"{label} preview failed: {planned.error}")
        axis.imshow(cells, cmap="Greys", vmin=0, vmax=1.25, interpolation="nearest")
        rows, cols = zip(*planned.path)
        axis.plot(cols, rows, color="#1462ad", linewidth=2.0)
        axis.scatter((cols[0], cols[-1]), (rows[0], rows[-1]),
                     c=("#008764", "#db512d"), s=38, zorder=3)
        axis.set_title(f"{label}  |  Cost {planned.path_cost:.2f}")
        axis.set(xlabel="Column", ylabel="Row")

    world, start, goal = continuous_generator.generate("multiple_routes")
    planned = rrt_star.plan(world, start, goal, seed=7, max_iterations=800)
    if not planned.success:
        raise RuntimeError(f"RRT* preview failed: {planned.error}")
    axis = axes[2]
    for obstacle in world.obstacles:
        axis.add_patch(Rectangle(
            (obstacle.xmin, obstacle.ymin),
            obstacle.xmax - obstacle.xmin, obstacle.ymax - obstacle.ymin, color="#2f3337",
        ))
    for a, b in planned.tree_edges:
        axis.plot((a[0], b[0]), (a[1], b[1]), color="#adcbe0", linewidth=0.25)
    xs, ys = zip(*planned.path)
    axis.plot(xs, ys, color="#1462ad", linewidth=2)
    axis.scatter((xs[0], xs[-1]), (ys[0], ys[-1]), c=("#008764", "#db512d"), s=38, zorder=3)
    axis.set_title(f"RRT*  |  Cost {planned.path_cost:.2f}")
    axis.set(xlim=(0, world.bounds.xmax), ylim=(0, world.bounds.ymax),
             xlabel="x", ylabel="y", aspect="equal")
    fig.text(.5, .02, "Green = start    Orange = goal    Blue = path", ha="center", color="#444")
    fig.savefig(args.output, dpi=150, bbox_inches="tight")


if __name__ == "__main__":
    main()
