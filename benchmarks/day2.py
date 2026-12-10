"""Day 2 experiments. Invoke as python -m benchmarks.day2 SUITE OUTPUT."""

import argparse
import csv
from dataclasses import asdict
from functools import partial
from heapq import heappop, heappush
import json
from math import inf, isclose
from pathlib import Path
import platform
from time import perf_counter

import numpy as np

from algorithms.grid_search.dstar_lite import DStarLite
from benchmarks.benchmark_runner import GRID_PLANNERS, SAMPLING_PLANNERS
from benchmarks.day2_profile import COMPONENTS, measure_memory, measure_profile
from core.collision_detection import line_of_sight
from core.geometry import grid_heuristic
from environments import continuous_generator, grid_generator


FIELDS = (
    "suite scenario seed size nominal_density obstacle_count start goal algorithm "
    "budget changed_cells change_s generation_s success error valid reference_cost "
    "labels_before labels_after unchanged_finite_labels "
    "path_cost path_length time_s profile_s expanded generated open_peak "
    "collision_checks visibility_checks tree_vertices traced_current_bytes traced_peak_bytes "
    "unique_popped_cells repeated_directional_pops off_path_pops stale_pops "
    "queue_replacements heap_compaction_discards peak_physical_heap collision_rejected "
    "visibility_rejected heuristic_sample_n heuristic_mean_slack heuristic_abs_tie_rate"
).split() + [f"{name}_{unit}" for name in COMPONENTS for unit in ("calls", "seconds")]


def remaining_costs(grid, goal):
    """Reference distances on the undirected grid, computed outside timed queries."""
    distances = {goal: 0.0}
    frontier = [(0.0, goal)]
    while frontier:
        cost, node = heappop(frontier)
        if cost != distances[node]:
            continue
        for neighbor, weight in grid.neighbors(node):
            new = cost + weight
            if new < distances.get(neighbor, inf):
                distances[neighbor] = new
                heappush(frontier, (new, neighbor))
    return distances


def grid_case(scenario, size, seed, density=None):
    if scenario == "u_shape":
        grid, _, _ = grid_generator.generate("empty", width=size, height=size)
        a, b = size // 4, 3 * size // 4
        for i in range(a, b + 1):
            for cell in ((i, a), (i, b), (a, i)):
                grid.set_obstacle(cell, True)
        return grid, (size // 2, size // 2), (size // 8, size // 2)
    start, goal = ((size // 10, size // 10), (size * 8 // 10, size * 8 // 10)
                   ) if scenario in ("random", "dense") else (None, None)
    return grid_generator.generate(scenario, width=size, height=size, seed=seed,
                                   density=density, start=start, goal=goal)


def valid_grid(grid, start, goal, result, any_angle):
    if not result.success:
        return None
    if result.path[0] != start or result.path[-1] != goal:
        return False
    if any_angle:
        return all(line_of_sight(grid, a, b) for a, b in zip(result.path, result.path[1:]))
    return all(b in dict(grid.neighbors(a)) for a, b in zip(result.path, result.path[1:]))


def measure(call, profile, memory):
    run = call()
    stats = run.statistics
    values = dict(success=run.success, error=run.error, path_cost=run.path_cost,
                  path_length=run.path_length, time_s=run.planning_time,
                  expanded=stats.nodes_expanded, generated=stats.nodes_generated,
                  open_peak=stats.max_open_size, collision_checks=stats.collision_checks,
                  visibility_checks=stats.line_of_sight_checks, tree_vertices=stats.tree_vertices)
    trace = []
    if profile:
        tick = perf_counter()
        profiled, metrics, trace = measure_profile(call)
        values["profile_s"] = perf_counter() - tick
        if profiled.path != run.path or profiled.path_cost != run.path_cost:
            raise RuntimeError("Profiling changed the result")
        values.update(metrics)
    if memory:
        memory_run, metrics = measure_memory(call)
        if memory_run.path != run.path:
            raise RuntimeError("Memory tracing changed the result")
        values.update(metrics)
    return run, values, trace


def grids(suite):
    if suite == "density":
        cases = [("random", 100, seed, density) for seed in range(30)
                 for density in (.05, .1, .2, .3, .4)]
        names = ("dijkstra", "astar", "bidirectional_astar", "jps", "greedy")
    elif suite == "scale":
        cases = [("empty", size, 0, None) for size in (100, 250, 500, 1000)]
        names = ("astar", "jps")
    else:
        cases = [(name, 100, seed, None) for seed in range(3) for name in
                 ("empty", "dense", "maze", "corridor", "multiple_routes", "u_shape", "dead_end")]
        names = tuple(GRID_PLANNERS)
    for scenario, size, seed, density in cases:
        tick = perf_counter()
        grid, start, goal = grid_case(scenario, size, seed, density)
        generation_s = perf_counter() - tick
        reference_planner = "astar" if suite == "scale" else "dijkstra"
        reference = GRID_PLANNERS[reference_planner](grid, start, goal)
        offline = remaining_costs(grid, goal) if suite == "structure" and seed == 0 else {}
        for name in names:
            call = partial(GRID_PLANNERS[name], grid, start, goal)
            profile = suite != "density" or seed in (0, 10, 20)
            run, metrics, trace = measure(call, profile, suite == "scale")
            valid = valid_grid(grid, start, goal, run, name == "theta_star")
            row = dict(suite=suite, scenario=scenario, seed=seed, size=size, nominal_density=density,
                       obstacle_count=int(np.count_nonzero(grid._occupancy)),
                       start=start, goal=goal, algorithm=name, generation_s=generation_s,
                       valid=valid, reference_cost=reference.path_cost, **metrics)
            if offline and name in ("astar", "greedy"):
                h = grid_heuristic(grid)
                samples = [(h(cell, goal), offline[cell]) for cell in dict.fromkeys(trace)
                           if cell in offline]
                if samples:
                    row.update(heuristic_sample_n=len(samples),
                               heuristic_mean_slack=sum(d - e for e, d in samples) / len(samples),
                               heuristic_abs_tie_rate=1 - len({round(e, 9) for e, _ in samples})
                               / len(samples))
            yield row, trace
            if valid is False or run.success != reference.success:
                raise RuntimeError(f"Grid correctness discrepancy: {row}")
            if name not in ("greedy", "theta_star") and run.success and not isclose(
                run.path_cost, reference.path_cost, rel_tol=1e-10
            ):
                raise RuntimeError(f"Grid cost discrepancy: {row}")


def sampling():
    for seed in range(12):
        for scenario in ("multiple_routes", "corridor", "blocked"):
            world, start, goal = continuous_generator.generate(scenario, seed=seed)
            for budget in (150, 600):
                for name, planner in SAMPLING_PLANNERS.items():
                    call = partial(planner, world, start, goal, seed=seed, max_iterations=budget)
                    run, metrics, _ = measure(call, seed < 4, False)
                    valid = None
                    if run.success:
                        valid = (run.path[0] == start and run.path[-1] == goal and
                                 all(world.edge_free(a, b) for a, b in zip(run.path, run.path[1:])))
                    yield dict(suite="sampling", scenario=scenario, seed=seed, size=12,
                               obstacle_count=len(world.obstacles), start=start, goal=goal,
                               algorithm=name, budget=budget, valid=valid, **metrics), []
                    if valid is False or (scenario == "blocked" and run.success):
                        raise RuntimeError("Continuous validity check failed")


def dynamic():
    for size in (100, 250):
        for count in (1, size // 2, size):
            grid, start, goal = grid_case("empty", size, 0)
            center = size // 2
            cells = [(center, col) for col in range(center - count // 2, center - count // 2 + count)]
            engine = DStarLite(grid, start, goal)
            initial = engine.plan()
            yield dict(suite="dynamic", scenario="initial", seed=0, size=size,
                       start=start, goal=goal, algorithm="dstar_lite", changed_cells=0,
                       success=initial.success, path_cost=initial.path_cost,
                       time_s=initial.planning_time, expanded=initial.statistics.nodes_expanded), []
            for blocked in (True, False):
                for cell in cells:
                    grid.set_obstacle(cell, blocked)
                tick = perf_counter()
                for cell in cells:
                    engine.set_obstacle(cell, blocked)
                change_s = perf_counter() - tick
                updated = engine.plan()
                fresh = GRID_PLANNERS["astar"](grid, start, goal)
                for result, update_time in ((updated, change_s), (fresh, None)):
                    valid = valid_grid(grid, start, goal, result, False)
                    yield dict(suite="dynamic", scenario="insert" if blocked else "remove",
                               seed=0, size=size, start=start, goal=goal, changed_cells=count,
                               change_s=update_time, algorithm=result.algorithm,
                               success=result.success, path_cost=result.path_cost,
                               time_s=result.planning_time, expanded=result.statistics.nodes_expanded,
                               error=result.error, valid=valid, reference_cost=fresh.path_cost), []
                    if valid is False or result.success != fresh.success or (result.success and
                            not isclose(result.path_cost, fresh.path_cost, rel_tol=1e-10)):
                        raise RuntimeError(f"Dynamic mismatch at {size}, {count}, {blocked}")


def repair_profile():
    """Profile obstacle application and repair together on paired engine states."""
    size = 100
    grid, start, goal = grid_case("empty", size, 0)
    for count in (1, size // 2, size):
        cells = [(size // 2, col)
                 for col in range(size // 2 - count // 2, size // 2 - count // 2 + count)]
        plain = DStarLite(grid, start, goal)
        profiled = DStarLite(grid, start, goal)
        plain.plan()
        profiled.plan()

        def update(engine, blocked):
            for cell in cells:
                engine.set_obstacle(cell, blocked)

        for blocked in (True, False):
            labels = dict(plain._g)
            tick = perf_counter()
            update(plain, blocked)
            change_s = perf_counter() - tick
            expected = plain.plan()

            def update_and_plan():
                update(profiled, blocked)
                return profiled.plan()

            tick = perf_counter()
            result, metrics, _ = measure_profile(update_and_plan)
            profile_s = perf_counter() - tick
            yield dict(suite="repair_profile", scenario="insert" if blocked else "remove",
                       size=size, seed=0, start=start, goal=goal, algorithm="dstar_lite",
                       changed_cells=count, success=result.success, path_cost=result.path_cost,
                       error=result.error, time_s=expected.planning_time, change_s=change_s,
                       profile_s=profile_s, expanded=result.statistics.nodes_expanded,
                       labels_before=len(labels), labels_after=len(plain._g),
                       unchanged_finite_labels=sum(plain._g.get(cell) == cost
                                                   for cell, cost in labels.items()),
                       **metrics), []
            if expected.path != result.path or expected.success != result.success:
                raise RuntimeError("Profiling changed the incremental planning result")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    other_suites = {"sampling": sampling, "dynamic": dynamic, "repair_profile": repair_profile}
    parser.add_argument("suite", choices=("density", "structure", "scale", *other_suites))
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    suite = args.suite
    iterator = other_suites.get(suite, partial(grids, suite))
    metadata = dict(suite=suite, python=platform.python_version(), host=platform.platform(),
                    numpy=np.__version__, seeds=list(range(30)) if suite == "density" else
                    list(range(12)) if suite == "sampling" else
                    list(range(3)) if suite == "structure" else [0])
    with (args.output / f"{suite}.json").open("x") as file:
        json.dump(metadata, file, indent=2)
    with ((args.output / f"{suite}.csv").open("x", newline="") as file,
          (args.output / f"{suite}_traces.jsonl").open("x") as traces):
        writer = csv.DictWriter(file, fieldnames=FIELDS, lineterminator="\n")
        writer.writeheader()
        for row, trace in iterator():
            writer.writerow(row)
            file.flush()
            if suite == "structure" and row["seed"] == 0 and trace:
                traces.write(json.dumps(dict(scenario=row["scenario"], algorithm=row["algorithm"],
                                             cells=trace)) + "\n")
                traces.flush()


if __name__ == "__main__":
    main()
