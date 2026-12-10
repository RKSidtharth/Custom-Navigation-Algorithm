"""Opt-in profiling of baseline planners without changing their search policy."""

import cProfile
from collections import Counter
from contextlib import ExitStack
import pstats
import tracemalloc
from unittest.mock import patch

from algorithms.grid_search import theta_star
from core.continuous_map import ContinuousMap
from core.priority_queue import PriorityQueue


# Times are inclusive within a component and can overlap across components.
COMPONENTS = {
    "queue_push": ("priority_queue.py", {"set"}),
    "queue_pop": ("priority_queue.py", {"pop"}),
    "queue_peek": ("priority_queue.py", {"peek"}),
    "grid_step": ("grid_map.py", {"step"}),
    "occupancy": ("grid_map.py", {"free"}),
    "jps_jump": ("jps.py", {"jump"}),
    "heuristic_geometry": ("geometry.py", {"octile", "euclidean", "<lambda>"}),
    "visibility": ("collision_detection.py", {"line_of_sight"}),
    "collision": ("continuous_map.py", {"edge_free"}),
    "sample": ("_tree.py", {"sample"}),
    "nearest": ("_tree.py", {"nearest_vertex"}),
    "radius_scan": ("rrt_star.py", {"nearby_vertices"}),
    "rewire": ("rrt_star.py", {"_rewire"}),
    "update_vertex": ("dstar_lite.py", {"_update_vertex"}),
    "reconstruct": ("path.py", {"reconstruct"}),
}


def measure_profile(call):
    """Return cProfile counters, component timings and queue-pop coordinates."""
    counts = Counter()
    pops = []
    pop = PriorityQueue.pop
    set_priority = PriorityQueue.set

    def record_pop(queue):
        key, node = pop(queue)
        pops.append((queue, node))
        return key, node

    def record_set(queue, node, key):
        counts["queue_replacements"] += node in queue._active
        physical = len(queue._heap) + 1
        set_priority(queue, node, key)
        counts["heap_compaction_discards"] += physical - len(queue._heap)
        counts["peak_physical_heap"] = max(counts["peak_physical_heap"], len(queue._heap))

    def check(original, label):
        def checked(*args):
            accepted = original(*args)
            counts[label] += not accepted
            return accepted
        return checked

    profiler = cProfile.Profile()
    with ExitStack() as stack:
        stack.enter_context(patch.object(PriorityQueue, "pop", record_pop))
        stack.enter_context(patch.object(PriorityQueue, "set", record_set))
        stack.enter_context(patch.object(
            ContinuousMap, "edge_free", check(ContinuousMap.edge_free, "collision_rejected")))
        stack.enter_context(patch.object(
            theta_star, "line_of_sight", check(theta_star.line_of_sight, "visibility_rejected")))
        result = profiler.runcall(call)
    entries = pstats.Stats(profiler).stats
    metrics = {}
    for component, (filename, functions) in COMPONENTS.items():
        selected = [data for (path, _, function), data in entries.items()
                    if path.endswith("/" + filename) and function in functions]
        if selected:
            metrics[component + "_calls"] = sum(data[1] for data in selected)
            metrics[component + "_seconds"] = sum(data[3] for data in selected)
    if pops:
        physical_pops = sum(data[1] for (_, _, name), data in entries.items()
                            if name == "<built-in method _heapq.heappop>")
        metrics.update(stale_pops=physical_pops - len(pops),
                       unique_popped_cells=len({node for _, node in pops}),
                       repeated_directional_pops=len(pops) - len(set(pops)))
        for metric in ("queue_replacements", "heap_compaction_discards", "peak_physical_heap"):
            metrics[metric] = counts[metric]
        if result.success:
            path_cells = set(result.path)
            metrics["off_path_pops"] = sum(node not in path_cells for _, node in pops)
    for component in ("visibility", "collision"):
        if component + "_calls" in metrics:
            metrics[component + "_rejected"] = counts[component + "_rejected"]
    return result, metrics, [node for _, node in pops]


def measure_memory(call):
    """Measure incremental Python-traced allocation separately from CPU timing."""
    tracemalloc.start()
    try:
        result = call()
        current, peak = tracemalloc.get_traced_memory()
    finally:
        tracemalloc.stop()
    return result, {"traced_current_bytes": current, "traced_peak_bytes": peak}
