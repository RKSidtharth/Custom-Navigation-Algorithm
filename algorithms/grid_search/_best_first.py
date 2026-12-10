"""Cost relaxation shared by A*, Dijkstra and jump-point search."""

from time import perf_counter

from core.search_trace import sink
from core.interfaces import SearchStatistics
from core.metrics import result
from core.path import reconstruct
from core.priority_queue import PriorityQueue


def best_first(name, grid, start, goal, estimate, successors):
    started = perf_counter()
    error = grid.endpoint_error(start, goal)
    if error:
        return result(name, started, error=error)
    start, goal = (int(start[0]), int(start[1])), (int(goal[0]), int(goal[1]))

    frontier = PriorityQueue()
    frontier.set(start, (estimate(start, goal), 0))
    costs = {start: 0.0}
    parents = {}
    expanded, generated, peak = 0, 1, 1
    record = sink.get()
    if record:
        record(("open", start))
    while frontier:
        _, node = frontier.pop()
        if record:
            record(("pop", node))
        expanded += 1
        if node == goal:
            stats = SearchStatistics(expanded, generated, peak)
            return result(name, started, reconstruct(parents, node),
                          costs[node], statistics=stats)
        for neighbor, weight in successors(node, parents.get(node)):
            candidate = costs[node] + weight
            if neighbor not in costs or candidate < costs[neighbor]:
                costs[neighbor] = candidate
                parents[neighbor] = node
                frontier.set(neighbor, (candidate + estimate(neighbor, goal), -candidate))
                if record:
                    record(("open", neighbor))
                generated += 1
        peak = max(peak, len(frontier))
    return result(name, started, error="goal unreachable",
                  statistics=SearchStatistics(expanded, generated, peak))
