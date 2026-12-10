"""Record wall-clock cost and geometric lengths consistently."""

from itertools import pairwise
from math import dist
from time import perf_counter

from core.interfaces import PlanResult, SearchStatistics


def result(name, started, path=(), cost=None, *, error=None,
           statistics=None, tree_edges=None) -> PlanResult:
    """Build a result and leave inapplicable measurements unset."""
    path = tuple(path)
    length = sum((dist(a, b) for a, b in pairwise(path)), 0.0) if path else None
    return PlanResult(
        name, bool(path), path, cost, length, perf_counter() - started,
        statistics or SearchStatistics(), error, tree_edges,
    )
