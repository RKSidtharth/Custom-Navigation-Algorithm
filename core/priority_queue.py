"""Heap with replaceable priorities and an exact active size."""

from heapq import heappop, heappush
from itertools import count
from math import inf


class PriorityQueue:
    def __init__(self):
        self._heap = []
        self._active = {}
        self._sequence = count()

    def __len__(self):
        return len(self._active)

    def set(self, item, key: tuple[float, ...]) -> None:
        entry = (key, next(self._sequence), item)
        self._active[item] = entry
        heappush(self._heap, entry)
        if len(self._heap) > 2 * len(self._active) + 64:
            from heapq import heapify
            self._heap = list(self._active.values())
            heapify(self._heap)

    def discard(self, item) -> None:
        self._active.pop(item, None)

    def peek(self) -> tuple[float, ...]:
        while self._heap and self._active.get(self._heap[0][2]) != self._heap[0]:
            heappop(self._heap)
        return self._heap[0][0] if self._heap else (inf, inf)

    def pop(self):
        key = self.peek()
        _, _, item = heappop(self._heap)
        del self._active[item]
        return key, item
