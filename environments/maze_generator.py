"""Randomized depth-first maze carving."""

import numpy as np

from core.grid_map import CARDINAL


def carve_maze(shape: tuple[int, int], rng: np.random.Generator) -> np.ndarray:
    height, width = shape
    walls = np.ones(shape, dtype=bool)
    walls[1, 1] = False
    stack = [(1, 1)]
    while stack:
        row, col = stack[-1]
        candidates = []
        for dr, dc in CARDINAL:
            r, c = row + 2 * dr, col + 2 * dc
            if 0 < r < height - 1 and 0 < c < width - 1 and walls[r, c]:
                candidates.append((r, c))
        if not candidates:
            stack.pop()
            continue
        r, c = candidates[rng.integers(len(candidates))]
        walls[(row + r) // 2, (col + c) // 2] = walls[r, c] = False
        stack.append((r, c))
    return walls
