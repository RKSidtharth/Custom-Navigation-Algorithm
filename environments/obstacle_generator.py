"""Independent Bernoulli sampling for occupancy grids."""

import numpy as np


def add_obstacles(shape: tuple[int, int], density: float,
                  rng: np.random.Generator) -> np.ndarray:
    return rng.random(shape) < density
