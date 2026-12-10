"""Convert a ROS OccupancyGrid payload into planner cells; unknown is blocked."""
import numpy as np
from core.grid_map import GridMap


def from_occupancy(width, height, data, threshold=65):
    values = np.asarray(data)
    if not 1 <= threshold <= 100 or width <= 0 or height <= 0:
        raise ValueError("invalid occupancy configuration")
    values = values.reshape(height, width)
    if (values < -1).any() or (values > 100).any():
        raise ValueError("invalid occupancy value")
    return GridMap((values < 0) | (values >= threshold))
