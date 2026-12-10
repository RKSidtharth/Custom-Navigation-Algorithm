"""Translate full occupancy snapshots into changed cells for a serialized planner."""
import numpy as np
from algorithms.adaptive.certified_suffix import CertifiedSuffix


class CertifiedMap:
    def __init__(self, planner_factory=CertifiedSuffix):
        self.planner_factory = planner_factory
        self.engine = None
        self.key = None
        self.snapshot = None

    def update(self, grid, geometry):
        snapshot = grid._occupancy.copy()
        if self.key != geometry or self.snapshot is None or snapshot.shape != self.snapshot.shape:
            self.engine = self.planner_factory(grid)
        else:
            for row,col in np.argwhere(snapshot != self.snapshot):
                self.engine.set_obstacle((int(row),int(col)), bool(snapshot[row,col]))
        self.snapshot = snapshot
        self.key = geometry
        return self.engine
