"""Apply the identical route certificate to a stateful D* Lite comparator."""
from algorithms.adaptive.certified_suffix import CertifiedSuffix
from algorithms.grid_search.dstar_lite import DStarLite
from algorithms.grid_search.jps import plan as super_search


class GuardedDStar(CertifiedSuffix):
    def __init__(self,grid):
        super().__init__(grid)
        self.incremental=None
        self.search=self._repair

    def query_endpoints(self,start,goal):
        if self.incremental is None or self.incremental.goal!=goal:
            self.incremental=DStarLite(self.grid,start,goal)
        elif self.incremental.start!=start:
            self.incremental.move_start(start)

    def set_obstacle(self,cell,blocked):
        super().set_obstacle(cell,blocked)
        self.incremental.set_obstacle(cell,blocked)

    def _repair(self,grid,start,goal):
        return self.incremental.plan()


class DeferredDStar(CertifiedSuffix):
    """Delay repair until a failed certificate. Coalesce edits to each cell."""
    def __init__(self,grid):
        super().__init__(grid)
        self.incremental=None
        self.pending={}
        self.search=self._repair

    def set_obstacle(self,cell,blocked):
        super().set_obstacle(cell,blocked)
        if self.incremental:
            self.pending[cell]=blocked

    def _repair(self,grid,start,goal):
        if grid.endpoint_error(start,goal):
            return super_search(grid,start,goal)
        if (self.incremental is None or self.incremental.goal!=goal or
            not self.incremental._grid.free(start)):
            self.incremental=DStarLite(grid,start,goal)
        else:
            self.incremental.move_start(start)
            for p,b in self.pending.items():
                if p not in (start,goal):
                    self.incremental.set_obstacle(p,b)
        self.pending.clear()
        return self.incremental.plan()
