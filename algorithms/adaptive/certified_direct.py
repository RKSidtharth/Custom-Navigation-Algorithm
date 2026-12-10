"""Experimental octile lower-bound witness before an ordinary JPS fallback."""
from math import sqrt
from time import perf_counter
from algorithms.adaptive.certified_suffix import CertifiedSuffix
from algorithms.grid_search import jps
from core.interfaces import SearchStatistics
from core.metrics import result


class CertifiedDirect(CertifiedSuffix):
    def __init__(self,grid):
        super().__init__(grid)
        self.search=self._direct_or_search
        self.direct_hits=0
        self.failed_probes=0

    def _direct_or_search(self,grid,start,goal):
        started=perf_counter()
        if grid.endpoint_error(start,goal):
            return jps.plan(grid,start,goal)
        dy,dx=int(goal[0])-int(start[0]),int(goal[1])-int(start[1])
        sy,sx=(dy>0)-(dy<0),(dx>0)-(dx<0)
        diagonal=min(abs(dx),abs(dy))
        axial=abs(abs(dx)-abs(dy))
        last_direction=(sy,0) if abs(dy)>abs(dx) else (0,sx)
        cell=start
        path=[cell]
        for direction,count in (((sy,sx),diagonal),(last_direction,axial)):
            for _ in range(count):
                cell=grid.step(cell,direction)
                if cell is None:
                    self.failed_probes+=1
                    return jps.plan(grid,start,goal)
                path.append(cell)
        self.direct_hits+=1
        return result("direct_witness",started,path,diagonal*sqrt(2)+axial,
                      statistics=SearchStatistics(nodes_expanded=0,nodes_generated=0,max_open_size=0))
