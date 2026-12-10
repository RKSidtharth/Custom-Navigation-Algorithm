"""Uniform-grid adaptation of Carlson et al. Algorithm 2. Comparison of caches only."""
import csv
from time import perf_counter_ns
from pathlib import Path
import random
from algorithms.adaptive.adaptive_planner import AdaptivePlanner
from algorithms.grid_search.jps import _forced
from environments.grid_generator import generate


class BackfillPlanner(AdaptivePlanner):
    def _scan(self,origin,direction,goal):
        cell=origin
        trail=[]
        while (cell,direction) not in self._cache:
            nxt=self._grid.step(cell,direction)
            if nxt is None:
                length,forced=0,False
                break
            trail.append(cell)
            cell=nxt
            if next(_forced(self._grid,cell,direction),None) is not None:
                length,forced=0,True
                break
        else:
            length,forced=self._cache[cell,direction]
        for p in reversed(trail):
            length+=1
            self._cache[p,direction]=length,forced
        dr,dc=direction
        t=(goal[0]-origin[0])*dr+(goal[1]-origin[1])*dc
        if 1<=t<=length and (origin[0]+dr*t,origin[1]+dc*t)==goal:
            return goal
        if forced:
            return origin[0]+dr*length,origin[1]+dc*length
        return None

    def set_obstacle(self,cell,blocked):
        if self._grid.free(cell)==(not blocked):
            return
        self._grid.set_obstacle(cell,blocked)
        for key in list(self._cache):
            p,_=key
            if abs(p[0]-cell[0])<=1 or abs(p[1]-cell[1])<=1:
                del self._cache[key]


if __name__=='__main__':
    from algorithms.grid_search.dijkstra import plan
    with Path(__file__).with_name('prior_comparison.csv').open('w') as f:
        w=csv.writer(f)
        w.writerow(['case','seed','step','planner','ms','entries','success','cost'])
        for seed in range(8201,8211):
            for case in ('random','empty','maze','corridor'):
                grid,s,g=generate(case,width=43,height=43,seed=seed)
                cell=(21,21)
                start_blocked=not grid.free(cell)
                engines=[('original',AdaptivePlanner(grid)),('all_lengths',AdaptivePlanner(grid,min_length=0)),('backfill',BackfillPlanner(grid))]
                rng=random.Random(seed)
                for step in range(4):
                    blocked=(not start_blocked) if step==2 else start_blocked
                    if step>=2:
                        grid.set_obstacle(cell,blocked)
                    truth=plan(grid,s,g)
                    rng.shuffle(engines)
                    for name,eng in engines:
                        before=perf_counter_ns()
                        if step>=2:
                            eng.set_obstacle(cell,blocked)
                        r=eng.plan(s,g)
                        ms=(perf_counter_ns()-before)/1e6
                        assert r.success==truth.success and (not r.success or abs(r.path_cost-truth.path_cost)<1e-8)
                        w.writerow([case,seed,step,name,ms,len(eng._cache),int(r.success),r.path_cost])
