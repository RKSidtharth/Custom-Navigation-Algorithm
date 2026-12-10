"""Seeded cluttered stress workloads; fresh A* as reference."""
from pathlib import Path
import csv
from algorithms.grid_search import astar,jps
from algorithms.adaptive.adaptive_planner import AdaptivePlanner
from environments.grid_generator import generate

if __name__=='__main__':
    with Path(__file__).with_name('large.csv').open('w') as f:
        w=csv.writer(f)
        w.writerow(['size','seed','planner','cold_or_repeat','success','cost','ms'])
        for n in (128,256):
            for seed in (9501,9502,9503):
                grid,s,g=generate('random',width=n,height=n,seed=seed,density=.18)
                e=AdaptivePlanner(grid)
                for name,fn in [('astar',lambda:astar.plan(grid,s,g)),('jps',lambda:jps.plan(grid,s,g)),('original',lambda:e.plan(s,g)),('original',lambda:e.plan(s,g))]:
                    r=fn()
                    if name=='astar':
                        ref=r
                        index=0
                    assert r.success==ref.success and (not r.success or abs(r.path_cost-ref.path_cost)<1e-7)
                    w.writerow([n,seed,name,'repeat' if index==3 else 'cold',int(r.success),r.path_cost,r.planning_time*1000])
                    index+=1
                    f.flush()
