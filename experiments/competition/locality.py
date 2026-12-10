"""Target edit location relative to an independently captured A* expansion trace."""
import csv
from pathlib import Path
from collections import defaultdict
from itertools import pairwise
from random import Random
import numpy as np
from core.search_trace import sink
from algorithms.grid_search import astar
from environments.grid_generator import generate
from experiments.benchmark.challenges import oracle
from experiments.competition.suite import execute

if __name__=='__main__':
    with Path(__file__).with_name('locality.csv').open('w') as f:
        w=None
        for n in (31,65,129):
            for seed in (471,472,473):
                grid,s,t=generate('random',width=n,height=n,seed=seed,density=.14)
                events=[]
                token=sink.set(events.append)
                try:
                    route=astar.plan(grid,s,t)
                finally:
                    sink.reset(token)
                if not route.success:
                    continue
                popped={p for event,p in events if event=='pop'}
                path=set(route.path)
                near={(r+dr,c+dc) for r,c in path for dr in (-1,0,1) for dc in (-1,0,1)}
                pools=defaultdict(list)
                for p in np.ndindex(grid.shape):
                    if p in (s,t) or not grid.free(p):
                        continue
                    pools['explored' if p in popped else 'unexplored'].append(p)
                    if p in near and p not in path:
                        pools['near_off_path'].append(p)
                    elif p in path:
                        pools['on_route'].append(p)
                rng=Random(seed)
                for label,pool in pools.items():
                    change=rng.choice(pool)
                    altered=grid.copy()
                    altered.set_obstacle(change,True)
                    optimum=oracle(altered._occupancy,s).get(t)
                    stream=[('initial',s,t,[],route.path_cost),(label,s,t,[(change,True)],optimum)]
                    for name in ('dstar','cert','jps','all_lengths'):
                        a,b=execute(name,grid,stream,False)
                        b.update(planner=name,size=n,seed=seed)
                        if w is None:
                            w=csv.DictWriter(f,fieldnames=list(b))
                            w.writeheader()
                        w.writerow(b)
                        f.flush()
