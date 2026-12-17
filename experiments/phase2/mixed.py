"""Replay the earlier seven event sequence with new seeds."""
import csv
from random import Random
from time import perf_counter
from experiments.phase1.bench import schedule, world
from experiments.phase2.bench import METHODS, OUT
from math import isclose, dist
from itertools import pairwise


def run():
    with (OUT/'mixed.csv').open('w') as f:
        w = csv.writer(f,lineterminator='\n')
        w.writerow('size seed family step planner milliseconds cost mode'.split())
        for seed in range(9101,9113):
            for family in ('empty','rooms','random10','random20','random40','maze','multiple_routes','u_shape'):
                g,s,t = world(family,seed,25)
                events = list(schedule(g,s,t,seed))
                names = list(METHODS)
                Random(seed+len(family)).shuffle(names)
                for name in names:
                    for label,start,edits,grid,truth in events:
                        before = perf_counter()
                        if label=='cold':
                            engine = METHODS[name](g)
                        for p,b in edits:
                            engine.set_obstacle(p,b)
                        r = engine.plan(start,t)
                        ms = 1000*(perf_counter()-before)
                        assert r.success == (truth is not None)
                        if r.success:
                            assert r.path[0]==start and r.path[-1]==t
                            assert isclose(r.path_cost,truth)
                            assert isclose(sum(dist(a,b) for a,b in pairwise(r.path)),truth)
                            assert all(grid.step(a,(b[0]-a[0],b[1]-a[1]))==b for a,b in pairwise(r.path))
                        w.writerow([25,seed,family,label,name,ms,r.path_cost,getattr(engine,'mode','scan')])
                f.flush()


if __name__ == '__main__':
    run()
