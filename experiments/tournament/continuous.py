"""Compare sampling planners on shared geometry and wall-clock search budgets."""
import csv
import sys
import math
from itertools import pairwise
from time import perf_counter
from unittest.mock import patch
import numpy as np
from core.continuous_map import Rectangle,ContinuousMap
from algorithms.sampling_based import rrt,rrt_star
from algorithms.adaptive.certified_suffix import CertifiedSuffix
from experiments.tournament.grid import world,OUT


def timed(module,scene,s,t,seed,budget):
    start=perf_counter()
    first=None
    def iterations(count):
        nonlocal first
        frame=sys._getframe(1)
        for i in range(count):
            if module==rrt_star and first is None and frame.f_locals['goal_candidates']:
                first=perf_counter()-start
            if perf_counter()-start>=budget:
                break
            yield i
    with patch.object(module,'range',iterations,create=True):
        r=module.plan(scene,s,t,seed=seed,max_iterations=100000)
    elapsed=perf_counter()-start
    if first is None and r.success:
        first=elapsed
    return r,elapsed,first


def scene_for(grid):
    h,w=grid.shape
    return ContinuousMap(Rectangle(-.5,-.5,w-.5,h-.5),tuple(Rectangle(c-.5,r-.5,c+.5,r+.5)
            for r,c in np.argwhere(grid._occupancy)))


if __name__=='__main__':
    with (OUT/'continuous.csv').open('w') as f:
        w=csv.writer(f)
        w.writerow('seed family planner budget_ms elapsed_ms first_ms success length collision_checks vertices'.split())
        for seed in range(9101,9109):
            for family in ('empty','rooms','u_shape'):
                g,s,t=world(family,seed,13)
                scene=scene_for(g)
                a,b=s[::-1],t[::-1]
                for budget in (.01,.05,.1):
                    for m in (rrt,rrt_star):
                        r,elapsed,first=timed(m,scene,a,b,seed,budget)
                        if r.success:
                            assert r.path[0]==a and r.path[-1]==b
                            assert all(scene.edge_free(x,y) for x,y in pairwise(r.path))
                        w.writerow([seed,family,r.algorithm,budget*1000,elapsed*1000,
                                    None if first is None else first*1000,int(r.success),r.path_cost,
                                    r.statistics.collision_checks,r.statistics.tree_vertices])
                start=perf_counter()
                r=CertifiedSuffix(g).plan(s,t)
                elapsed=perf_counter()-start
                if r.success:
                    assert all(scene.edge_free(x[::-1],y[::-1]) for x,y in pairwise(r.path))
                w.writerow([seed,family,'grid_cert_reference',None,elapsed*1000,None,int(r.success),r.path_cost,None,None])
