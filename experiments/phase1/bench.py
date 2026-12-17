"""Pinned, randomized-order route competition. Oracle validation outside timer."""
import csv,os,math
from itertools import pairwise
from random import Random
from time import perf_counter_ns
from experiments.phase1.calibrate import OUT
from experiments.tournament.grid import Runner,world
from experiments.benchmark.challenges import oracle
from algorithms.adaptive.route_controller import RouteController
from algorithms.grid_search import astar

OPTIONS={'controller':{},'no_index':{'index_limit':0},'no_swap':{'repair':False},
         'no_openings':{'openings':False},'no_direct':{'direct':False},
         'astar_fallback':{'fallback':'astar'}}


def schedule(g,s,t,seed):
    rng=Random(seed)
    a=g.copy()
    initial=astar.plan(g,s,t)
    # A common off-route edit, a targeted blockage and a restored opening.
    pool=[(i,j) for i in range(1,24) for j in range(1,24)
          if (i,j) not in initial.path and (i,j) not in (s,t) and a.free((i,j))]
    if not pool:
        pool=[(1,0)]
    off=rng.choice(pool)
    mid=initial.path[len(initial.path)//2] if len(initial.path)>3 else (5,6)
    moved=initial.path[1] if len(initial.path)>3 else s
    for label,start,edits in [('cold',s,[]),('repeat',s,[]),('insert',s,[(off,True)]),
        ('open',s,[(off,False)]),('move',moved,[]),('block',moved,[(mid,True)]),
        ('restore',moved,[(mid,False)])]:
        for p,b in edits:
            a.set_obstacle(p,b)
        yield label,start,edits,a.copy(),oracle(a._occupancy,start).get(t)


def run(name,g,s,t,events):
    engine=None
    for label,start,edits,grid,truth in events:
        before=perf_counter_ns()
        if name in OPTIONS:
            if engine is None:
                engine=RouteController(g,**OPTIONS[name])
            for p,b in edits:
                engine.set_obstacle(p,b)
            r=engine.plan(start,t)
        else:
            if engine is None:
                engine=Runner(name,g,s,t)
            r,_=engine.request(start,t,edits)
        elapsed=(perf_counter_ns()-before)/1e6
        assert r.success==(truth is not None)
        if r.success:
            assert r.path[0]==start and r.path[-1]==t and math.isclose(r.path_cost,truth)
            assert all(grid.step(a,(b[0]-a[0],b[1]-a[1]))==b for a,b in pairwise(r.path))
        yield [name,label,elapsed,int(r.success),r.path_cost,getattr(engine,'mode',''),
               getattr(engine,'controller_seconds',0)*1000 if name in OPTIONS else '']


if __name__=='__main__':
    os.sched_setaffinity(0,{min(os.sched_getaffinity(0))})
    methods=['cert','direct','dstar','deferred','all_lengths',*OPTIONS]
    with (OUT/'requests.csv').open('w') as f:
        w=csv.writer(f)
        w.writerow('seed family rep planner event ms reachable cost mode controller_ms'.split())
        for seed in range(44000,44013):
            for family in ('empty','rooms','random10','random20','random40','maze','multiple_routes','u_shape'):
                g,s,t=world(family,seed,25)
                events=list(schedule(g,s,t,seed))
                for rep in range(2):
                    order=methods.copy()
                    Random(seed+rep).shuffle(order)
                    for name in order:
                        for row in run(name,g,s,t,events):
                            if seed!=44000:
                                w.writerow([seed,family,rep,*row])
                f.flush()
