"""Differential validation across moving endpoints and simultaneous edits."""
from itertools import pairwise
from random import Random
from collections import Counter
from math import isclose,dist
import numpy as np
from core.grid_map import GridMap
from algorithms.adaptive.hybrid import HybridPlanner as RouteController
from experiments.benchmark.challenges import oracle


def check(engine,a,s,t):
    r=engine.plan(s,t)
    ref=oracle(a,s).get(t)
    assert r.success==(ref is not None)
    if r.success:
        assert r.path[0]==s and r.path[-1]==t
        cost=0
        for u,v in pairwise(r.path):
            assert not a[v] and 0<dist(u,v)<1.5
            assert not a[u[0],v[1]] and not a[v[0],u[1]]
            cost+=dist(u,v)
        assert isclose(cost,ref) and isclose(cost,r.path_cost)
    return r


if __name__=='__main__':
    counts=Counter()
    a=np.zeros((3,3),bool)
    e=RouteController(GridMap(a))
    for i in range(512):
        mask=i^(i>>1)
        for j in range(9):
            cell=divmod(j,3)
            a[cell]=bool(mask & 1<<j)
            e.set_obstacle(cell,a[cell])
        free=[p for p in np.ndindex(a.shape) if not a[p]]
        for s in free:
            for t in free:
                for _ in range(2):
                    check(e,a,s,t)
                    counts[e.mode]+=1
    print('exhaustive',sum(counts.values()),counts,flush=True)
    counts.clear()
    for seed in range(160):
        rng=Random(seed)
        a=np.random.default_rng(seed).random((13,17))<.16
        s,t=(0,0),(12,16)
        a[s]=a[t]=False
        e=RouteController(GridMap(a),index_limit=0 if seed%4==0 else 4096)
        for step in range(24):
            if step%7==6:
                t=rng.choice([p for p in np.ndindex(a.shape) if not a[p]])
            for _ in range(rng.choice([1,1,2,4,12])):
                p=(rng.randrange(13),rng.randrange(17))
                if p not in (s,t):
                    a[p]=not a[p]
                    e.set_obstacle(p,a[p])
            r=check(e,a,s,t)
            counts[e.mode]+=1
            if len(r.path)>1:
                s=r.path[1]
    print('dynamic',sum(counts.values()),counts)
