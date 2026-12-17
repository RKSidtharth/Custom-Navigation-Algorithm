"""Paired dynamic grid experiments. Run with assertions enabled."""
import csv
from pathlib import Path
from math import dist, isclose
from itertools import pairwise
from time import perf_counter
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra
from algorithms.adaptive.hybrid import HybridPlanner
from algorithms.adaptive.adaptive_planner import AdaptivePlanner
from algorithms.adaptive.route_controller import RouteController
from core.grid_map import GridMap

OUT = Path(__file__).parent
METHODS = dict(hybrid=HybridPlanner, without_probe=lambda g: HybridPlanner(g, feedback=False),
               phase1=RouteController, all_lengths=lambda g: AdaptivePlanner(g, min_length=0))


def reference(a, s, t):
    ids = np.arange(a.size).reshape(a.shape)
    edges = []
    for dr, dc in [(0,1),(1,0),(1,1),(1,-1)]:
        x = slice(None,-dr or None)
        y = slice(1,None) if dc < 0 else slice(None,-dc or None)
        u = slice(dr,None)
        v = slice(None,-1) if dc < 0 else slice(dc,None)
        ok = ~(a[x,y] | a[u,v] | a[x,v] | a[u,y])
        edges.append((ids[x,y][ok], ids[u,v][ok], np.full(ok.sum(), dist((0,0),(dr,dc)))))
    i,j,w = (np.concatenate(col) for col in zip(*edges))
    graph = coo_matrix((w,(i,j)),shape=(a.size,a.size)).tocsr()
    return dijkstra(graph, directed=False, indices=ids[s])[ids[t]]


def scenario(n, seed, family):
    rng = np.random.default_rng(seed)
    a = rng.random((n,n)) < (0.13 if family=='clutter' else 0.03)
    m = n//2
    a[m-2:m+3,:] = False
    if family=='clutter':
        a[m, n//3] = True
    t = (m,n-1)
    col = int(rng.integers(n//2,3*n//4))
    previous = None
    for k, row in enumerate([None,m-1,m,m+1,None]):
        edits = []
        if previous is not None:
            edits.append((previous,False))
        col += int(rng.integers(-1,2))
        previous = (row,col) if row is not None else None
        if previous:
            edits.append((previous,True))
        for p,b in edits:
            a[p] = b
        s = (m,k)
        yield a.copy(),s,t,edits,reference(a,s,t)


def run():
    with (OUT/'requests.csv').open('w') as f:
        w = csv.writer(f,lineterminator='\n')
        w.writerow('size seed family step planner milliseconds cost mode'.split())
        for n in (100,250,500):
            for seed in range(8201,8204):
                for family in ('lane','clutter'):
                    events = list(scenario(n,seed,family))
                    initial = GridMap(events[0][0])
                    for name in np.random.default_rng(seed+n).permutation(list(METHODS)):
                        for k,(a,s,t,edits,truth) in enumerate(events):
                            before = perf_counter()
                            if k == 0:
                                engine = METHODS[name](initial)
                            for p,b in edits:
                                engine.set_obstacle(p,b)
                            r = engine.plan(s,t)
                            ms = 1000*(perf_counter()-before)
                            assert r.success and r.path[0]==s and r.path[-1]==t
                            assert isclose(r.path_cost,truth)
                            cost = 0
                            for p,q in pairwise(r.path):
                                assert 0 < dist(p,q) < 1.5 and not a[q]
                                assert not a[p[0],q[1]] and not a[q[0],p[1]]
                                cost += dist(p,q)
                            assert isclose(cost,truth)
                            w.writerow([n,seed,family,k,name,ms,cost,getattr(engine,'mode','scan')])
                    f.flush()


if __name__ == '__main__':
    run()
