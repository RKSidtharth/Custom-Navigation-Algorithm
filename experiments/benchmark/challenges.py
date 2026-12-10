"""Independent small-grid oracle, footprint counterexample and cold/warm scaling."""
import csv
from heapq import heappop, heappush
from itertools import combinations, product
from math import hypot, isclose
from time import perf_counter
from pathlib import Path
import numpy as np
from algorithms.adaptive.adaptive_planner import AdaptivePlanner
from algorithms.grid_search import jps
from core.grid_map import GridMap

OUT = Path(__file__).parent


def oracle(a,start):
    dist = {start:0}
    queue = [(0,start)]
    while queue:
        cost,(y,x) = heappop(queue)
        if cost > dist[y,x]:
            continue
        for dy,dx in product((-1,0,1),repeat=2):
            v = y+dy,x+dx
            if not (0<=v[0]<len(a) and 0<=v[1]<len(a[0])) or a[v]:
                continue
            if dx and dy and (a[y+dy,x] or a[y,x+dx]):
                continue
            new = cost+hypot(dy,dx)
            if new < dist.get(v,float('inf')):
                dist[v]=new
                heappush(queue,(new,v))
    return dist


def exhaustive():
    a = np.zeros((3,3),bool)
    eng = AdaptivePlanner(GridMap(a),min_length=0,capacity=13)
    count=0
    for i in range(512):
        gray = i^(i>>1)
        for bit in range(9):
            cell=divmod(bit,3)
            flag=bool(gray&(1<<bit))
            if a[cell]!=flag:
                a[cell]=flag
                eng.set_obstacle(cell,flag)
        free = [tuple(map(int,p)) for p in np.argwhere(~a)]
        for start in free:
            costs=oracle(a,start)
            for goal in free:
                r=eng.plan(start,goal)
                assert r.success==(goal in costs)
                if r.success:
                    assert isclose(r.path_cost,costs[goal])
                count+=1
    print("Exhaustive 3x3 ordered queries",count,flush=True)


def stress():
    with (OUT/'scale_extra.csv').open('w') as f:
        w=csv.writer(f)
        w.writerow(['size','layout','method','phase','seconds','cost','entries'])
        for n in (128,512,1024):
            a=np.ones((n,n),bool)
            a[n//2,:]=False
            grid=GridMap(a)
            eng=AdaptivePlanner(grid)
            for label,fn in [('jps',lambda s,g:jps.plan(grid,s,g)),('original',eng.plan)]:
                for phase in ('cold','warm'):
                    start=perf_counter()
                    r=fn((n//2,0),(n//2,n-1))
                    elapsed=perf_counter()-start
                    assert r.path_cost==n-1
                    w.writerow([n,'straight corridor',label,phase,elapsed,r.path_cost,len(eng._cache)])
    a=np.zeros((9,9), dtype=bool)
    a[:,3]=a[:,5]=True
    start,goal=(1,4),(7,4)
    assert AdaptivePlanner(GridMap(a)).plan(start,goal).success
    expanded=a.copy()
    expanded[:,1:] |= a[:,:-1]
    expanded[:,:-1] |= a[:,1:]
    assert not AdaptivePlanner(GridMap(expanded)).plan(start,goal).success
    print("One-cell corridor: point route accepted; one-cell lateral footprint rejected.")


if __name__=="__main__":
    exhaustive()
    stress()
