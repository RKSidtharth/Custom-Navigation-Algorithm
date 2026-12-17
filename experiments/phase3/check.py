"""Independent forward dynamic programming, small finite-horizon grids."""
from math import isclose,dist
from random import Random
import numpy as np
from core.grid_map import GridMap
from algorithms.adaptive.predictive import PredictivePlanner, Track


def reference(grid,start,goal,h,o):
    table = {(start,h):0}
    answer = float('inf')
    for t in range(10):
        nxt = {}
        for (p,k),cost in table.items():
            dr,dc = [(0,1),(1,0),(0,-1),(-1,0)][k]
            for q,d,e in [(p,k,.08),(p,(k+1)%4,.45),(p,(k-1)%4,.45),
                          ((p[0]+dr,p[1]+dc),k,1)]:
                if not grid.free(q):
                    continue
                a,b = o.at(t),o.at(t+1)
                # Closest point on the relative motion segment via triangle area.
                u,v = (p[0]-a[0],p[1]-a[1]),(q[0]-b[0],q[1]-b[1])
                x,y,z = dist(u,(0,0)),dist(v,(0,0)),dist(u,v)
                sep = min(x,y)
                if z and abs(x*x-y*y)<z*z:
                    sep = abs(u[0]*v[1]-u[1]*v[0])/z
                gap = sep-.73
                if gap<=1e-10:
                    continue
                new = cost+1+.25*e+.5*max(0,1-gap)**2
                if q==goal:
                    answer = min(answer,new)
                else:
                    nxt[q,d] = min(nxt.get((q,d),float('inf')),new)
        table = nxt
    return answer


if __name__=='__main__':
    solved = 0
    for seed in range(300):
        rng = Random(seed)
        a = np.random.default_rng(seed).random((4,4))<.18
        s,g = (0,0),(3,3)
        a[s]=a[g]=False
        grid = GridMap(a)
        obs = Track((-1,rng.randrange(4)),(rng.choice([.25,.5,1]),0))
        h = rng.randrange(4)
        expected = reference(grid,s,g,h,obs)
        found = PredictivePlanner(grid).plan(s,g,[obs],heading=h,horizon=10)
        assert isclose(expected,found.cost if found else float('inf')), seed
        solved += found is not None
    print('300 independent comparisons passed.',solved,'solved and',300-solved,'infeasible.')
