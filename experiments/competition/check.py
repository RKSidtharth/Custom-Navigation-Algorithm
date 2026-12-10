"""Exhaustive dynamic and moving-endpoint comparisons, including path legality."""
from itertools import pairwise
from math import isclose,hypot
import numpy as np
from algorithms.adaptive.certified_suffix import CertifiedSuffix
from core.grid_map import GridMap
from experiments.benchmark.challenges import oracle

if __name__=='__main__':
    a=np.zeros((3,3),bool)
    eng=CertifiedSuffix(GridMap(a))
    count=hits=0
    for i in range(512):
        gray=i^(i>>1)
        for bit in range(9):
            p=divmod(bit,3)
            b=bool(gray & 1<<bit)
            if a[p]!=b:
                a[p]=b
                eng.set_obstacle(p,b)
        free=[tuple(map(int,p)) for p in np.argwhere(~a)]
        for s in free:
            distance=oracle(a,s)
            for g in free:
                for repeat in range(2):
                    r=eng.plan(s,g)
                    assert r.success==(g in distance)
                    if r.success:
                        assert r.path[0]==s and r.path[-1]==g
                        cost=0
                        for u,v in pairwise(r.path):
                            dr,dc=v[0]-u[0],v[1]-u[1]
                            assert max(abs(dr),abs(dc))==1 and not a[v]
                            assert not(dr and dc and (a[u[0]+dr,u[1]] or a[u[0],u[1]+dc]))
                            cost+=hypot(dr,dc)
                        assert isclose(cost,distance[g]) and isclose(cost,r.path_cost)
                    count+=1
                    hits+=eng.mode=='suffix'
    print(count,'independent comparisons;',hits,'certified suffix returns')
