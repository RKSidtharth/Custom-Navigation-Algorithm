"""Fixed-input and independent closed-loop competitions on identical worlds."""
import csv
import math
import os
from itertools import pairwise
from pathlib import Path
from random import Random
from time import perf_counter_ns,process_time_ns
import numpy as np
from algorithms.grid_search import astar,dijkstra,greedy,bidirectional_astar,jps,theta_star
from algorithms.grid_search.dstar_lite import DStarLite
from algorithms.adaptive.certified_suffix import CertifiedSuffix
from algorithms.adaptive.adaptive_planner import AdaptivePlanner
from experiments.competition.guarded_dstar import GuardedDStar,DeferredDStar
from experiments.benchmark.challenges import oracle
from environments.grid_generator import generate
from core.grid_map import GridMap
from core.collision_detection import line_of_sight

OUT=Path(__file__).parent
STATIC={m.__name__.split('.')[-1]:m.plan for m in (astar,dijkstra,greedy,bidirectional_astar,jps,theta_star)}
METHODS=[*STATIC,'cert','cert_astar','all_lengths','dstar','eager','deferred']
FAMILIES=['empty','corridor','maze','dead_end','multiple_routes','rooms','u_shape',*[f'random{d}' for d in (5,10,15,20,30,40,50)]]


def world(family,seed,n):
    if family in ('rooms','u_shape'):
        a=np.zeros((n,n),bool)
        if family=='rooms':
            for i in (n//3,2*n//3):
                a[:,i]=True
                a[(i+seed)%(n-2)+1,i]=False
        else:
            a[n//4:3*n//4,n//4]=True
            a[n//4:3*n//4,3*n//4]=True
            a[3*n//4,n//4:3*n//4+1]=True
        return GridMap(a), (n//2,n//2),(n-1,n-1)
    if family.startswith('random'):
        return generate('random',seed=seed,width=n,height=n,density=int(family[6:])/100)
    return generate(family,width=n,height=n,seed=seed)


class Runner:
    def __init__(self,name,g,s,t):
        self.name=name
        if name in STATIC:
            self.engine=g.copy()
        elif name=='dstar':
            self.engine=DStarLite(g,s,t)
        elif name=='all_lengths':
            self.engine=AdaptivePlanner(g,min_length=0)
        elif name=='eager':
            self.engine=GuardedDStar(g)
        elif name=='deferred':
            self.engine=DeferredDStar(g)
        elif name=='direct':
            from algorithms.adaptive.certified_direct import CertifiedDirect
            self.engine=CertifiedDirect(g)
        else:
            self.engine=CertifiedSuffix(g,backend='astar' if name=='cert_astar' else 'jps')

    def request(self,s,t,edits):
        if self.name=='eager':
            self.engine.query_endpoints(s,t)
        elif self.name=='dstar' and s!=self.engine.start:
            self.engine.move_start(s)
        for cell,b in edits:
            self.engine.set_obstacle(cell,b)
        end_update=perf_counter_ns()
        if self.name in STATIC:
            r=STATIC[self.name](self.engine,s,t)
        elif self.name=='dstar':
            r=self.engine.plan()
        else:
            r=self.engine.plan(s,t)
        return r,end_update


def episode(name,family,seed,n,closed):
    grid,s,t=world(family,seed,n)
    rng=Random(seed)
    candidates=[p for p in np.ndindex(grid.shape) if p not in (s,t)]
    rng.shuffle(candidates)
    engine=None
    previous=None
    travelled=turns=0
    for tick in range(4*n if closed else 5):
        edits=[]
        if tick%6 in (2,3,4,5):
            cell=candidates[(tick//6*2+(tick%6)%2)%len(candidates)]
            edits=[(cell,tick%6<4)]
        # All planners observe the identical absolute-tick map evolution.
        for p,b in edits:
            grid.set_obstacle(p,b)
        if not grid.free(s):
            yield dict(tick=tick,status='occupied_by_event',travel=travelled,turns=turns)
            break
        truth=oracle(grid._occupancy,s).get(t)
        cpu=process_time_ns()
        begin=perf_counter_ns()
        if engine is None:
            engine=Runner(name,grid,s,t)
        result,updated=engine.request(s,t,edits)
        end=perf_counter_ns()
        elapsed_cpu=(process_time_ns()-cpu)/1e6
        assert result.success==(truth is not None)
        cost=0.
        directions=[]
        if result.success:
            assert (result.path[0],result.path[-1])==(s,t)
            for a,b in pairwise(result.path):
                d=b[0]-a[0],b[1]-a[1]
                if name=='theta_star':
                    assert line_of_sight(grid,a,b)
                else:
                    assert max(map(abs,d))==1 and grid.step(a,d)==b
                directions.append(d)
                cost+=math.hypot(*d)
            assert math.isclose(cost,result.path_cost)
            if name not in ('theta_star','greedy'):
                assert math.isclose(cost,truth)
        status='planned' if result.success else 'unreachable'
        if closed and result.success:
            d=directions[0] if directions else None
            if d:
                s=result.path[1]
                travelled+=math.hypot(*d)
                turns+=previous is not None and d!=previous
                previous=d
            if s==t:
                status='arrived'
        yield dict(tick=tick,status=status,ms=(end-begin)/1e6,update_init_ms=(updated-begin)/1e6,
                   plan_ms=(end-updated)/1e6,cpu_ms=elapsed_cpu,cost=result.path_cost,
                   ref=truth,gap=cost-truth if result.success and name!='theta_star' else None,
                   expanded=result.statistics.nodes_expanded,generated=result.statistics.nodes_generated,
                   los=result.statistics.line_of_sight_checks,travel=travelled,turns=turns,
                   path_turns=sum(a!=b for a,b in pairwise(directions)),points=len(result.path))
        if closed and status in ('arrived','unreachable'):
            break


def run(path,methods,seeds,families,n,closed):
    keys='seed family planner tick status ms update_init_ms plan_ms cpu_ms cost ref gap expanded generated los travel turns path_turns points'.split()
    with (OUT/path).open('w') as f:
        w=csv.DictWriter(f,fieldnames=keys)
        w.writeheader()
        for seed in seeds:
            for family in families:
                order=list(methods)
                Random(seed).shuffle(order)
                for name in order:
                    for row in episode(name,family,seed,n,closed):
                        w.writerow(dict(row,seed=seed,family=family,planner=name))
                f.flush()


if __name__=='__main__':
    os.sched_setaffinity(0,{min(os.sched_getaffinity(0))})
    import sys
    dev='--dev' in sys.argv
    names=METHODS if dev else [*METHODS,'direct']
    seeds=(21,22) if dev else range(9101,9109)
    for name in names:
        list(episode(name,'empty',3,7,False))
    run('development.csv' if dev else 'fixed.csv',names,seeds,FAMILIES,17,False)
    if not dev:
        run('closed.csv',[v for v in names if v!='theta_star'],seeds,['rooms','corridor','random15','u_shape','maze','multiple_routes'],17,True)
