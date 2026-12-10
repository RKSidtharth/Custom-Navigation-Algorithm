"""Randomized paired repetitions with separate unseen seeds; cold and dynamic queries."""
import csv,math,os
from random import Random
from time import perf_counter_ns
from itertools import pairwise
from experiments.tournament.grid import OUT,world,Runner
from experiments.benchmark.challenges import oracle
from algorithms.grid_search import astar


def stream(g,s,t,seed):
    rng=Random(seed)
    ref=astar.plan(g,s,t)
    mid=ref.path[len(ref.path)//2] if len(ref.path)>3 else (2,3)
    alt=next(p for p in reversed(list(__import__('numpy').ndindex(g.shape))) if p!=t and p!=mid and g.free(p))
    work=[('cold',s,t,[]),('warm',s,t,[]),('block_route',s,t,[(mid,True)]),
          ('reopen',s,t,[(mid,False)]),('changed_goal',s,alt,[])]
    moving=ref.path[1] if len(ref.path)>2 else s
    work.append(('move_and_change_goal',moving,t,[]))
    current=g.copy()
    for label,start,goal,edits in work:
        for p,b in edits:
            current.set_obstacle(p,b)
        yield label,start,goal,edits,oracle(current._occupancy,start).get(goal),current.copy()


if __name__=='__main__':
    os.sched_setaffinity(0,{max(os.sched_getaffinity(0))})
    names=['cert','direct','all_lengths','astar','jps','deferred']
    for name in names:
        g,s,t=world('empty',0,11)
        Runner(name,g,s,t).request(s,t,[])
    with (OUT/'confirmation.csv').open('w') as f:
        w=csv.writer(f)
        w.writerow('seed family rep planner event ms success cost direct_hits failed_probes'.split())
        for seed in range(17501,17513):
            for family in ('empty','rooms','maze','random15','random40','u_shape'):
                grid,s,t=world(family,seed,25)
                sequence=list(stream(grid,s,t,seed))
                for rep in range(3):
                    order=list(names)
                    Random(seed+rep).shuffle(order)
                    for name in order:
                        engine=None
                        old_goal=t
                        for label,start,goal,edits,truth,state in sequence:
                            begin=perf_counter_ns()
                            if engine is None:
                                engine=Runner(name,state if old_goal!=goal else grid,start,goal)
                            r,_=engine.request(start,goal,edits)
                            elapsed=(perf_counter_ns()-begin)/1e6
                            old_goal=goal
                            assert (truth is not None)==r.success
                            if r.success:
                                assert math.isclose(truth,r.path_cost) and r.path[0]==start and r.path[-1]==goal
                                assert all(state.step(a,(b[0]-a[0],b[1]-a[1]))==b for a,b in pairwise(r.path))
                            w.writerow([seed,family,rep,name,label,elapsed,int(r.success),r.path_cost,
                                        getattr(engine.engine,'direct_hits',''),getattr(engine.engine,'failed_probes','')])
                f.flush()
