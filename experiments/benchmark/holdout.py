"""From root: python -m experiments.benchmark.holdout"""
import csv
from itertools import pairwise
from pathlib import Path
import math
import random
from time import perf_counter_ns, process_time_ns
import numpy as np
from algorithms.grid_search import astar, jps, dijkstra, greedy, bidirectional_astar
from algorithms.adaptive.adaptive_planner import AdaptivePlanner
from environments.grid_generator import generate

OUT = Path(__file__).parent
BASE = {p.__name__.split('.')[-1]:p.plan for p in (astar,jps,dijkstra,greedy,bidirectional_astar)}
OPTIONS = {"original":{}, "all_lengths":{"min_length":0}, "no_cache":{"capacity":0},
           "flush":{"full_flush":True}}


def run(case,n,seed,density):
    grid,start,goal = generate(case,width=n,height=n,seed=seed,density=density)
    occupied = grid._occupancy.copy()
    free = list(zip(*np.where(~occupied)))
    rng = random.Random(seed+n)
    mid = tuple(map(int,rng.choice([p for p in free if p not in (start,goal)])))
    alt = tuple(map(int,rng.choice(free)))
    names = list(BASE)+list(OPTIONS)
    rng.shuffle(names)
    for name in names:
        world = grid.copy()
        boot = perf_counter_ns()
        eng = AdaptivePlanner(world,**OPTIONS[name]) if name in OPTIONS else None
        setup = (perf_counter_ns()-boot)/1e6 if eng else 0
        for step,target in enumerate([goal,goal,goal,alt,goal]):
            change = step in (2,4)
            cpu = process_time_ns()
            t = perf_counter_ns()
            if change:
                (eng or world).set_obstacle(mid, step==2)
            update = (perf_counter_ns()-t)/1e6 if change else 0
            r = eng.plan(start,target) if eng else BASE[name](world,start,target)
            wall = (perf_counter_ns()-t)/1e6
            cpu_ms = (process_time_ns()-cpu)/1e6
            if eng and change:
                world.set_obstacle(mid,step==2)
            length = 0.
            turns = 0
            previous = None
            for a,b in pairwise(r.path):
                d = b[0]-a[0],b[1]-a[1]
                assert max(map(abs,d)) == 1 and world.step(a,d)==b
                length += math.hypot(*d)
                turns += previous is not None and previous != d
                previous = d
            if r.success:
                assert (r.path[0],r.path[-1]) == (start,target) and math.isclose(length,r.path_cost)
            yield dict(case=case,size=n,density=density,seed=seed,step=step,planner=name,
                       setup_ms=setup if step==0 else 0,ms=wall,cpu_ms=cpu_ms,edit_ms=update,
                       success=int(r.success),cost=r.path_cost,waypoints=len(r.path),turns=turns,
                       expanded=r.statistics.nodes_expanded,generated=r.statistics.nodes_generated,
                       peak_open=r.statistics.max_open_size,entries=len(eng._cache) if eng else 0,
                       hits=eng.hits if eng else 0,misses=eng.misses if eng else 0)


if __name__ == "__main__":
    with (OUT/"holdout.csv").open("w") as f:
        writer = None
        for seed in (7101,7102,7103,7104,7105):
            for case,n,p in [('random',19,.12),('random',41,.12),('random',41,.30),
                             ('dense',61,.40),('maze',41,None),('corridor',61,None),
                             ('dead_end',23,None),('multiple_routes',41,None),('empty',61,None)]:
                rows = list(run(case,n,seed,p))
                ref = {r['step']:r for r in rows if r['planner']=='dijkstra'}
                for r in rows:
                    truth = ref[r['step']]
                    assert truth['success']==r['success']
                    r['gap'] = r['cost']-truth['cost'] if r['success'] else None
                    if r['planner']!='greedy' and r['success']:
                        assert abs(r['gap'])<1e-8
                if writer is None:
                    writer = csv.DictWriter(f,fieldnames=list(rows[0]))
                    writer.writeheader()
                writer.writerows(rows)
                f.flush()
