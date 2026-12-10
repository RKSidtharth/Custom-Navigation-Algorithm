"""Run as python -m experiments.competition.suite NAME OUTPUT [--memory] [--dev]."""
import argparse
import csv
import os
import resource
import sys
import tracemalloc
from itertools import pairwise
from math import hypot,isclose
from pathlib import Path
from random import Random
from time import perf_counter_ns
import numpy as np
from core.grid_map import GridMap
from environments.grid_generator import generate
from algorithms.grid_search import astar,jps
from algorithms.grid_search.dstar_lite import DStarLite
from algorithms.adaptive.adaptive_planner import AdaptivePlanner
from experiments.benchmark.challenges import oracle

FAMILIES=('random','maze','empty','corridor','dense','multiple_routes','dead_end','sparse')


def schedule(seed,family,n,*,motion_reference=astar.plan,limit=None):
    g,s,t=generate('random' if family=='sparse' else family,width=n,height=n,seed=seed,
                   density=.09 if family=='sparse' else None)
    initial=g.copy()
    rng=Random(seed)
    # Compute all edits and robot motion from an independent fixed reference.
    cells=list(np.ndindex(g.shape))
    streams=[]
    for label,k in [('initial',0),('repeat',0),('move_insert',1),('move_insert',1),
                    ('on_path',1),('near_path',1),('far_path',1),('cluster',8),
                    *[('distributed',i) for i in (2,4,8,16,32,64)],('new_start',0),
                    ('new_goal',0),('both_new',0),('major',n*n//5),('disconnect',0)]:
        if limit is not None and len(streams)>=limit:
            break
        ref=motion_reference(g,s,t)
        if label=='move_insert' and len(ref.path)>2:
            s=ref.path[1]
        if label in ('new_start','both_new'):
            s=rng.choice([p for p in cells if g.free(p) and p!=t])
        if label in ('new_goal','both_new'):
            t=rng.choice([p for p in cells if g.free(p) and p!=s])
        pool=[p for p in cells if p not in (s,t)]
        rng.shuffle(pool)
        if label=='move_insert':
            pool=[p for p in pool if g.free(p)]
        if label=='on_path' and len(ref.path)>2:
            pool=[ref.path[len(ref.path)//2]]
        if label in ('near_path','far_path') and ref.path:
            pool.sort(key=lambda p:min(max(abs(p[0]-v[0]),abs(p[1]-v[1])) for v in ref.path),
                      reverse=label=='far_path')
        if label=='cluster':
            center=pool[0]
            pool.sort(key=lambda p:max(abs(p[0]-center[0]),abs(p[1]-center[1])))
        edits=[(p,bool(g.free(p))) for p in pool[:k]]
        if label=='disconnect':
            edits=[(p,True) for p in pool if max(abs(p[0]-t[0]),abs(p[1]-t[1]))==1 and g.free(p)]
        for p,b in edits:
            g.set_obstacle(p,b)
        optimum=oracle(g._occupancy,s).get(t)
        streams.append((label,s,t,edits,optimum))
    return initial,streams


def execute(name,initial,stream,memory,geometry=False):
    grid=initial.copy()
    eng=None
    old_goal=None
    if memory:
        tracemalloc.start()
    try:
        for step,(label,s,t,edits,truth) in enumerate(stream):
            if memory:
                tracemalloc.reset_peak()
            start=perf_counter_ns()
            if step==0 and name in ('original','all_lengths'):
                eng=AdaptivePlanner(grid,min_length=8 if name=='original' else 0)
            if name=='deferred_dstar' and step==0:
                from experiments.competition.guarded_dstar import DeferredDStar
                eng=DeferredDStar(grid)
            if name=='guarded_dstar':
                if step==0:
                    from experiments.competition.guarded_dstar import GuardedDStar
                    eng=GuardedDStar(grid)
                eng.query_endpoints(s,t)
            if step==0 and name.startswith('cert'):
                from algorithms.adaptive.certified_suffix import CertifiedSuffix
                eng=CertifiedSuffix(grid,backend='astar' if name=='cert_astar' else 'jps',
                                    reuse=name!='cert_disabled')
            if name=='dstar' and (eng is None or old_goal!=t):
                eng=DStarLite(grid,s,t)
            elif name=='dstar' and eng.start!=s:
                eng.move_start(s)
            init=perf_counter_ns()
            for p,b in edits:
                if eng:
                    eng.set_obstacle(p,b)
                else:
                    grid.set_obstacle(p,b)
            update=perf_counter_ns()
            if name=='dstar':
                r=eng.plan()
            elif eng:
                r=eng.plan(s,t)
            else:
                r=(astar if name=='astar' else jps).plan(grid,s,t)
            end=perf_counter_ns()
            current,peak=tracemalloc.get_traced_memory() if memory else ('','')
            # Maintain an independent occupancy mirror for validation and goal resets.
            if eng:
                for p,b in edits:
                    grid.set_obstacle(p,b)
            actual=0.
            for a,b in pairwise(r.path):
                d=b[0]-a[0],b[1]-a[1]
                assert max(map(abs,d))==1 and grid.step(a,d)==b
                actual+=hypot(*d)
            assert r.success==(truth is not None)
            if r.success:
                assert r.path[0]==s and r.path[-1]==t and isclose(actual,truth) and isclose(r.path_cost,truth)
            clearance = ""
            if geometry and r.success:
                # Include occupied cell squares and the map boundary. Sample at
                # eight subdivisions; distance is 1-Lipschitz, giving a bound.
                points=np.asarray(r.path,dtype=float)
                segments=points[1:]-points[:-1]
                offsets=np.arange(8)/8
                samples=np.concatenate(((points[:-1,None,:]+segments[:,None,:]*offsets[None,:,None]).reshape(-1,2),points[-1:]))
                limit=(max((hypot(*d) for d in segments),default=0))/16
                occupied=np.argwhere(grid._occupancy)
                nearest=min(float(np.min(samples+.5)),float(np.min(np.asarray(grid.shape)-.5-samples)))
                for i in range(0,len(occupied),64):
                    delta=np.maximum(np.abs(samples[:,None,:]-occupied[None,i:i+64,:])-.5,0)
                    nearest=min(nearest,float(np.sqrt(np.min(np.sum(delta**2,axis=2)))))
                clearance=max(0,nearest-limit)
            old_goal=t
            yield dict(step=step,label=label,edits=len(edits),init_ms=(init-start)/1e6,
                       update_ms=(update-init)/1e6,plan_ms=(end-update)/1e6,ms=(end-start)/1e6,
                       expanded=r.statistics.nodes_expanded,generated=r.statistics.nodes_generated,
                       hits=getattr(eng,'hits',''),misses=getattr(eng,'misses',''),
                       evicted=getattr(eng,'invalidated',''),mode=getattr(eng,'mode',''),
                       success=int(r.success),cost=r.path_cost,waypoints=len(r.path),
                       clearance_lower_cells=clearance,
                       alloc_bytes=current,peak_bytes=peak,
                       rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
    finally:
        if memory:
            tracemalloc.stop()


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('name')
    p.add_argument('output')
    p.add_argument('--dev',action='store_true')
    p.add_argument('--memory',action='store_true')
    args=p.parse_args()
    os.sched_setaffinity(0,{min(os.sched_getaffinity(0))})
    seeds=range(11,13) if args.dev else range(3801,3809)
    with open(args.output,'w') as f:
        writer=None
        for seed in seeds:
            for family in FAMILIES:
                grid,stream=schedule(seed,family,19)
                for row in execute(args.name,grid,stream,args.memory):
                    row.update(seed=seed,family=family,planner=args.name)
                    if writer is None:
                        writer=csv.DictWriter(f,fieldnames=list(row))
                        writer.writeheader()
                    writer.writerow(row)
                f.flush()
