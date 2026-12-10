"""Independent allocation, GC and operation replay. Offline checks excluded."""
import csv,gc,tracemalloc
from time import perf_counter_ns
from collections import Counter
from itertools import pairwise
from benchmarks.day2_profile import measure_profile
from experiments.competition.bytes_audit import deep_size,rss
from experiments.tournament.grid import METHODS,world,Runner,OUT
from experiments.tournament.continuous import scene_for
from experiments.tournament.motion import clearance


if __name__=='__main__':
    with (OUT/'instrument.csv').open('w') as f:
        w=csv.writer(f)
        w.writerow('family planner step retained_bytes trace_peak_bytes net_live_blocks rss_bytes gc_ns occupancy_calls step_calls queue_pushes queue_pops los_calls min_clearance_lower_cells'.split())
        for family in ('empty','random15','rooms','maze'):
            grid,s,t=world(family,111,25)
            for name in [*METHODS,'direct']:
                mem=prof=None
                mirror=grid.copy()
                for index,edits in enumerate([[],[],[((2,3),True)],[((2,3),False)]]):
                    clock={}
                    def observe(phase,info):
                        if phase=='start':
                            clock['begin']=perf_counter_ns()
                        else:
                            clock['total']=clock.get('total',0)+perf_counter_ns()-clock.get('begin',perf_counter_ns())
                    gc.callbacks.append(observe)
                    tracemalloc.start()
                    try:
                        if mem is None:
                            mem=Runner(name,grid,s,t)
                        r,_=mem.request(s,t,edits)
                        cur,peak=tracemalloc.get_traced_memory()
                        count=sum(v.count for v in tracemalloc.take_snapshot().statistics('filename'))
                    finally:
                        tracemalloc.stop()
                        gc.callbacks.remove(observe)
                    if prof is None:
                        prof=Runner(name,grid,s,t)
                    _,ops,_=measure_profile(lambda:prof.request(s,t,edits)[0])
                    for e in edits:
                        mirror.set_obstacle(*e)
                    scene=scene_for(mirror)
                    clear=min((clearance(scene,a[::-1],b[::-1]) for a,b in pairwise(r.path)),default=None)
                    w.writerow([family,name,index,deep_size(mem.engine),peak,count,rss(),clock.get('total',0),
                                *(ops.get(k,0) for k in ('occupancy_calls','grid_step_calls','queue_push_calls','queue_pop_calls','visibility_calls')),clear])
