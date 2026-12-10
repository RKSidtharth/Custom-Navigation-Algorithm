"""Isolated, instrumented memory envelopes. Timings are collected separately."""
import csv
import os
import sys
from itertools import pairwise
from pathlib import Path
from types import FunctionType
import tracemalloc
import numpy as np
from algorithms.adaptive.adaptive_planner import AdaptivePlanner
from algorithms.adaptive.certified_suffix import CertifiedSuffix
from algorithms.grid_search.dstar_lite import DStarLite
from experiments.competition.suite import schedule,FAMILIES


def deep_size(obj,seen=None):
    if seen is None:
        seen=set()
    if id(obj) in seen or isinstance(obj,(type,FunctionType)):
        return 0
    seen.add(id(obj))
    size=sys.getsizeof(obj)
    if isinstance(obj,dict):
        return size+sum(deep_size(k,seen)+deep_size(v,seen) for k,v in obj.items())
    if isinstance(obj,(tuple,list,set)):
        return size+sum(deep_size(v,seen) for v in obj)
    if hasattr(obj,'__dict__'):
        return size+deep_size(vars(obj),seen)
    return size


def rss():
    return int(Path('/proc/self/statm').read_text().split()[1])*os.sysconf('SC_PAGE_SIZE')


def measure(name,grid,stream,cap):
    e=None
    before=rss()
    # Allocation tracing starts before engine construction. Output, reference,
    # and recursive byte accounting are kept outside each request measurement.
    for step,(label,s,t,edits,_) in enumerate(stream):
        tracemalloc.start()
        if step==0 or (name=='dstar' and e.goal!=t):
            if name=='dstar':
                e=DStarLite(grid,s,t)
            elif name=='cert':
                e=CertifiedSuffix(grid)
            else:
                e=AdaptivePlanner(grid,capacity=cap,min_length=0 if name=='all_lengths' else 8)
        elif name=='dstar' and e.start!=s:
            e.move_start(s)
        for p,b in edits:
            e.set_obstacle(p,b)
        r=e.plan() if name=='dstar' else e.plan(s,t)
        current,peak=tracemalloc.get_traced_memory()
        tracemalloc.stop()
        resident=rss()
        for p,b in edits:
            grid.set_obstacle(p,b)
        state=deep_size(e)
        cache=deep_size(getattr(e,'_cache',getattr(e,'route',())))
        yield [step,label,state,cache,peak,peak-current,resident,before,len(r.path)]


if __name__=='__main__':
    os.sched_setaffinity(0,{min(os.sched_getaffinity(0))})
    name=sys.argv[1]
    with Path(__file__).with_name('bytes_'+name+'.csv').open('w') as f:
        w=csv.writer(f)
        w.writerow('planner capacity family seed step label persistent_bytes cache_or_route_bytes request_peak_bytes temporary_above_end_bytes rss_bytes initial_rss_bytes waypoints'.split())
        for cap in ((32,128,512,8192) if name in ('original','all_lengths') else (0,)):
            for seed in (3801,3802):
                for family in ('random','empty','maze','corridor'):
                    grid,stream=schedule(seed,family,19)
                    for row in measure(name,grid,stream,cap):
                        w.writerow([name,cap,family,seed,*row])
