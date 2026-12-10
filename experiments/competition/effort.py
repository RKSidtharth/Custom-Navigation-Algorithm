"""Separate call-count replay. Counts are not used as uninstrumented timings."""
import csv,sys
from pathlib import Path
from collections import Counter
from experiments.competition.suite import execute,schedule
from core.grid_map import GridMap
from core.priority_queue import PriorityQueue
from algorithms.grid_search.dstar_lite import DStarLite
from core.geometry import octile,grid_heuristic


def profile_one(name,grid,stream):
    codes={GridMap.step.__code__:'step_calls',GridMap.free.__code__:'occupancy_calls',
           PriorityQueue.set.__code__:'queue_insertions',PriorityQueue.pop.__code__:'queue_removals',
           DStarLite._update_vertex.__code__:'vertex_updates',octile.__code__:'octile_calls',
           DStarLite._key.__code__:'key_evaluations'}
    counts=Counter()
    # The suite validates results after the timed 'end' marker. Capture only
    # events between the request start and end markers of execute().
    target=execute.__code__
    counting=False
    lines=Path(target.co_filename).read_text().splitlines()
    begin=next(i for i,v in enumerate(lines,1) if v.strip()=='start=perf_counter_ns()')
    finish=next(i for i,v in enumerate(lines,1) if v.strip()=='end=perf_counter_ns()')
    def watch(frame,event,arg):
        nonlocal counting
        if frame.f_code is target and event=='line':
            if frame.f_lineno==begin:
                counting=True
            if frame.f_lineno==finish:
                counting=False
        if counting and event=='call' and frame.f_code in codes:
            counts[codes[frame.f_code]]+=1
        if frame.f_code is target:
            return watch
    gen=execute(name,grid,stream,False)
    for _ in stream:
        counts.clear()
        sys.settrace(watch)
        try:
            row=next(gen)
        finally:
            sys.settrace(None)
        yield row,{key:counts[key] for key in codes.values()}


if __name__=='__main__':
    with Path(__file__).with_name('operations.csv').open('w') as f:
        w=None
        for family in ('random','empty','maze','corridor'):
            grid,stream=schedule(3811,family,19)
            for name in ('dstar','jps','original','all_lengths','cert','astar'):
                for row,counters in profile_one(name,grid,stream):
                    counters.update(family=family,planner=name,step=row['step'],label=row['label'])
                    if w is None:
                        w=csv.DictWriter(f,fieldnames=list(counters))
                        w.writeheader()
                    w.writerow(counters)
