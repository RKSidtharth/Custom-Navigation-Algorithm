"""Confirm the prespecified moving-insertion gate on a quiet pinned CPU."""
import csv,os,random,sys
from pathlib import Path
from algorithms.grid_search.dstar_lite import plan as dstar_motion
from algorithms.grid_search.astar import plan as astar_motion
from experiments.competition.suite import FAMILIES,execute,schedule


if __name__=='__main__':
    os.sched_setaffinity(0,{min(os.sched_getaffinity(0))})
    names=['dstar','cert','guarded_dstar','all_lengths','cert_astar']
    deferred="--deferred" in sys.argv
    reverse="--dstar-motion" in sys.argv
    if reverse:
        names=["cert","dstar","deferred_dstar"]
    if deferred:
        names=["cert","deferred_dstar"]
    grid,stream=schedule(31,'random',19)
    for name in names:
        list(execute(name,grid,stream[:4],False))
    with Path(__file__).with_name('reverse.csv' if reverse else 'deferred.csv' if deferred else 'primary.csv').open('w') as f:
        w=None
        for seed in range(6201,6221):
            for family in FAMILIES:
                grid,stream=schedule(seed,family,19,motion_reference=dstar_motion if reverse else astar_motion,limit=4)
                # A moving-robot trial requires a reachable route and changed
                # start. Preselect on independent schedule data for all methods.
                old=None
                keep=[]
                for label,s,t,edits,truth in stream[:4]:
                    keep.append(label=='move_insert' and s!=old)
                    old=s
                for rep in range(3):
                    order=list(names)
                    random.Random(seed+rep).shuffle(order)
                    for name in order:
                        for row in execute(name,grid,stream[:4],False):
                            if keep[row['step']]:
                                row.update(planner=name,seed=seed,family=family,rep=rep)
                                if w is None:
                                    w=csv.DictWriter(f,fieldnames=list(row))
                                    w.writeheader()
                                w.writerow(row)
