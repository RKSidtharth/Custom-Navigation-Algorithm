"""Pinned allocation audit. Same map sequences as the latency benchmark."""
import argparse
import csv
import os
import sys
from pathlib import Path
from experiments.competition.suite import execute,schedule,FAMILIES

if __name__=='__main__':
    os.sched_setaffinity(0,{min(os.sched_getaffinity(0))})
    name=sys.argv[1]
    with Path(__file__).with_name('memory_'+name+'.csv').open('w') as f:
        w=None
        for family in FAMILIES:
            grid,stream=schedule(12,family,19)
            for row in execute(name,grid,stream,True):
                row.update(family=family,planner=name)
                if w is None:
                    w=csv.DictWriter(f,fieldnames=list(row))
                    w.writeheader()
                w.writerow(row)
