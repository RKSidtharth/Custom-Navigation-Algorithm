"""Replay the exact primary schedule under separate allocation instrumentation."""
import csv
from pathlib import Path
from experiments.competition.bytes_audit import measure
from experiments.competition.suite import FAMILIES,schedule

if __name__=='__main__':
    with Path(__file__).with_name('primary_memory.csv').open('w') as f:
        w=csv.writer(f)
        w.writerow(['planner','family','seed','step','state_bytes','envelope_bytes','rss_bytes'])
        for seed in range(6201,6221):
            for family in FAMILIES:
                grid,stream=schedule(seed,family,19)
                for name in ('cert','dstar'):
                    prev=0
                    for step,label,state,cache,peak,temp,rss,base,length in measure(name,grid.copy(),stream[:4],0):
                        w.writerow([name,family,seed,step,state,max(state,prev+peak),rss])
                        prev=state
