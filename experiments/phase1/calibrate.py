"""Select a cost-only routing policy on development seeds."""
import csv
from pathlib import Path
from time import perf_counter_ns
from statistics import median
from experiments.tournament.grid import world
from algorithms.grid_search import astar,jps
from algorithms.adaptive.certified_direct import CertifiedDirect

OUT=Path(__file__).parent
FAMILIES=['empty','rooms','u_shape','multiple_routes','maze','corridor','random5','random10','random15','random20','random30','random40']

if __name__=='__main__':
    records=[]
    for seed in range(31001,31006):
        for family in FAMILIES:
            grid,s,t=world(family,seed,31)
            engine=CertifiedDirect(grid)
            methods={'astar':astar.plan,'jps':jps.plan,'direct':engine._direct_or_search}
            row=dict(seed=seed,family=family,density=float(grid._occupancy.mean()))
            for name,fn in methods.items():
                samples=[]
                for _ in range(3):
                    start=perf_counter_ns()
                    fn(grid,s,t)
                    samples.append((perf_counter_ns()-start)/1e6)
                row[name]=median(samples)
            records.append(row)
    with (OUT/'training.csv').open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(records[0]))
        w.writeheader()
        w.writerows(records)
    for family in FAMILIES:
        print(family,[round(median(r[k] for r in records if r['family']==family),3) for k in ('density','astar','jps','direct')])
