"""Deterministic geometry replay, independent from latency measurement."""
import csv
from pathlib import Path
from experiments.competition.suite import FAMILIES,schedule,execute
if __name__=='__main__':
    with Path(__file__).with_name('quality.csv').open('w') as f:
        w=csv.writer(f)
        w.writerow(['planner','seed','family','step','reachable','cost','waypoints','clearance_lower_cells'])
        for seed in range(3801,3809):
            for family in FAMILIES:
                grid,stream=schedule(seed,family,19)
                for name in ('cert','dstar','jps','original','all_lengths','astar','cert_astar','cert_disabled','guarded_dstar'):
                    for r in execute(name,grid,stream,False,geometry=True):
                        w.writerow([name,seed,family,r['step'],r['success'],r['cost'],r['waypoints'],r['clearance_lower_cells']])
