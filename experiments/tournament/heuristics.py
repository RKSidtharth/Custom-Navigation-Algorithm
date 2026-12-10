"""Fresh admissible A* heuristics under the same eight-neighbor cost model."""
import csv,math
from time import perf_counter_ns
from algorithms.grid_search import astar
from experiments.tournament.grid import world,OUT
from experiments.benchmark.challenges import oracle

if __name__=='__main__':
    with (OUT/'heuristics.csv').open('w') as f:
        w=csv.writer(f)
        w.writerow(['seed','family','heuristic','ms','expanded','reachable','cost'])
        for seed in range(9101,9109):
            for family in ('empty','maze','rooms','random15','random40'):
                g,s,t=world(family,seed,25)
                truth=oracle(g._occupancy,s).get(t)
                for name,h in [('octile',None),('euclidean',math.dist),('zero',lambda a,b:0)]:
                    start=perf_counter_ns()
                    r=astar.plan(g,s,t,heuristic=h)
                    ms=(perf_counter_ns()-start)/1e6
                    assert r.success==(truth is not None) and (not r.success or math.isclose(r.path_cost,truth))
                    w.writerow([seed,family,name,ms,r.statistics.nodes_expanded,int(r.success),r.path_cost])
