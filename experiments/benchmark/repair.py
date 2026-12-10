"""Fixed-goal edit stream to compare stateful D* Lite and JPS."""
from pathlib import Path
from time import perf_counter_ns
import csv, random
from algorithms.grid_search.dstar_lite import DStarLite
from algorithms.grid_search.dijkstra import plan
from algorithms.adaptive.adaptive_planner import AdaptivePlanner
from environments.grid_generator import generate

if __name__=='__main__':
    with Path(__file__).with_name('repair.csv').open('w') as f:
        w=csv.writer(f)
        w.writerow(['seed','step','planner','edits','ms','success','cost'])
        for seed in range(1701,1711):
            g,s,t=generate('random',width=39,height=39,density=.17,seed=seed)
            rng=random.Random(seed)
            engines={}
            for step in range(7):
                edits=[]
                for i in range([0,1,4,16,1,4,16][step]):
                    p=rng.randrange(1,38),rng.randrange(1,38)
                    b=g.free(p)
                    g.set_obstacle(p,b)
                    edits.append((p,b))
                truth=plan(g,s,t)
                names=['dstar_lite','original','all_lengths']
                rng.shuffle(names)
                for n in names:
                    before=perf_counter_ns()
                    if step==0:
                        engines[n]=DStarLite(g,s,t) if n=='dstar_lite' else AdaptivePlanner(g,min_length=8 if n=='original' else 0)
                    eng=engines[n]
                    for p,b in edits:
                        eng.set_obstacle(p,b)
                    r=eng.plan() if n=='dstar_lite' else eng.plan(s,t)
                    elapsed=(perf_counter_ns()-before)/1e6
                    assert r.success==truth.success and (not r.success or abs(r.path_cost-truth.path_cost)<1e-8)
                    w.writerow([seed,step,n,len(edits),elapsed,int(r.success),r.path_cost])
