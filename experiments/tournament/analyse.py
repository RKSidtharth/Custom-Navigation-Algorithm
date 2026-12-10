"""Per-family distributions and paired seed bootstrap relative to the original."""
import csv
from collections import defaultdict
from statistics import median,mean,stdev
import numpy as np
from experiments.tournament.grid import OUT


def read(file):
    with (OUT/file).open() as f:
        return list(csv.DictReader(f))


def save(name,rows):
    with (OUT/name).open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def quant(v,p):
    return float(np.percentile(v,p))


def summarise(file):
    data=read(file+'.csv')
    groups=defaultdict(list)
    for row in data:
        groups[row['family'],row['planner']].append(row)
        groups['ALL',row['planner']].append(row)
    out=[]
    rng=np.random.default_rng(479)
    for (family,name),rows in sorted(groups.items()):
        base=groups[family,'cert']
        x=[float(r['ms']) for r in rows if r['ms']]
        b=[float(r['ms']) for r in base if r['ms']]
        seed_effect=[]
        for seed in sorted({r['seed'] for r in rows}):
            a1=[float(r['ms']) for r in rows if r['seed']==seed and r['ms']]
            b1=[float(r['ms']) for r in base if r['seed']==seed and r['ms']]
            if a1 and b1:
                seed_effect.append(median(a1)-median(b1))
        sample=rng.choice(seed_effect,(3000,len(seed_effect))).mean(axis=1)
        gaps=[float(r['gap']) for r in rows if r.get('gap')]
        valid=[r for r in rows if r.get('cost')]
        out.append(dict(family=family,planner=name,n=len(x),mean_ms=mean(x),median_ms=median(x),
                 p95_ms=quant(x,95),p99_ms=quant(x,99),sd_ms=stdev(x),miss10=sum(v>10 for v in x),
                 median_ratio=median(x)/median(b),pct_change=100*(median(x)/median(b)-1),
                 p95_ratio=quant(x,95)/quant(b,95),p99_ratio=quant(x,99)/quant(b,99),
                 paired_seed_mean_diff_ms=mean(seed_effect),ci95_low=quant(sample,2.5),ci95_high=quant(sample,97.5),
                 success_fraction=len(valid)/len(rows),mean_returned_cost=mean(float(r['cost']) for r in valid) if valid else '',
                 mean_optimality_gap=mean(gaps) if gaps else ''))
    save(file+'_summary.csv',out)
    return out


if __name__=='__main__':
    fixed=summarise('fixed')
    closed=summarise('closed')
    for f,items in [('fixed',fixed),('closed',closed)]:
        print(f,[(v['planner'],round(v['median_ms'],3),round(v['p95_ms'],3)) for v in items if v['family']=='ALL'])
    for file,col in [('closed','ms'),('free_motion','plan_ms')]:
        groups=defaultdict(list)
        for r in read(file+'.csv'):
            groups[r['family'],r['planner'],r['seed']].append(r)
        out=[]
        for (family,name,seed),rows in groups.items():
            final=rows[-1]
            x=[float(r[col]) for r in rows if r[col]]
            out.append(dict(family=family,planner=name,seed=seed,final=final['status'],ticks=len(rows),
                            total_planning_ms=sum(x),distance=final.get('travel',final.get('travelled')),
                            turns=final['turns'],occupied_events=int(final['status']=='occupied_by_event'),
                            min_clearance=final.get('clearance_lower_cells',''),deadline_misses=sum(v>10 for v in x)))
        save(file+'_episodes.csv',out)
        for n in ('cert','direct','astar','dstar','theta_star','rrt','rrt_star'):
            rr=[v for v in out if v['planner']==n]
            if rr:
                print(file,n,sum(v['final']=='arrived' for v in rr),len(rr))
