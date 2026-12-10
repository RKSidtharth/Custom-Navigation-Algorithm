"""Paired family-level and reachability-stratified outcome summaries."""
import csv
from collections import defaultdict
from statistics import mean,median,stdev
import numpy as np
from experiments.tournament.analyse import read,save
rng=np.random.default_rng(1391)
rows=read('confirmation.csv')
groups=defaultdict(list)
for r in rows:
    groups[r['family'],r['event'],r['planner']].append(r)
output=[]
for (family,event,name),v in groups.items():
    b=groups[family,event,'cert']
    order=lambda r:(r['seed'],r['rep'])
    a=np.array([float(r['ms']) for r in sorted(v,key=order)])
    base=np.array([float(r['ms']) for r in sorted(b,key=order)])
    effect=[median(a[i:i+3])-median(base[i:i+3]) for i in range(0,len(a),3)]
    boot=np.mean(rng.choice(effect,(5000,len(effect))),axis=1)
    output.append(dict(family=family,event=event,planner=name,n=len(a),median_ms=median(a),
                    mean_ms=mean(a),sd_ms=stdev(a),p95_ms=np.percentile(a,95),p99_ms=np.percentile(a,99),
                    reduction_pct=100*(1-median(a)/median(base)),p95_ratio=np.percentile(a,95)/np.percentile(base,95),
                    p99_ratio=np.percentile(a,99)/np.percentile(base,99),paired_seed_difference_ms=mean(effect),
                    ci_low=np.percentile(boot,2.5),ci_high=np.percentile(boot,97.5)))
save('confirmation_summary.csv',output)
r=read('fixed.csv')
groups=defaultdict(list)
for v in r:
    groups[v['family'],v['planner'],v['status'],v['tick']=='0'].append(v)
save('fixed_stratified.csv',[dict(family=f,planner=n,status=s,cold=c,n=len(v),
         median_ms=median(float(x['ms']) for x in v),p95_ms=np.percentile([float(x['ms']) for x in v],95))
         for (f,n,s,c),v in groups.items()])
for v in output:
    if v['planner']=='direct' and v['event']=='cold':
        print(v['family'],round(v['median_ms'],3),round(v['reduction_pct'],1),round(v['ci_low'],3),round(v['ci_high'],3))
