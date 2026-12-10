"""Paired workload summaries and figures from holdout.csv."""
import csv, json, math
from collections import defaultdict
from pathlib import Path
from statistics import mean,median,stdev
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
out=Path(__file__).parent
rows=list(csv.DictReader((out/'holdout.csv').open()))
by=defaultdict(list)
for r in rows:
    by[r['planner']].append(r)
report=['# Paired benchmark on held-out queries','',
        'Nine configurations × 45 map/seed schedules × five requests. The reference was fresh Dijkstra. Times below include map-copy setup on the first request and planner-side edits. Wall times exclude validation. All successful paths passed edge, endpoint and cost checks. Dataset geometry can repeat for deterministic generators. CPU, edits, frontier counts, gaps, and cache entries are in the raw CSV.','',
        '| Planner | n | Reachable | Mean ms | Median ms | SD ms | Median expansions |','|---|---:|---:|---:|---:|---:|---:|']
def total(r):
    return float(r['ms'])+float(r['setup_ms'])
for n,v in by.items():
    x=list(map(total,v))
    report.append(f"| {n} | {len(v)} | {sum(int(r['success']) for r in v)} | {mean(x):.3f} | {median(x):.3f} | {stdev(x):.3f} | {median(int(r['expanded']) for r in v):g} |")
report+=['','For the five independent seed schedules, sum work across the nine map configurations and five requests, then compare paired times. The mean difference is original minus comparator in milliseconds per full seed schedule. Percentile intervals resample the five seed blocks with replacement. The exact two-sided sign test has low power (minimum p=0.0625). The intervals are descriptive and conditional on this synthetic map mix.','',
         '| Comparator | Mean difference ms | Bootstrap 95% interval | Sign-test p |','|---|---:|---:|---:|']
rng=np.random.default_rng(701)
for n in ['astar','jps','all_lengths','no_cache','flush']:
    d=np.array([sum(total(r) for r in by['original'] if r['seed']==str(s))-sum(total(r) for r in by[n] if r['seed']==str(s)) for s in range(7101,7106)])
    lo,hi=np.percentile(rng.choice(d,(10000,len(d))).mean(axis=1),[2.5,97.5])
    k=min(sum(d>0),sum(d<0))
    p=min(1,2*sum(math.comb(len(d),i) for i in range(k+1))/2**len(d))
    report.append(f'| {n} | {mean(d):.1f} | [{lo:.1f}, {hi:.1f}] | {p:.4f} |')
report+=['','A timeout cutoff was not configured. Unreachable queries are legitimate outcomes. See profiles.json for cold/warm traced peak allocations on separate runs. Tracemalloc excludes warm pre-existing cache bytes. Queue pushes equal generated states in shared best-first, as each relaxation pushes one entry. There is no explicit CLOSED container. Unique popped states are a proxy only. Continuous planners and Theta* use different path models; see the separate Day 2 sampling and visibility results. D* Lite’s stateful repair appears separately in results/day2/dynamic.csv.','',
         'Median elapsed ms by query type','',
         '| Step | JPS | Original | All lengths |','|---|---:|---:|---:|']
for i,label in enumerate(['cold','warm','insert obstacle','change goal','restore obstacle and goal']):
    report.append('| '+label+' | '+' | '.join(f"{median(total(r) for r in by[n] if r['step']==str(i)):.3f}" for n in ('jps','original','all_lengths'))+' |')
Path('docs/BASELINE_VS_CUSTOM_ALGORITHM_REPORT.md').write_text('\n'.join(report)+'\n')
fig,axes=plt.subplots(2,4,figsize=(17,8),layout='constrained')
names=['astar','jps','original','all_lengths','no_cache','flush']
for ax,(key,title) in zip(axes.flat,[('ms','Median latency (ms)'),('expanded','Median popped nodes'),('cost','Median reachable cost'),('memory','Cold peak Python bytes¹'),('success','Reachability (%)'),('edit','Median edited request (ms)'),('size','Original by grid width (ms)'),('density','Original by random density (ms)')]):
    labels=names
    if key=='memory':
        profiles=json.loads((out/'profiles.json').read_text())
        labels=['jps','original','all_lengths']
        vals=[median(r['traced_peak_bytes'] for r in profiles if r['mode']=='memory' and r['phase']=='cold' and r['planner']==n) for n in labels]
    elif key in ('size','density'):
        labels=sorted({r[key] for r in by['original'] if r[key]},key=float)
        vals=[median(total(r) for r in by['original'] if r[key]==k) for k in labels]
    else:
        vals=[]
        for n in labels:
            v=by[n]
            if key=='edit': v=[r for r in v if r['step'] in ('2','4')]
            vals.append(mean(int(r['success']) for r in v)*100 if key=='success' else median(total(r) for r in v) if key in ('ms','edit') else median(float(r[key]) for r in v if r[key]))
    ax.bar(labels,vals,color='#277181')
    ax.set_title(title)
    ax.tick_params(axis='x',labelrotation=45)
fig.suptitle('Held-out grid experiments   |   ¹ Separate three-map allocation profiles')
fig.savefig(out/'comparisons.png',dpi=130)
