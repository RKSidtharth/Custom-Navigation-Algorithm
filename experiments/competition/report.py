"""Summarize the recorded competition; no planner runs in this script."""
import csv,math
from collections import defaultdict
from pathlib import Path
from statistics import mean,median,stdev
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
out=Path(__file__).parent
docs=Path('docs')


def read(p):
    with p.open() as f:
        return list(csv.DictReader(f))


def stats(rows):
    x=[float(r['ms']) for r in rows]
    return dict(n=len(x),mean=mean(x),median=median(x),sd=stdev(x),p95=np.percentile(x,95),
                p99=np.percentile(x,99),miss10=sum(t>10 for t in x)/len(x),
                reachable=mean(int(r['success']) for r in rows))


def write(p,rows):
    with p.open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


allrows=[]
for p in sorted(out.glob('run_[12]_*.csv')):
    rows=read(p)
    assert len(rows)==1216,p
    allrows.extend(dict(r,rep=p.name.split('_')[1]) for r in rows)
assert len(allrows)==21888
groups=defaultdict(list)
for r in allrows:
    groups[r['planner'],r['label']].append(r)
    groups[r['planner'],'all'].append(r)
write(out/'suite_summary.csv',[dict(planner=n,label=l,**stats(v)) for (n,l),v in sorted(groups.items())])
primary=read(out/'primary.csv')
assert len({r['seed'] for r in primary})==20
pgroup=defaultdict(list)
for r in primary:
    pgroup[r['planner']].append(r)
measure={n:stats(v) for n,v in pgroup.items()}
write(out/'primary_summary.csv',[dict(planner=n,**v) for n,v in measure.items()])
lines=['# Performance acceptance','', 'Held-out confirmation: 20 seeds, three repetitions, eight map families, eligible requests require a changed start along a reachable previous route and one newly occupied cell. Selection uses the independent schedule before executing any method. Goal fixed. Includes update, returned path and fallback cost. Pooled quantiles are descriptive.','',
       '| Planner | Requests | Mean ms | Median ms | P95 ms | P99 ms |','|---|---:|---:|---:|---:|---:|']
for n,v in measure.items():
    lines.append(f"| {n} | {v['n']} | {v['mean']:.4f} | {v['median']:.4f} | {v['p95']:.4f} | {v['p99']:.4f} |")
ratio=measure['cert']['median']/measure['dstar']['median']
byseed=[]
for s in range(6201,6221):
    m=[median(float(r['ms']) for r in pgroup[n] if int(r['seed'])==s) for n in ('cert','dstar')]
    byseed.append(1-m[0]/m[1])
rng=np.random.default_rng(543)
lo,hi=np.percentile(np.median(rng.choice(byseed,(15000,20)),axis=1),[2.5,97.5])
k=min(sum(v>0 for v in byseed),sum(v<0 for v in byseed))
p=min(1,2*sum(math.comb(20,i) for i in range(k+1))/2**20)
lines+=['',f'Pooled median reduction {100*(1-ratio):.1f}%. Median paired seed reduction {100*median(byseed):.1f}% (seed-block bootstrap 95% interval {100*lo:.1f}–{100*hi:.1f}%). Exact two-sided sign-test p={p:.6g}. Repetitions are not independent seeds. Same feasibility and oracle costs on every request. The software latency part of the primary gate '+('passed.' if ratio<=.8 and measure['cert']['p95']<=measure['dstar']['p95'] else 'did not pass.'),'','See EQUAL_MEMORY_BENCHMARK.md for the separately measured budget. The envelope is empirical. A process-wide 1 MiB cap is infeasible with this interpreter. Actual robot suitability is unresolved.']
(docs/'PERFORMANCE_ACCEPTANCE_REPORT.md').write_text('\n'.join(lines)+'\n')
# Map-scale and cache budget curves. Add previous persistent state to request
# allocations, and never use less than current retained-state size.
envelopes=defaultdict(int)
resident=defaultdict(int)
for p in out.glob('bytes_*.csv'):
    prev=0
    for r in read(p):
        if r['step']=='0': prev=0
        key=r['planner'],int(r['capacity'])
        state=int(r['persistent_bytes'])
        envelopes[key]=max(envelopes[key],state,prev+int(r['request_peak_bytes']))
        resident[key]=max(resident[key],int(r['rss_bytes']))
        prev=state
times=defaultdict(list)
for r in read(out/'budget_time.csv'):
    times[r['planner'],int(r['cap'])].append(float(r['ms']))
table=[dict(planner=n,capacity=c,envelope_bytes=b,rss_bytes=resident[n,c],median_ms=median(times[n,c])) for (n,c),b in sorted(envelopes.items())]
write(out/'budget_summary.csv',table)
lines=['# Equal-memory eligibility and time','', 'All methods receive the same budget test. The engine graph is sized recursively with object identity deduplication, including its private grid; callable closures and runtime globals are excluded. The envelope is max(current retained state, previous retained state plus traced request allocations). This can double-count overlapping storage; untraced native allocations can also escape it. Absolute resident bytes come from Linux statm; run_* files also include process high-water RSS. Shared source map and runtime are outside the algorithm envelope. No essential D* Lite states were evicted.','',
       '| Budget KiB | Fastest eligible sampled setting | Median ms |','|---:|---|---:|']
for budget in (64,256,1024,4096,16384):
    fits=[r for r in table if r['envelope_bytes']<=budget*1024]
    if fits:
        best=min(fits,key=lambda r:r['median_ms'])
        lines.append(f"| {budget} | {best['planner']} (capacity {best['capacity']}) | {best['median_ms']:.3f} |")
    else: lines.append(f'| {budget} | none | — |')
lines+=['','See budget_summary.csv for every setting, including ones that exceed a budget. Capacity 0 in this table identifies methods with no configurable ray cache. Cache and route deep size plus actual RSS samples are in bytes_*.csv. Four cache capacities, eight matched streams, 19×19 maps. Increased budget permits another viable configuration; the original D* Lite does not spend spare bytes to gain speed. These are measured feasibility envelopes and timing samples, not allocator-enforced limits.']
(docs/'EQUAL_MEMORY_BENCHMARK.md').write_text('\n'.join(lines)+'\n')
fig,ax=plt.subplots(figsize=(8,5),layout='constrained')
for n in sorted({r['planner'] for r in table}):
    rs=[r for r in table if r['planner']==n]
    ax.plot([r['envelope_bytes']/1024 for r in rs],[r['median_ms'] for r in rs],'o-',label=n)
ax.set(xlabel='Measured algorithm allocation envelope (KiB)',ylabel='Median request latency (ms)',title='Matched memory and latency runs, 19 × 19 grids')
ax.legend()
fig.savefig(out/'budget.png',dpi=140)
print('\n'.join((docs/'PERFORMANCE_ACCEPTANCE_REPORT.md').read_text().splitlines()[-5:]))
