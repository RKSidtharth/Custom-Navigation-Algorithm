import csv
from collections import defaultdict
from pathlib import Path
from statistics import median
import numpy as np
base=Path(__file__).parent
bucket=defaultdict(dict)
for path in base.glob('run_[12]_*.csv'):
    rep=path.name.split('_')[1]
    for r in csv.DictReader(path.open()):
        key=rep,r['seed'],r['family'],r['step']
        bucket[key][r['planner']]=float(r['ms'])
with (base/'oracle_gap.csv').open('w') as f:
    w=csv.writer(f)
    w.writerow(['rep','seed','family','step','best_observed','best_ms','cert_ms','gap_ms'])
    for key,v in bucket.items():
        best=min(v,key=v.get)
        w.writerow([*key,best,v[best],v['cert'],v['cert']-v[best]])
rows=list(csv.DictReader((base/'deferred.csv').open()))
for name in ('cert','deferred_dstar'):
    x=[float(r['ms']) for r in rows if r['planner']==name]
    assert len(x)==687
    print(name,len(x),median(x),np.percentile(x,95))
