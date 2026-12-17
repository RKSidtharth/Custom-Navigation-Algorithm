import csv
from collections import Counter
from statistics import median
import numpy as np
from experiments.phase5.bench import OUT

METHODS = ('restricted','cautious','integrated')


def load():
    tables = {m:{} for m in METHODS}
    for filename in ['runs.csv','cautious.csv']:
        with (OUT/filename).open() as f:
            for row in csv.DictReader(f):
                seed = int(row['seed'])
                bucket = tables[row['method']]
                assert seed not in bucket
                bucket[seed] = row
    for table in tables.values():
        assert set(table)==set(range(50000,55100))
    for i in tables['integrated']:
        assert len({tuple(table[i][key] for key in ['layout','noise','lag']) for table in tables.values()})==1
    return tables


def report(tables):
    print('Phase 5   |   Warehouse simulation   |   5,100 matched seeds per method')
    common = [i for i in tables['integrated'] if all(t[i]['status']=='arrival' for t in tables.values())]
    print('Median ticks include three goal dwell ticks on',len(common),'shared successes.\n')
    print('Method         Arrived   Moving hits   Stopped hits   Timeout   Median ticks')
    for method,table in tables.items():
        c = Counter(row['status'] for row in table.values())
        print(f"{method:12} {c['arrival']:9} {c['moving_contact']:13} {c['stationary_contact']:14} {c['timeout']:9} {median(int(table[i]['ticks']) for i in common):14.1f}")
    print('\nArrival rates by layout in percent')
    for layout,label in enumerate(['Straight','Single offset','Alternating offsets']):
        print(f'{label:20}',end='')
        for method,table in tables.items():
            group = [r for r in table.values() if int(r['layout'])==layout]
            print(f"   {method} {100*sum(r['status']=='arrival' for r in group)/len(group):.2f}",end='')
        print()
    integrated = tables['integrated']
    print('\nIntegrated runs with at least one event')
    for field in ['reverse','stalls','reroutes','stale','recovered']:
        print(field,sum(int(r[field])>0 for r in integrated.values()))
    rng = np.random.default_rng(55)
    print('\nPaired arrival differences in percentage points, bootstrap 95% intervals')
    for method in METHODS[:2]:
        d = np.array([int(integrated[i]['status']=='arrival')-int(tables[method][i]['status']=='arrival') for i in integrated])
        draws = rng.multinomial(len(d),np.bincount(d+1,minlength=3)/len(d),size=10000)
        lo,hi = np.percentile(100*(draws[:,2]-draws[:,0])/len(d),[2.5,97.5])
        print(f'integrated minus {method}   {100*d.mean():+.2f} [{lo:+.2f}, {hi:+.2f}]')
    print('Intervals reflect this synthetic seed distribution only. No physical or live Gazebo validation.')


if __name__=='__main__':
    report(load())
