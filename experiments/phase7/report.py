"""Matched event rates with paired bootstrap intervals."""
import csv
from collections import Counter
from statistics import median
import numpy as np
from experiments.phase7.prepare import OUT

METHODS=('phase6','fusion','guarded')
HITS=('moving_hit','stopped_hit','shelf')


def load(name):
    with (OUT/(name+'.csv')).open() as f:
        return list(csv.DictReader(f))


def groups(rows,start,n,methods=METHODS):
    tables={name:{int(r['seed']):r for r in rows if r['method']==name} for name in methods}
    assert len(rows)==n*3
    assert all(set(t)==set(range(start,start+n)) for t in tables.values())
    assert all(len({tuple(t[i][k] for k in ('lag','layout','friction')) for t in tables.values()})==1 for i in tables['phase6'])
    return tables


def interval(a,b,events,rng):
    diff=np.array([int(a[k]['status'] in events)-int(b[k]['status'] in events) for k in a])
    sim=rng.multinomial(len(a),np.bincount(diff+1,minlength=3)/len(a),size=20000)
    low,high=np.percentile((sim[:,2]-sim[:,0])*100/len(a),[2.5,97.5])
    return f'{100*diff.mean():+.2f} [{low:+.2f}, {high:+.2f}]'


def compare(name,tables,rng):
    common=[k for k in tables['phase6'] if all(t[k]['status']=='arrival' for t in tables.values())]
    print('\n'+name,' | ',len(tables['phase6']),'matched seeds')
    print('Median seconds for',len(common),'shared successes. Drift is median peak error in m.')
    print('Method      Arrived   Moving  Stopped  Shelf  Total hits  Timeout   Time   Drift')
    for method,table in tables.items():
        c=Counter(r['status'] for r in table.values())
        assert set(c)<=set(HITS+('arrival','timeout'))
        hits=sum(c[h] for h in HITS)
        drift=median(float(r['max_drift']) for r in table.values())
        sec=median(float(table[i]['seconds']) for i in common)
        print(f"{method:10} {c['arrival']:8} {c['moving_hit']:8} {c['stopped_hit']:8} {c['shelf']:6} {hits:11} {c['timeout']:8} {sec:6.2f} {drift:7.3f}")
    policy=list(tables)[-1]
    a=tables[policy]
    for other in METHODS[:2]:
        b=tables[other]
        print(policy,'minus',other,'in percentage points (paired 95% bootstrap interval)')
        print('  Contact rate',interval(a,b,HITS,rng),'  Arrival rate',interval(a,b,['arrival'],rng))
    subset=[i for i,r in tables['phase6'].items() if r['status'] in HITS]
    print(policy,'outcomes on baseline contact seeds',dict(Counter(a[i]['status'] for i in subset)))
    print('New contacts on previously contact-free seeds',sum(r['status'] in HITS and tables['phase6'][i]['status'] not in HITS for i,r in a.items()))


def report():
    rng=np.random.default_rng(5719)
    main=groups(load('matched'),50000,5100)
    old=[r for r in load('../phase6/results') if r['method']=='forecast_mpc']
    assert len(old)==5100
    for r in old:
        assert all(main['phase6'][int(r['seed'])][k]==v for k,v in r.items() if k!='method')
    print('PHASE 7   |   Delayed sensing and localization recovery')
    print('All 5,100 original forecast-controller rows reproduced.')
    compare('Standard warehouse',main,rng)
    compare('Injected localization and scan faults',groups(load('stress'),70000,3000),rng)
    delays=load('delay')
    print('\nControlled delay sweep. The standard warehouse runs overlap this sweep.')
    print('Delay    Baseline contacts    Fusion contacts   Guarded contacts   Guarded timeouts')
    for lag in range(3):
        t=groups([r for r in delays if int(r['lag'])==lag],50000,5100)
        totals=[sum(r['status'] in HITS for r in table.values()) for table in t.values()]
        print(f"{lag*.25:.2f} s",*(f'{n:18}' for n in totals),f"{sum(r['status']=='timeout' for r in t['guarded'].values()):17}")
    holdout=groups(load('holdout'),60000,3000,('phase6','fusion','scheduled'))
    compare('Fresh warehouse seeds, motion checks at 500 ms only',holdout,rng)
    for lag in range(3):
        ids=[i for i,r in holdout['phase6'].items() if int(r['lag'])==lag]
        print(f'{lag*.25:.2f} s  {len(ids)} seeds  contacts', {m:sum(t[i]['status'] in HITS for i in ids) for m,t in holdout.items()})
    print('20,000 paired resamples per interval. Synthetic scenarios only. No safety guarantee.')


if __name__=='__main__':
    report()
