"""Paired totals with a percentile bootstrap over entire seeds."""
import csv
from collections import Counter
import numpy as np
from experiments.phase1.calibrate import OUT


def report(rows):
    seeds = sorted({r['seed'] for r in rows})
    names = sorted({r['planner'] for r in rows})
    assert len(seeds) == 12 and len(names) == 11
    keys = Counter(tuple(r[k] for k in ('seed','family','rep','planner','event')) for r in rows)
    assert len(keys) == len(rows) == 14784
    times = {name: np.zeros(len(seeds)) for name in names}
    for row in rows:
        times[row['planner']][seeds.index(row['seed'])] += float(row['ms'])
    sample = np.random.default_rng(102).integers(0,len(seeds),(10000,len(seeds)))
    base = times['controller']
    print('PHASE 1   |   Grid simulation   |   1,344 timed requests per method')
    print('Positive savings mean the controller used less total wall time.')
    print('Intervals resample 12 seeds with all paired requests kept together.\n')
    print('Method              Total ms    p95 ms    Savings    95% interval')
    for name, seq in sorted(times.items(), key=lambda item:item[1].sum()):
        p95 = np.percentile([float(r['ms']) for r in rows if r['planner']==name],95)
        savings = 100*(1-base.sum()/seq.sum())
        lo, hi = np.percentile(100*(1-base[sample].sum(1)/seq[sample].sum(1)),[2.5,97.5])
        print(f'{name:18} {seq.sum():9.1f} {p95:9.3f} {savings:9.1f}%  [{lo:.1f}, {hi:.1f}]%')
    own = [r for r in rows if r['planner']=='controller']
    print('\nController actions', dict(Counter(r['mode'] for r in own)))
    print('Non-search time inside plan, including route construction and indexing, ms',
          round(sum(float(r['controller_ms']) for r in own),2))
    for group in ['event','family']:
        print(f'\nTotal ms by {group:10} controller     cert    direct')
        for value in dict.fromkeys(r[group] for r in own):
            print(f'{value:24}',*(f"{sum(float(r['ms']) for r in rows if r[group]==value and r['planner']==n):9.2f}" for n in ['controller','cert','direct']))
    print('\nCorrectness checks from validate.py')
    print((OUT/'validation.txt').read_text().strip())
    print('Small synthetic maps only. Timing varies with host load. No hardware trials.')


if __name__ == '__main__':
    with (OUT/'requests.csv').open() as f:
        report(list(csv.DictReader(f)))
