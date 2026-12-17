"""Paired arrival and contact table with seed resampling."""
import csv
from collections import Counter
from statistics import median
import numpy as np
from experiments.phase6.prepare import OUT

NAMES = ['pursuit','static_mpc','forecast_mpc']


def read():
    with (OUT/'results.csv').open() as f:
        rows = list(csv.DictReader(f))
    assert len(rows)==15300
    data = {m:{int(r['seed']):r for r in rows if r['method']==m} for m in NAMES}
    assert all(set(d)==set(range(50000,55100)) for d in data.values())
    for r in rows:
        assert float(r['max_wheel'])<=1.35001
        assert r['status'] in ('arrival','moving_hit','stopped_hit','shelf','timeout')
    return data


def report():
    data = read()
    print('Phase 6   |   5,100 matched seeds per method   |   simulated warehouse')
    common = [i for i in data[NAMES[0]] if all(d[i]['status']=='arrival' for d in data.values())]
    print('Median completion times in seconds for',len(common),'shared arrivals, including dwell.')
    print('Method         Arrive   Moving   Stopped  Shelf   Timeout    Median s')
    for name,d in data.items():
        c = Counter(r['status'] for r in d.values())
        print(f"{name:14} {c['arrival']:6} {c['moving_hit']:8} {c['stopped_hit']:9} {c['shelf']:6} {c['timeout']:9} {median(float(d[i]['seconds']) for i in common):11.2f}")
    forecast = data['forecast_mpc']
    print('\nForecast MPC outcomes')
    for key in ['layout','friction','lag']:
        for level in sorted({v[key] for v in forecast.values()}):
            group = [v for v in forecast.values() if v[key]==level]
            print(key,level,len(group),dict(Counter(r['status'] for r in group)))
    rng = np.random.default_rng(608)
    print('\nPaired difference in arrival rates, percentage points, 95% bootstrap intervals')
    for name in NAMES[:2]:
        diff = np.array([int(forecast[i]['status']=='arrival')-int(data[name][i]['status']=='arrival') for i in forecast])
        samples = rng.multinomial(len(diff),np.bincount(diff+1,minlength=3)/len(diff),size=10000)
        low,high = np.percentile((samples[:,2]-samples[:,0])*100/len(diff),[2.5,97.5])
        print(f'Forecast minus {name} {100*diff.mean():+.2f} [{low:+.2f}, {high:+.2f}]')
    with (OUT.parent/'phase5'/'runs.csv').open() as f:
        old = [int(r['seed']) for r in csv.DictReader(f) if r['method']=='integrated' and r['status'].endswith('contact')]
    assert len(old)==180
    print('\nRevisit of 180 previous contact seeds under changed dynamics and sensing')
    print(dict(Counter(forecast[s]['status'] for s in old)))
    print('This subset is descriptive. Direct cross-phase comparisons are confounded.')
    print('Synthetic kinematics and sensing. No hardware or live simulator validation.')


def delays():
    with (OUT/'delays.csv').open() as f:
        rows = list(csv.DictReader(f))
    assert len(rows)==15300
    print('\nControlled delay sweep, same 5,100 scenes at each lag, forecast MPC only')
    print('The original forecast row for each scene is included here again.')
    for lag in range(3):
        d = [r for r in rows if int(r['lag'])==lag]
        assert {int(r['seed']) for r in d}==set(range(50000,55100))
        c = Counter(r['status'] for r in d)
        hits = c['shelf']+c['moving_hit']+c['stopped_hit']
        print(f"{lag*.25:.2f} s   {c['arrival']} arrivals   {hits} contacts   {c['timeout']} timeouts")


if __name__=='__main__':
    report()
    delays()
