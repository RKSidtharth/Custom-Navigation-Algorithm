"""Regenerate the aggregate metrics and paired time comparison."""
import csv
from collections import Counter
from statistics import median
from experiments.phase4.bench import METHODS,OUT


def report():
    with (OUT/'trials.csv').open() as f:
        rows = list(csv.DictReader(f))
    assert len(rows)==3600
    assert {(int(r['seed']),r['method']) for r in rows}=={
        (seed,m) for seed in range(40000,41200) for m in METHODS}
    assert all(len({(r['lag'],r['noise'],r['obstacles']) for r in rows[j:j+3]})==1
               for j in range(0,len(rows),3))
    common = {seed for seed,n in Counter(r['seed'] for r in rows if r['status']=='arrival').items() if n==3}
    print('Phase 4  |  1,200 shared scenarios  |  3,600 simulated runs')
    print('Successful arrival includes four stationary ticks at the destination.')
    print('The mean policy uses the same Kalman filter without uncertainty padding.')
    print('Median ticks compare only the',len(common),'seeds completed by all three policies.\n')
    print('Policy      Arrived  Moving contact  Stopped contact  Timeout  Median ticks')
    for m in METHODS:
        group = [r for r in rows if r['method']==m]
        c = Counter(r['status'] for r in group)
        ticks = median(int(r['ticks']) for r in group if r['seed'] in common)
        print(f"{m:10} {c['arrival']:8} {c['moving_contact']:15} {c['stationary_contact']:16} {c['timeout']:8} {ticks:13.1f}")
    print('\nTwo-sigma outcomes by sensor delay')
    for lag in '012':
        group = [r for r in rows if r['method']=='two_sigma' and r['lag']==lag]
        contacts = sum(r['status'].endswith('contact') for r in group)
        print(f'{lag} ticks   {contacts}/{len(group)} contacts ({100*contacts/len(group):.2f}%)   '
              f"{sum(r['status']=='timeout' for r in group)} timeouts")
    print('\nStraight segment only. Known obstacle identities. No simulator or hardware validation.')
    print('The margin multiplier is a heuristic and does not guarantee a probability of safety.')


if __name__=='__main__':
    report()
