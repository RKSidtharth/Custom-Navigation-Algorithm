from collections import Counter
import csv
from experiments.phase2.bench import OUT, METHODS

print('Phase 2 | paired grid simulations | elapsed milliseconds including edits')
print('size   requests/method   hybrid   no probe   Phase 1   all_lengths   savings vs all_lengths')
for file,count in [('mixed',2688),('requests',360)]:
    with (OUT/(file+'.csv')).open() as f:
        data = list(csv.DictReader(f))
    assert len(data)==count
    for size in sorted({r['size'] for r in data},key=int):
        group = [r for r in data if r['size']==size]
        keys = Counter((r['seed'],r['family'],r['step'],r['planner']) for r in group)
        assert len(keys)==len(group)
        totals = [sum(float(r['milliseconds']) for r in group if r['planner']==name) for name in METHODS]
        print(f'{size:5} {len(group)//4:13}',*(f'{t:10.2f}' for t in totals),f'{100*(1-totals[0]/totals[-1]):10.1f}%')
    print('Hybrid modes',dict(Counter(r['mode'] for r in data if r['planner']=='hybrid')))
print((OUT/'validation.txt').read_text())
print('25 uses eight map families. Larger maps have a five-row lane with a crossing obstacle.')
print('Three seeds per large size. No physical robot or live Gazebo validation.')
