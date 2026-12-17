from collections import Counter
import csv
from statistics import mean,median
from experiments.phase3.bench import OUT

print('Phase 3   |   Single crossing obstacle   |   Grid simulation')
print('Each method uses the same scenarios. No plan ends a run immediately.')
print('Contacts exclude events after termination. Effort is in model units.')
for name,count in [('trials',240),('burst',120)]:
    with (OUT/(name+'.csv')).open() as f:
        rows = list(csv.DictReader(f))
    assert len(rows)==count*3
    print('\n',name,'|',count,'paired seeds')
    print('Method       Arrived   Contact   No plan   Timeout   Median planning ms/run')
    for method in ['snapshot','time_only','predictive']:
        subset = [r for r in rows if r['method']==method]
        assert len(set(r['seed'] for r in subset))==count
        c = Counter(r['status'] for r in subset)
        print(f'{method:12}',*(f'{c[s]:8}' for s in ['arrival','contact','no_plan','timeout']),
              f"{median(float(r['plan_ms']) for r in subset):16.2f}")
    common = [s for s,n in Counter(r['seed'] for r in rows if r['status']=='arrival').items() if n==3]
    print('Mean values on',len(common),'seeds completed by all three')
    for method in ['snapshot','time_only','predictive']:
        subset = [r for r in rows if r['method']==method and r['seed'] in common]
        print(f'{method:12}',*(f'{key} {mean(float(r[key]) for r in subset):.3f}' for key in ['ticks','effort','min_gap']))
print('\n'+(OUT/'validation.txt').read_text())
