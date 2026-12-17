"""Paired navigation outcomes and pooled detection and map statistics."""
from pathlib import Path
import csv
from collections import Counter
from statistics import median
import numpy as np

OUT=Path(__file__).parent
NAMES=('labeled','raw_map','raw_unknown')
HITS=('moving_hit','stopped_hit','shelf')


def read(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def groups(name):
    data=read(OUT/(name+'.csv'))
    assert len(data)==7200
    result={m:{int(r['seed']):r for r in data if r['method']==m} for m in NAMES}
    previous={int(r['seed']):r for r in read(OUT.parent/'phase8'/('late_'+name+'.csv')) if r['method']=='late_fixed'}
    assert len(previous)==2400
    for table in result.values():
        assert table.keys()==previous.keys()
        for i,row in table.items():
            assert all(row[k]==previous[i][k] for k in ['lag','layout','fault'])
    for i,row in result['labeled'].items():
        assert all(row[k]==previous[i][k] for k in ['status','seconds','meters'])
    return result


def delta(a,b,events):
    diff=np.array([int(a[i]['status'] in events)-int(b[i]['status'] in events) for i in a])
    rng=np.random.default_rng(912)
    sample=rng.multinomial(len(diff),np.bincount(diff+1,minlength=3)/len(diff),size=20000)
    lo,hi=np.percentile(100*(sample[:,2]-sample[:,0])/len(diff),[2.5,97.5])
    return f'{100*diff.mean():+.2f} [{lo:+.2f}, {hi:+.2f}]'


def metrics(table):
    def total(field):
        return sum(float(row[field]) for row in table.values())
    print('  Frame-level matches',int(total('correct')),'of',int(total('visible')),'eligible objects')
    print(f"  Precision {total('correct')/total('detections'):.2%}   Recall {total('correct')/total('visible'):.2%}   Mean matched error {total('error_sum')/total('correct'):.3f} m")
    print('  ID switches across short gaps or consecutive matches',int(total('switches')))
    print(f"  Same ID after zero-return gap {int(total('reacquired'))}/{int(total('hidden'))} ({total('reacquired')/total('hidden'):.2%})")
    if total('mapped'):
        print(f"  Interior shelf-cell precision {total('valid')/total('mapped'):.2%}    Recall {total('valid')/total('shelves'):.2%}")
        print(f"  Interior observed {total('observed')/(273*len(table)):.2%}    Occupied IoU {total('valid')/(total('mapped')+total('shelves')-total('valid')):.2%}")


def report():
    print('Phase 9 | Raw LiDAR with and without a prior shelf map')
    print('All 4,800 labeled baseline outcomes, distances and durations matched Phase 8.')
    for split in ('familiar','unseen'):
        tables=groups(split)
        common=[i for i in tables['labeled'] if all(t[i]['status']=='arrival' for t in tables.values())]
        print('\n',split,'layouts | 2,400 seeds per method. Median seconds on',len(common),'shared arrivals.')
        print('Method        Arrive    Moving  Stopped  Shelf   Total hits  Timeout  Median s')
        for m,table in tables.items():
            c=Counter(row['status'] for row in table.values())
            hits=sum(c[k] for k in HITS)
            sec=median(float(table[i]['seconds']) for i in common)
            print(f"{m:13} {c['arrival']:6} {c['moving_hit']:9} {c['stopped_hit']:8} {c['shelf']:6} {hits:10} {c['timeout']:8} {sec:9.2f}")
        for m in NAMES[1:]:
            print(m,'minus labeled, percentage points (95% paired bootstrap)')
            print('  Arrivals',delta(tables[m],tables['labeled'],['arrival']),'  Contacts',delta(tables[m],tables['labeled'],HITS))
            metrics(tables[m])
    print('\nKnown boundary and synthetic localization. No real sensor or physical robot validation.')
    print('Two or more returns required for detection scoring. Reacquisition only counts rematched gaps up to 1.5 s.')


if __name__=='__main__':
    report()
