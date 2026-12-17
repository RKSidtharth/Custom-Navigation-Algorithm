"""Matched evaluation of policies by seed, with paired bootstrap intervals."""
import csv
from statistics import median
import numpy as np
from experiments.phase8.learn import HITS,PENALTIES
from experiments.phase8.prepare import OUT,SPLITS

NAMES=('pursuit','standard','moderate','cautious','learned')


def read(name):
    with (OUT/(name+'.csv')).open() as f:
        return list(csv.DictReader(f))


def groups(name):
    rows=read(name)
    start,n=SPLITS['validation' if name.startswith('validation') else name]
    data={m:{int(r['seed']):r for r in rows if r['method']==m} for m in NAMES}
    assert len(rows)==len(NAMES)*n
    for m,t in data.items():
        assert set(t)==set(range(start,start+n))
        for i,r in t.items():
            assert int(r['layout'])==(12+i%4 if name=='unseen' else (i-start)%12)
            assert all(r[k]==data['standard'][i][k] for k in ('fault','lag','layout'))
            assert sum(int(r[k]) for k in NAMES[1:4])==int(np.ceil(float(r['seconds'])/2))
    return data


def utility(table):
    return sum(int(r['status']=='arrival')-2*int(r['status'] in HITS)-.003*float(r['seconds']) for r in table.values())


def chosen():
    penalty=int(max(read('selection'),key=lambda r:float(r['utility']))['penalty'])
    val=groups(f'validation_{penalty}')
    return penalty,max(NAMES[:-1],key=lambda m:utility(val[m]))


def difference(a,b,outcomes):
    rng=np.random.default_rng(785)
    d=np.array([int(a[k]['status'] in outcomes)-int(b[k]['status'] in outcomes) for k in a])
    boot=rng.multinomial(len(d),np.bincount(d+1,minlength=3)/len(d),size=20000)
    lo,hi=np.percentile(100*(boot[:,2]-boot[:,0])/len(d),[2.5,97.5])
    return f'{100*d.mean():+.2f} [{lo:+.2f}, {hi:+.2f}]'


def all_methods(split):
    data=groups(split)
    rows=read('late_'+split)
    for name in ['late_fixed','late_q']:
        data[name]={int(r['seed']):r for r in rows if r['method']==name}
        assert data[name].keys()==data['standard'].keys()
    return data


def report():
    penalty,reference=chosen()
    print('Phase 8  |  Offline reinforcement learning for warehouse navigation')
    print('12,000 exploratory episodes and 1,200 validation seeds')
    print('Selected contact penalty',penalty,'   Fixed comparator',reference)
    for split in ['familiar','unseen']:
        data=all_methods(split)
        print('\n',split,'layouts  |  2,400 paired seeds per method')
        common=[i for i in data['standard'] if all(t[i]['status']=='arrival' for t in data.values())]
        print('Median seconds on',len(common),'shared successful runs')
        print('Method       Arrivals  Contacts  Timeouts   Median s  Utility')
        for m,t in data.items():
            ok=sum(r['status']=='arrival' for r in t.values())
            hit=sum(r['status'] in HITS for r in t.values())
            sec=median(float(t[i]['seconds']) for i in common)
            print(f'{m:12} {ok:8} {hit:9} {len(t)-ok-hit:9} {sec:10.2f} {utility(t):8.2f}')
        a,b=data['learned'],data[reference]
        print('Learned minus',reference,'in percentage points, 95% paired bootstrap intervals')
        print('Arrival rate',difference(a,b,{'arrival'}),'   Contact rate',difference(a,b,HITS))
        print('Learned decisions', {k:sum(int(r[k]) for r in a.values()) for k in NAMES[1:4]})
        print('Runs with switching',sum(int(r['switches'])>0 for r in a.values()))
        print('Contacts avoided',sum(a[i]['status'] not in HITS and b[i]['status'] in HITS for i in a),
              '   New contacts',sum(a[i]['status'] in HITS and b[i]['status'] not in HITS for i in a))
        late=data['late_q']
        for name in ['cautious','late_fixed']:
            print('Late Q minus',name,'in percentage points, 95% paired intervals')
            print('Arrival rate',difference(late,data[name],{'arrival'}),'   Contact rate',difference(late,data[name],HITS))
        print('Late Q decisions', {k:sum(int(r[k]) for r in late.values()) for k in NAMES[1:4]})
        print('Late Q runs with switching',sum(int(r['switches'])>0 for r in late.values()))
    print('\nIntervals resample seeds within these layout sets. No hardware or live Gazebo validation.')


if __name__=='__main__':
    report()
