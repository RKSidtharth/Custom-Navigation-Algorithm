"""Offline tabular fitted Q iteration using only uniform exploration episodes."""
import csv
import shutil
import subprocess
import sys
import numpy as np
from experiments.phase8.prepare import OUT

HITS={'moving_hit','stopped_hit','shelf'}
PENALTIES=(30,100,250)


def dataset():
    counts=np.zeros((144,3))
    transition=np.zeros((144,3,144))
    base=np.zeros_like(counts)
    failures=np.zeros_like(counts)
    seen=set()
    with (OUT/'transitions.csv').open() as f:
        for row in csv.DictReader(f):
            seed=int(row['seed'])
            assert 80000<=seed<92000 and seed not in seen
            s,a,n=(int(row[k]) for k in ['state','action','next'])
            counts[s,a]+=1
            base[s,a]+=float(row['progress'])-.4
            if n>=0:
                assert row['status']=='step'
                transition[s,a,n]+=1
            else:
                seen.add(seed)
                if row['status'] in HITS:
                    failures[s,a]+=1
                elif row['status']=='timeout':
                    base[s,a]-=15
                else:
                    assert row['status']=='arrival'
                    base[s,a]+=8
    assert len(seen)==12000
    return counts,transition,base,failures


def fit(data,penalty):
    counts,transitions,base,failures=data
    rewards=base-penalty*failures
    q=np.zeros_like(counts)
    for _ in range(300):
        target=rewards+.96*(transitions@q.max(axis=1))
        # Shrink sparse state/action estimates toward the state mean.
        pooled=target.sum(axis=1,keepdims=True)/counts.sum(axis=1,keepdims=True).clip(1)
        update=(target+30*pooled)/(counts+30)
        if np.max(np.abs(update-q))<1e-8:
            q=update
            break
        q=update
    policy=q.argmax(axis=1)
    policy[counts.min(axis=1)<15]=0
    return q,policy


def evaluate(binary,policy,split,start,end):
    with (OUT/(split+'.csv')).open('w') as f:
        subprocess.run([binary,OUT/'scenes.dat',str(start),str(end),policy],stdout=f,check=True)


def select(binary):
    data=dataset()
    scores={}
    with (OUT/'selection.csv').open('w') as f:
        writer=csv.writer(f,lineterminator='\n')
        writer.writerow(['penalty','arrivals','contacts','timeouts','seconds','utility'])
        for penalty in PENALTIES:
            q,policy=fit(data,penalty)
            model=OUT/f'policy_{penalty}.txt'
            np.savetxt(model,policy,fmt='%d')
            evaluate(binary,model,'validation_'+str(penalty),92000,93200)
            with (OUT/f'validation_{penalty}.csv').open() as vf:
                rows=[r for r in csv.DictReader(vf) if r['method']=='learned']
            assert len(rows)==1200
            ok=sum(r['status']=='arrival' for r in rows)
            hit=sum(r['status'] in HITS for r in rows)
            seconds=sum(float(r['seconds']) for r in rows)
            scores[penalty]=ok-2*hit-.003*seconds
            writer.writerow([penalty,ok,hit,len(rows)-ok-hit,seconds,scores[penalty]])
            f.flush()
    winner=max(scores,key=scores.get)
    shutil.copyfile(OUT/f'policy_{winner}.txt',OUT/'policy.txt')
    q,policy=fit(data,winner)
    np.savetxt(OUT/'q_values.csv',np.column_stack([np.arange(144),data[0],q,policy]),
               delimiter=',',header='state,n0,n1,n2,q0,q1,q2,action',comments='',fmt='%.9g')
    print('Selected contact penalty',winner,flush=True)


if __name__=='__main__':
    select(sys.argv[1])
    evaluate(sys.argv[1],OUT/'policy.txt','familiar',94000,96400)
    evaluate(sys.argv[1],OUT/'policy.txt','unseen',97000,99400)
