import csv
import subprocess
import numpy as np
from experiments.phase8.prepare import LAYOUTS,OUT,SPLITS,warehouse
from experiments.phase8.learn import dataset,fit
from experiments.phase8.report import chosen,groups,read


def test_selector_guard(tmp_path):
    path=tmp_path/'test'
    subprocess.run(['g++','-std=c++17',str(OUT/'check.cpp'),'-o',str(path)],check=True)
    subprocess.run([str(path)],check=True)


def test_separation():
    assert len({warehouse(i)[0].tobytes() for i in range(len(LAYOUTS))})==16
    ids=set()
    for start,count in SPLITS.values():
        seeds=set(range(start,start+count))
        assert ids.isdisjoint(seeds)
        ids.update(seeds)


def test_refit():
    penalty,_=chosen()
    q,policy=fit(dataset(),penalty)
    assert np.isfinite(q).all()
    assert np.array_equal(policy,np.loadtxt(OUT/'policy.txt'))
    assert set(policy)=={0,1,2}


def test_matched_and_deadline():
    for split in ['familiar','unseen']:
        tables=groups(split)
        rows=read('late_'+split)
        assert len(rows)==4800
        for r in rows:
            seed=int(r['seed'])
            ref=tables['cautious'][seed]
            assert all(r[k]==ref[k] for k in ['layout','lag','fault'])
            if float(ref['seconds'])<=36:
                assert all(v==ref[k] for k,v in r.items() if k!='method')
            else:
                assert int(r['cautious'])>=18
