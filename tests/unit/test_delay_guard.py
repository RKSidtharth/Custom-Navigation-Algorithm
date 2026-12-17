import subprocess
import numpy as np
from experiments.phase7.report import OUT,load,groups,METHODS


def test_delay_guard_cpp(tmp_path):
    binary=tmp_path/'check'
    subprocess.run(['g++','-std=c++17','-O2',str(OUT/'checks.cpp'),'-o',str(binary)],check=True)
    subprocess.run([str(binary)],check=True)


def test_phase6_reproduction():
    original=[r for r in load('../phase6/results') if r['method']=='forecast_mpc']
    assert len(original)==5100
    control=groups(load('matched'),50000,5100)['phase6']
    for r in original:
        assert all(control[int(r['seed'])][k]==v for k,v in r.items() if k!='method')


def test_delay_replay():
    rows=load('delay')
    assert len(rows)==45900
    original=groups(load('matched'),50000,5100)
    for lag in range(3):
        t=groups([r for r in rows if int(r['lag'])==lag],50000,5100)
        for name in METHODS:
            for seed,r in t[name].items():
                old=original[name][seed]
                if old['lag']==r['lag']:
                    assert old==r


def test_logs():
    for seed in [70229,70055,51389,50162]:
        for i in range(3):
            x=np.loadtxt(OUT/'logs'/f'{seed}_{i}.csv',delimiter=',')
            assert x.shape[1]==85
            assert np.isfinite(x).all()
            assert np.all(x[:,12]<=4*x[:,0])
            assert np.all(np.diff(x[:,12])>=0)
            if i==2:
                stale=4*x[:,0]-x[:,12]>3
                assert np.all(x[stale,8:10]==0)
                if seed>=70000:
                    assert stale.sum()>=3


def test_scheduling_and_recovery():
    table=groups(load('holdout'),60000,3000,('phase6','fusion','scheduled'))
    for seed,row in table['scheduled'].items():
        if int(row['lag'])<2:
            assert all(v==table['fusion'][seed][k] for k,v in row.items() if k!='method')
    table=groups(load('stress'),70000,3000)
    for name in ('fusion','guarded'):
        for row in table[name].values():
            if row['status']=='arrival':
                assert int(row['rejected'])>=1 and int(row['recovered'])>=1
