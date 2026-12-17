import csv
import subprocess
import pytest
from experiments.phase9.report import OUT,groups


def build(name,tmp):
    binary=tmp/name
    subprocess.run(['g++','-O2','-std=c++17',str(OUT/(name+'.cpp')),'-o',str(binary)],check=True)
    return binary


def test_perception_components(tmp_path):
    subprocess.run([build('check',tmp_path)],check=True)


def test_raw_only_reproduction(tmp_path):
    program=build('stream',tmp_path)
    for seed in [97001,97002,97040,97921]:
        logs=OUT/'logs'
        scans=(logs/f'{seed}_ranges.csv').read_text()
        result=subprocess.run([program],input=scans,capture_output=True,text=True,check=True)
        assert result.stdout==(logs/f'{seed}_tracks.csv').read_text()
        tracks={}
        for row in csv.DictReader(result.stdout.splitlines()):
            tracks.setdefault(float(row['time']),{})[int(row['id'])]=row
        times=set()
        with (logs/f'{seed}_state.csv').open() as f:
            for row in csv.reader(f):
                stamp=int(row[6])*.25
                if stamp<0 or stamp in times:
                    continue
                times.add(stamp)
                active=tracks.get(stamp,{})
                start=7+2*15*23
                assert len(row)==start+4*len(active)
                for i in range(start,len(row),4):
                    obs=active[int(row[i])]
                    for j,k in enumerate(['x','y']):
                        expected=float(obs[k])+(float(row[0])-stamp)*float(obs['v'+k])
                        assert float(row[i+1+j])==pytest.approx(expected,abs=.00006)
                    assert float(obs['last_observed'])==float(row[i+3])
        assert len(times)==len(scans.splitlines())
        first=scans.splitlines()[0]
        for invalid in [first+',999',first+'\n'+first,first.rsplit(',',1)[0]]:
            assert subprocess.run([program],input=invalid,capture_output=True,text=True).returncode!=0


@pytest.mark.parametrize('split',['familiar','unseen'])
def test_perception_scores(split):
    tables=groups(split)
    for key in ['raw_map','raw_unknown']:
        for r in tables[key].values():
            assert int(r['correct'])<=min(int(r['visible']),int(r['detections']))
            assert int(r['valid'])<=min(int(r['mapped']),int(r['shelves']))
            assert int(r['reacquired'])<=int(r['hidden'])<=int(r['returns'])
