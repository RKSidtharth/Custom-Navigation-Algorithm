import subprocess
import numpy as np
from xml.etree import ElementTree as ET
from experiments.phase6.playback import OUT,load,scene,world
from experiments.phase6.report import read,NAMES


def test_dynamics(tmp_path):
    binary = tmp_path/'check'
    subprocess.run(['g++','-std=c++17',str(OUT/'check.cpp'),'-o',str(binary)],check=True)
    subprocess.run([str(binary)],check=True)


def test_sensor_and_drive_logs():
    results = read()
    for seed in [50012,50036,50084,51389]:
        for i,method in enumerate(NAMES):
            rows = load(seed,i)
            record = results[method][seed]
            assert rows.shape==(int(float(record['seconds'])*4),83)
            assert np.allclose(np.diff(rows[:,0]),.25)
            assert np.isfinite(rows).all()
            assert np.max(np.abs(rows[:,6:8]))<=1.35
            limit = min(1.5,9.81*float(record['friction']))
            assert np.abs(np.diff(rows[:,6:8],axis=0)).max()<=limit*.25+1e-5
            scan = rows[:,11:]
            assert np.all((scan==-1)|((scan>=.01)&(scan<=7)))
            assert (scan==-1).any()


def test_dedicated_world():
    grid,_,_,paths,_ = scene(50012)
    root = ET.fromstring(world(grid,paths,load(50012,2)[0]))
    assert root.find('world').get('name')=='phase6_replay'
    assert len(root.findall('world/model'))==grid._occupancy.sum()+1+len(paths)
