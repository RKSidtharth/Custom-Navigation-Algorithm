import numpy as np
import pytest
from algorithms.adaptive.uncertain import KalmanTrack, Supervisor, stopping_distance
from experiments.phase4.bench import minimum,scene,simulate


def test_filter_matches_full_matrix():
    f = KalmanTrack(.12,.08)
    f.observe(0,2.,3.)
    state = np.array([2.,0.])
    p = np.diag([.12**2,1.])
    a = np.array([[1.,1.],[0.,1.]])
    for t in range(1,20):
        state = a@state
        p = a@p@a.T + .08**2*np.outer([.5,1.],[.5,1.])
        if t%3==0:
            z = 2+.4*t
            gain = p[:,0]/(p[0,0]+.12**2)
            state += gain*(z-state[0])
            p -= np.outer(gain,p[0])
            f.observe(t,z,3.)
        result = f.predict(t)
        assert (result.x,result.vx,result.y,result.vy,result.sigma**2)==pytest.approx(
            (state[0],state[1],3.,0.,p[0,0]))


def test_late_or_bad_observations():
    f = KalmanTrack(.1)
    with pytest.raises(ValueError):
        f.predict(0)
    f.observe(3,2.,0.)
    for t in [1,3]:
        with pytest.raises(ValueError):
            f.observe(t,1.,0.)
    assert f.predict(7).sigma>f.predict(5).sigma


def test_stopping_and_recovery():
    control = Supervisor()
    assert stopping_distance(1)==1
    with pytest.raises(ValueError):
        control.decide(23.5,1,24,[],0)
    obstacle = KalmanTrack(.04)
    obstacle.observe(0,.9,0.)
    assert control.decide(0,1,24,[obstacle],0)==(.5,'emergency')
    assert control.decide(0,0,24,[],1)==(.5,'proceed')
    assert control.decide(24,0,24,[],2)==(0,'hold')


def test_no_tunneling():
    assert minimum(0,0,1,(.125,-1),(.125,1))==pytest.approx(0,abs=1e-9)
    assert minimum(0,0,0,(.6,-1),(.6,1))==pytest.approx(.6)


@pytest.mark.parametrize('seed,status',[(40000,'arrival'),(40540,'stationary_contact'),(40080,'moving_contact')])
def test_outcomes(seed,status):
    row,trace = simulate(seed,'two_sigma',scene(seed))
    assert row[5]==status
    assert all(abs(w-v)<=.5 for _,_,v,w,_,_ in trace)
    if status=='arrival':
        assert all((x,v,w)==(24,0,0) for _,x,v,w,_,_ in trace[-4:])
    else:
        assert trace[-1][-1]<=0


def test_replay_world():
    from xml.etree import ElementTree as ET
    from experiments.phase4.replay import frames,world
    data = list(frames(40008,'two_sigma'))
    root = ET.fromstring(world(data[0]))
    assert len(root.findall('world/model'))==4
    assert data[-1][0][1]==24.
    assert len(data)==39
