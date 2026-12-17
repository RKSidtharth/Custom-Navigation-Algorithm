import numpy as np
import pytest
from core.grid_map import GridMap
from algorithms.adaptive.evasive import advance,Navigator,wheels
from algorithms.adaptive.uncertain import KalmanTrack
from experiments.phase5.bench import scene,simulate


def test_half_cell_and_wall():
    wall = np.zeros((4,5),bool)
    wall[1,3] = True
    assert advance((1,2),0,'S',wall) is None
    assert advance((1,2),0,'F',wall) is None
    assert advance((1,2),0,'B',wall)==((1,1.5),0)
    assert advance((1,1.5),1,'S',wall) is None
    assert advance((1,1.5),0,'S',wall)==((1,2),0)
    assert wheels('B')==(-.5,-.5)
    assert sum(wheels('L'))==0


def test_route_recovery_restores_map():
    grid = GridMap(np.zeros((5,7)))
    nav = Navigator(grid,(2,0),(2,6))
    for _ in range(7):
        nav.update_route((2,0))
    assert nav.stalls==nav.reroutes==1
    assert (2,1) not in nav.route
    assert np.array_equal(grid._occupancy,nav.grid)


def test_stale_sensor_and_goal():
    nav = Navigator(GridMap(np.zeros((4,7))),(1,0),(1,6))
    f = KalmanTrack(.04)
    f.observe(0,20.,20.)
    assert nav.decide((1,0),0,[f],4)=='W'
    f.observe(5,20.,20.)
    assert nav.decide((1,0),0,[f],5)=='F'
    assert nav.decide((1,6),0,[f],5)=='W'


@pytest.mark.parametrize('seed,expected',[(50003,'arrival'),(51227,'moving_contact'),
                                           (50045,'timeout'),(50615,'stationary_contact')])
def test_replay(seed,expected):
    row,trace = simulate(seed,True,scene(seed))
    assert row[5]==expected
    if expected=='arrival':
        assert row[10]>0 and row[13]>0
        assert all(s[1:3]==(7,21) for s in trace[-3:])
    if 'contact' in expected:
        assert trace[-1][7]<=1e-9
