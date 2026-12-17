import numpy as np
import pytest
from algorithms.adaptive.predictive import PredictivePlanner, Track, clearance
from core.grid_map import GridMap


def test_between_samples():
    assert clearance((0,0),(0,1),0,Track((0,1),(0,-1),.1),.1)==pytest.approx(-.2)


def test_crossing():
    planner = PredictivePlanner(GridMap([[0,0,0]]))
    answer = planner.plan((0,0),(0,2),[Track((-1,1),(1,0))])
    assert answer.actions[-2:]==('F','F')
    assert 'W' in answer.actions
    assert planner.plan((0,0),(0,2),[Track((-1,1),(1,0))],horizon=2) is None


def test_footprint_and_edges():
    grid = GridMap(np.zeros((5,5)))
    grid.set_obstacle((1,1),True)
    planner = PredictivePlanner(grid,radius=.55)
    assert not planner.free((1,2))
    assert not planner.free((0,3))
    assert planner.free((2,2))
    assert not PredictivePlanner(grid,radius=.72).free((2,2))


def test_turn_and_timeout():
    planner = PredictivePlanner(GridMap([[0,0,0]]))
    assert planner.plan((0,2),(0,0),horizon=3) is None
    assert planner.plan((0,2),(0,0),horizon=4).cost==pytest.approx(4+.25*2.9)
    assert planner.plan((0,2),(0,0),budget=1) is None
    assert planner.plan((0,0),(0,0),horizon=0).cost==0
    assert planner.plan((0,0),(0,0),[Track((0,0),(1,0))]) is None


def test_multiple_tracks():
    planner = PredictivePlanner(GridMap([[0,0,0]]))
    assert planner.plan((0,0),(0,2),[Track((1,1),(1,0)),Track((0,2),(0,0))],horizon=5) is None


@pytest.mark.parametrize('bad',[-1,float('nan'),float('inf')])
def test_bad_input(bad):
    with pytest.raises(ValueError):
        PredictivePlanner(GridMap([[0]]),radius=bad)
