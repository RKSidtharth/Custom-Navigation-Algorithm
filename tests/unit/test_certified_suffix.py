import numpy as np
from algorithms.adaptive.certified_suffix import CertifiedSuffix
from core.grid_map import GridMap
from integration.certified_map import CertifiedMap


def test_blocked_diagonal_flank_forces_fallback():
    engine = CertifiedSuffix(GridMap(np.zeros((4,4))))
    assert engine.plan((0,0),(3,3)).success
    engine.set_obstacle((1,2),True)
    answer = engine.plan((1,1),(3,3))
    assert engine.mode=="search" and answer.path_cost>2*2**.5


def test_opening_shortcut_invalidates_a_still_feasible_path():
    cells=np.zeros((3,5),bool)
    cells[1,2]=True
    engine=CertifiedSuffix(GridMap(cells))
    assert engine.plan((1,0),(1,4)).path_cost>4
    engine.set_obstacle((1,2),False)
    assert engine.plan((1,0),(1,4)).path_cost==4
    assert engine.mode=="search"


def test_snapshot_keeps_state_only_for_compatible_geometry():
    cells=np.zeros((5,5),bool)
    feed=CertifiedMap()
    engine=feed.update(GridMap(cells),("map",.05,0,0))
    engine.plan((0,0),(4,4))
    cells[4,0]=True
    assert feed.update(GridMap(cells),("map",.05,0,0)) is engine
    engine.plan((1,1),(4,4))
    assert engine.mode=="suffix"
    assert feed.update(GridMap(cells),("map",.1,0,0)) is not engine
