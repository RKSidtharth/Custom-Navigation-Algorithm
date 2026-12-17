from itertools import product
from xml.etree import ElementTree
import numpy as np
import pytest
from algorithms.adaptive.hybrid import HybridPlanner
from algorithms.adaptive.adaptive_planner import AdaptivePlanner
from core.grid_map import GridMap, CARDINAL
from integration.certified_map import CertifiedMap
from experiments.phase2.demo import GRID, START, GOAL, world


@pytest.mark.parametrize('capacity',[0,3,512])
def test_scans_after_edits(capacity):
    rng = np.random.default_rng(729)
    g = GridMap(rng.random((8,12)) < .18)
    planner = HybridPlanner(g,capacity=capacity)
    reference = AdaptivePlanner(g,capacity=0)
    for edit in [(0,0),(7,11),(4,5),(4,6),(4,5)]:
        blocked = planner.grid.free(edit)
        for engine in [planner,reference]:
            engine.set_obstacle(edit,blocked)
        for p,d in product(np.ndindex(g.shape),CARDINAL):
            if planner.grid.free(p):
                assert planner._scan(p,d,p)==reference._scan(p,d,p)
        assert len(planner.lines)<=capacity


def test_map_and_feedback():
    ElementTree.fromstring(world())
    bridge = CertifiedMap(HybridPlanner)
    planner = bridge.update(GridMap(GRID),'map')
    path = planner.plan(START,GOAL)
    assert path.success and max(r for r,c in path.path)>=9
    assert planner.failed_probes==1 and planner.cooldown>0
    grid = GRID.copy()
    grid[3,9] = 0
    assert bridge.update(GridMap(grid),'map') is planner
    assert planner.plan(START,GOAL).path_cost==15
    assert bridge.update(GridMap(grid),'new') is not planner


def test_probe():
    grid = np.zeros((8,8),bool)
    grid[0,7] = True
    planner = HybridPlanner(GridMap(grid))
    assert planner.plan((0,0),(7,7)).success
    assert planner.mode=='probe'
