from math import isclose, sqrt
import numpy as np
from algorithms.adaptive.certified_direct import CertifiedDirect
from core.grid_map import GridMap


def test_mixed_axis_direct_route_meets_grid_lower_bound():
    planner=CertifiedDirect(GridMap(np.zeros((6,9))))
    result=planner.plan((0,0),(4,7))
    assert planner.direct_hits==1 and isclose(result.path_cost,4*sqrt(2)+3)
    assert result.path[0]==(0,0) and result.path[-1]==(4,7)


def test_blocked_flank_falls_back_then_opening_permits_direct_route():
    planner=CertifiedDirect(GridMap(np.zeros((4,4))))
    planner.set_obstacle((0,1),True)
    assert planner.plan((0,0),(3,3)).path_cost>3*sqrt(2)
    assert planner.failed_probes==1
    planner.set_obstacle((0,1),False)
    assert isclose(planner.plan((0,0),(3,3)).path_cost,3*sqrt(2))
    assert planner.direct_hits==1


def test_snapshot_adapter_discards_unknown_and_preserves_compatible_state():
    from integration.certified_map import CertifiedMap
    from integration.occupancy import from_occupancy
    adapter=CertifiedMap(CertifiedDirect)
    geometry=('map',0.05,-1.0,2.0)
    engine=adapter.update(from_occupancy(2,2,[0,0,0,0]),geometry)
    assert engine.plan((0,0),(1,1)).path_cost==sqrt(2)
    assert adapter.update(from_occupancy(2,2,[0,-1,0,0]),geometry) is engine
    assert engine.plan((0,0),(1,1)).path_cost==2
