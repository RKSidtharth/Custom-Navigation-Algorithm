"""Use exactly the Phase 5 maps, hybrid routes and obstacle ground truth."""
from pathlib import Path
from experiments.phase5.bench import scene
from algorithms.adaptive.hybrid import HybridPlanner

OUT = Path(__file__).parent
if __name__=='__main__':
    with (OUT/'scenes.dat').open('w') as f:
        for layout in range(3):
            grid = scene(layout)[0]
            route = HybridPlanner(grid).plan((7,1),(7,21)).path
            print(*grid._occupancy.astype(int).ravel(),file=f)
            print(len(route),*(v for r,c in route for v in (c,r)),file=f)
            print(layout,route)
        for seed in [*range(100),*range(50000,55100)]:
            _,lag,noise,paths,_ = scene(seed)
            print(seed,lag,noise,len(paths),*(v for p in paths for v in [p[0][0],*[y for x,y in p[10:71]]]),file=f)
