"""Swept disk against occupied squares on a synthetic static map (cell units)."""
import csv
from pathlib import Path
import numpy as np
from algorithms.adaptive.adaptive_planner import AdaptivePlanner
from core.grid_map import GridMap


def clearance(points, obstacles):
    least=float('inf')
    for p in points:
        delta=np.maximum(abs(obstacles-p)-.5,0)
        least=min(least,float(np.sqrt((delta**2).sum(axis=1)).min()))
    return least


if __name__=='__main__':
    with Path(__file__).with_name('robot_grid.csv').open('w') as f:
        writer=csv.writer(f)
        writer.writerow(['opening_cells','radius_cells','success','latency_ms','clearance_lower_bound_cells'])
        for gap in (1,3,5):
            a=np.zeros((25,25),bool)
            a[:,12]=True
            a[12-gap//2:13+gap//2,12]=False
            a[[0,-1],:]=True
            a[:,[0,-1]]=True
            obs=np.argwhere(a)
            for radius in (0,.6,1.6):
                inflated=a.copy()
                for cell in np.ndindex(a.shape):
                    if clearance([np.array(cell)],obs)<=radius:
                        inflated[cell]=True
                r=AdaptivePlanner(GridMap(inflated)).plan((12,3),(12,21))
                # These fixtures have straight centerline solutions; 1-Lipschitz
                # distance gives a conservative bound between samples.
                bound=None
                if r.success:
                    samples=[np.array(p)+(np.array(q)-p)*i/10 for p,q in zip(r.path,r.path[1:]) for i in range(11)]
                    bound=clearance(samples,obs)-.05
                    assert bound>=radius
                writer.writerow([gap,radius,int(r.success),r.planning_time*1000,bound])
