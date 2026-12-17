"""Disjoint warehouse geometries and independently randomized crossing traffic."""
from pathlib import Path
from random import Random
import numpy as np
from core.grid_map import GridMap
from algorithms.adaptive.hybrid import HybridPlanner

OUT=Path(__file__).parent
# Shelf starts, then lane offsets. +/-1 leaves a single passable row.
LAYOUTS=[
 ((4,10,16),(0,0,0)),((4,10,16),(0,1,0)),((4,10,16),(-1,0,1)),
 ((5,10,15),(1,0,0)),((5,10,15),(0,-1,0)),((5,10,15),(1,1,0)),
 ((4,9,16),(0,0,-1)),((4,9,16),(-1,-1,0)),((4,9,16),(0,1,1)),
 ((5,11,16),(-1,0,0)),((5,11,16),(0,0,1)),((5,11,16),(1,0,-1)),
 ((4,11,17),(1,0,1)),((5,12,17),(0,-1,-1)),
 ((4,10,15),(1,-1,0)),((5,10,17),(0,1,-1))]
SPLITS={'train':(80000,12000),'validation':(92000,1200),'familiar':(94000,2400),'unseen':(97000,2400)}


def warehouse(layout):
    starts,offsets=LAYOUTS[layout]
    grid=np.zeros((15,23),bool)
    grid[[0,-1],:]=True
    grid[:,[0,-1]]=True
    for x,y in zip(starts,offsets):
        grid[2:6+2*max(0,y),x:x+3]=True
        grid[9+2*min(0,y):13,x:x+3]=True
    g=GridMap(grid)
    route=HybridPlanner(g).plan((7,1),(7,21)).path
    assert [c for r,c in route]==list(range(1,22)),layout
    return grid,route


def scenario(seed,layout):
    rng=Random(seed)
    lag=rng.randrange(3)
    noise=rng.choice([.04,.08,.12])
    fault=rng.random()<.2
    lanes=[i for i in range(3,21) if all(not x<=i<=x+2 for x in LAYOUTS[layout][0])]
    obstacles=[]
    for x in rng.sample(lanes,rng.randint(2,4)):
        speed=rng.choice([-1,1])*rng.uniform(.35,.95)
        crossing=x+rng.uniform(-3,8)
        switch=int(crossing)-rng.randint(1,4)
        accel=rng.choice([1.,1.,.4,-.7,1.5])
        obstacles.extend([x,*[min(13.,max(1.,7+speed*(t-crossing+(accel-1)*max(0,t-switch)))) for t in range(61)]])
    return [seed,layout,int(fault),lag,noise,len(obstacles)//62,*obstacles]


if __name__=='__main__':
    with (OUT/'scenes.dat').open('w') as f:
        for i in range(len(LAYOUTS)):
            grid,route=warehouse(i)
            print(*grid.astype(int).ravel(),file=f)
            print(len(route),*(v for r,c in route for v in (c,r)),file=f)
        for split,(start,count) in SPLITS.items():
            for j in range(count):
                print(*scenario(start+j,12+j%4 if split=='unseen' else j%12),file=f)
