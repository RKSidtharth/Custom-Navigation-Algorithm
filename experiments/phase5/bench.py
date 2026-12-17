"""Warehouse replay and paired tests. One simulated second per command."""
import csv
from pathlib import Path
from random import Random
from math import hypot
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from core.grid_map import GridMap
from algorithms.adaptive.evasive import Navigator,advance
from algorithms.adaptive.uncertain import KalmanTrack

OUT = Path(__file__).parent
FIELDS = 'seed layout method lag noise status ticks forward slow turns reverse waits stalls reroutes stale recovered'.split()


def scene(seed):
    rng = Random(seed)
    layout = seed%3
    grid = np.zeros((15,23),bool)
    grid[[0,-1],:] = True
    grid[:,[0,-1]] = True
    for col in (4,10,16):
        grid[2:6,col:col+3] = True
        grid[9:13,col:col+3] = True
    if layout==1:
        grid[6:8,10:13] = True
    if layout==2:
        grid[7:9,4:7] = True
        grid[6:8,16:19] = True
    lag = rng.randrange(3)
    noise = rng.choice([.04,.12])
    paths,samples = [],[]
    for x in rng.sample([3,8,9,14,15,20],rng.randint(2,4)):
        speed = rng.choice([-.8,-.5,.5,.8])
        cross = x-1+layout*3+rng.uniform(-3,5)
        switch = int(cross)-2
        factor = rng.choice([1.,1.,-.7,.45,1.5])
        path = [(x,min(13.,max(1.,7+speed*(t-cross+(factor-1)*max(0,t-switch))))) for t in range(-10,62)]
        paths.append(path)
        fail = rng.randint(4,22) if rng.random()<.22 else -20
        samples.append([None if j>=5 and (fail<=j-10<fail+4 or rng.random()<.06)
                        else (a+rng.gauss(0,noise),b+rng.gauss(0,noise))
                        for j,(a,b) in enumerate(path)])
    return GridMap(grid),lag,noise,paths,samples


def simulate(seed,evasive,data,*,cautious=None):
    grid,lag,noise,paths,samples = data
    p,h,goal = (7,1),0,(7,21)
    nav = Navigator(grid,p,goal,evasive,cautious=cautious)
    filters = [KalmanTrack(noise) for _ in paths]
    trace = []
    status = 'timeout'
    dwell = 0
    recovered = 0
    stale = False
    for t in range(-8,60):
        for track,obs in zip(filters,samples):
            z = obs[t+10-lag]
            if z is not None:
                track.observe(t-lag,*z)
        if t<0:
            continue
        previous = nav.outages
        action = 'W' if p==goal else nav.decide(p,h,filters,t)
        if nav.outages>previous:
            stale = True
        elif stale and action in 'FSB':
            stale = False
            recovered += 1
        q,k = advance(p,h,action,nav.grid)
        gap = float('inf')
        for path in paths:
            x,y = path[t+10]
            y2 = path[t+11][1]
            dx,dy = p[1]-x,p[0]-y
            u,v = q[1]-p[1],q[0]-p[0]-y2+y
            denom = u*u+v*v
            a = min(1,max(0,-(dx*u+dy*v)/denom)) if denom else 0.
            gap = min(gap,hypot(dx+a*u,dy+a*v)-.73)
        trace.append((t,*p,h,action,*q,gap,nav.reroutes,nav.outages))
        if gap<=1e-9:
            status = 'moving_contact' if p!=q else 'stationary_contact'
            break
        if p==goal:
            dwell += 1
        p,h = q,k
        if dwell==3:
            status = 'arrival'
            break
    acts = ''.join(s[4] for s in trace)
    return [seed,seed%3,'integrated' if evasive else ("cautious" if cautious else "restricted"),lag,noise,status,len(trace),
            acts.count('F'),acts.count('S'),acts.count('L')+acts.count('R'),acts.count('B'),
            acts.count('W'),nav.stalls,nav.reroutes,nav.outages,recovered],trace


def paired(seed):
    data = scene(seed)
    return [simulate(seed,m,data)[0] for m in (False,True)]


if __name__=='__main__':
    with ProcessPoolExecutor(7) as pool,(OUT/'runs.csv').open('w') as f:
        w = csv.writer(f,lineterminator='\n')
        w.writerow(FIELDS)
        for rows in pool.map(paired,range(50000,55100),chunksize=10):
            w.writerows(rows)
            if rows[0][0]%100==0:
                f.flush()
