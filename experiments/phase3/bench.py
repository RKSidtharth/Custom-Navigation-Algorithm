"""Paired closed-loop simulations with hidden speed changes."""
import csv
from pathlib import Path
from time import perf_counter
from math import dist
import numpy as np
from algorithms.adaptive.predictive import PredictivePlanner, Track, clearance
from core.grid_map import GridMap

OUT = Path(__file__).parent


def scenario(seed, burst=False):
    rng = np.random.default_rng(seed)
    n = (32,64,100)[seed%3]
    m = n//2
    a = rng.random((n,n))<.18
    a[m-2:m+3,:] = False
    if seed%2:
        a[m,5:8] = True
    col = int(rng.integers(n//2,n-6))
    crossing = col-1+(6 if seed%2 else 0)+int(rng.integers(-2,3))
    speed = float(rng.choice([.25,.375,.5]))
    a[:,col] = False
    change = seed%4>=2
    def actual(t):
        if burst:
            return m+speed*(t-crossing+3*max(0,t-crossing+4)),col
        slow = max(0,t-crossing+3) if change else 0
        return m+speed*(t-crossing-.75*slow),col
    return GridMap(a),(m,1),(m,n-2),actual


def simulate(seed,method,burst=False):
    grid,p,g,actual = scenario(seed,burst)
    planner = PredictivePlanner(grid,energy_weight=0 if method=='time_only' else .25,
                                risk_weight=0 if method=='time_only' else .5)
    h = 0
    trace = [p]
    moves = []
    pending = []
    calls = 0
    effort = elapsed = 0.
    minimum = float('inf')
    status = 'timeout'
    deadline = grid.shape[0]+25
    for t in range(deadline):
        obs = Track.observe(actual(t-1),actual(t))
        model = Track(obs.position,(0,0)) if method=='snapshot' else obs
        changed = method!='snapshot' and t and obs.velocity!=previous
        previous = obs.velocity
        if not pending or changed or clearance(p,pending[-1][0][0],0,model,planner.radius)<=1e-10:
            before = perf_counter()
            plan = planner.plan(p,g,[model],heading=h,horizon=deadline-t,budget=12000)
            elapsed += perf_counter()-before
            calls += 1
            if plan is None:
                status = 'no_plan'
                break
            pending = list(zip(plan.poses[1:],plan.actions))[::-1]
        (q,h),action = pending.pop()
        # Independent geometric replay using the true endpoints for this tick.
        u = np.subtract(p,actual(t))
        v = np.subtract(q,actual(t+1))
        d = v-u
        alpha = np.clip(-u.dot(d)/d.dot(d),0,1) if d.dot(d) else 0.
        gap = np.linalg.norm(u+alpha*d)-planner.radius-obs.radius
        minimum = min(gap,minimum)
        moves.append(action)
        effort += dict(F=1.,W=.08,L=.45,R=.45)[action]
        trace.append(q)
        p = q
        if gap<=1e-10:
            status = 'contact'
            break
        if p==g:
            status = 'arrival'
            break
    return [seed,grid.shape[0],int(seed%2),int(seed%4>=2 and not burst),method,status,len(moves),
            moves.count('W'),effort,minimum,calls,elapsed*1000],trace


def run(burst):
    with (OUT/("burst.csv" if burst else "trials.csv")).open('w') as f:
        w = csv.writer(f,lineterminator='\n')
        w.writerow('seed size detour slowdown method status ticks waits effort min_gap calls plan_ms'.split())
        for seed in range(6300,6420) if burst else range(6000,6240):
            for method in np.random.default_rng(seed).permutation(['snapshot','predictive','time_only']):
                w.writerow(simulate(seed,method,burst)[0])
            f.flush()

if __name__=='__main__':
    run(False)
    run(True)
