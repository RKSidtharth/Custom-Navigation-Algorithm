"""Paired multi-obstacle crossing trials with delayed, noisy sensing."""
import csv
from pathlib import Path
from random import Random
from math import hypot
from algorithms.adaptive.uncertain import KalmanTrack,Supervisor

OUT = Path(__file__).parent
METHODS = {'mean':0.,'one_sigma':1.,'two_sigma':2.}


def scene(seed):
    rng = Random(seed)
    lag = rng.randrange(3)
    noise = rng.choice([.04,.12,.22])
    count = rng.randrange(2,6)
    paths = []
    for i in range(count):
        x = rng.uniform(5,21)
        speed = rng.choice([-1,1])*rng.uniform(.3,1.1)
        when = x+1+rng.uniform(-3,5)
        change = int(when)-rng.randrange(1,5)
        factor = rng.choice([1.,.3,2.,-.75])
        paths.append([(x,speed*(t-when+(factor-1)*max(0,t-change))) for t in range(-10,66)])
    readings = [[None if j>2 and rng.random()<.12 else
                 (x+rng.gauss(0,noise),y+rng.gauss(0,noise))
                 for j,(x,y) in enumerate(path)] for path in paths]
    return lag,noise,paths,readings


def minimum(x,v,w,a,b):
    # Minimize squared separation along the true accelerated trajectory.
    # Derivative is cubic. Split at its turning points and bisect each root.
    u,y = x-a[0],-a[1]
    dy = a[1]-b[1]
    h = (w-v)/2
    if abs(u)>3 or min(abs(a[1]),abs(b[1]))>3 and a[1]*b[1]>0:
        return min(hypot(u,y),hypot(u+v+h,y+dy))
    def derivative(t):
        return (u+t*(v+h*t))*(v+2*h*t)+(y+dy*t)*dy
    cuts = [0.,1.]
    if h:
        disc = (6*v*h)**2-24*h*h*(v*v+2*h*u+dy*dy)
        if disc>0:
            for sign in [-1,1]:
                t = (-6*v*h+sign*disc**.5)/(12*h*h)
                if 0<t<1:
                    cuts.append(t)
    cuts.sort()
    points = cuts.copy()
    for l,r in zip(cuts,cuts[1:]):
        if derivative(l)<0<derivative(r):
            for _ in range(35):
                mid = (l+r)/2
                if derivative(mid)<0:
                    l = mid
                else:
                    r = mid
            points.append((l+r)/2)
    return min(hypot(u+t*(v+h*t),y+dy*t) for t in points)


def simulate(seed,name,scenario):
    lag,noise,paths,readings = scenario
    tracks = [KalmanTrack(noise) for _ in paths]
    control = Supervisor(METHODS[name])
    x = v = 0.
    stopped = emergencies = recoveries = dwell = 0
    status = 'timeout'
    trace = []
    for t in range(-8,65):
        for track,samples in zip(tracks,readings):
            sample = samples[t+10-lag]
            if sample is not None:
                track.observe(t-lag,*sample)
        if t<0:
            continue
        w,mode = control.decide(x,v,24.,tracks,t)
        emergencies += mode=='emergency'
        stopped += v==w==0 and x<24
        recoveries += t>0 and v==0 and w>0
        gap = min(minimum(x,v,w,p[t+10],p[t+11]) for p in paths)-.73
        trace.append((t,x,v,w,mode,gap))
        if gap<=1e-9:
            status = 'stationary_contact' if v==w==0 else 'moving_contact'
            break
        if x==24 and v==w==0:
            dwell += 1
        x += (v+w)/2
        v = w
        if dwell==4:
            status = 'arrival'
            break
    return [seed,name,len(paths),lag,noise,status,t+1,stopped,emergencies,recoveries],trace


if __name__=='__main__':
    with (OUT/'trials.csv').open('w') as f:
        writer = csv.writer(f,lineterminator='\n')
        writer.writerow('seed method obstacles lag noise status ticks stopped emergency restarts'.split())
        for seed in range(40000,41200):
            scenario = scene(seed)
            for name in METHODS:
                writer.writerow(simulate(seed,name,scenario)[0])
            if seed%50==0:
                f.flush()
