"""Reconstruct poses from wheel speeds and check independent swept geometry."""
from math import cos,sin,pi,dist,hypot
from experiments.phase5.bench import simulate,scene
from experiments.phase5.report import load
from algorithms.adaptive.evasive import wheels


def verify(seed,method,table):
    data = scene(seed)
    grid,_,_,paths,_ = data
    row,trace = simulate(seed,method=='integrated',data,cautious=method!='restricted')
    assert list(map(str,row))==list(table[seed].values())
    x,y,angle = 1.,7.,0.
    for t,r,c,h,action,nr,nc,gap,_,_ in trace:
        assert dist((x,y),(c,r))<1e-7
        assert cos(angle-h*pi/2)>.9999999
        left,right = wheels(action)
        speed = (left+right)/2
        x += speed*cos(angle)
        y += speed*sin(angle)
        angle += (left-right)/.6
        assert dist((x,y),(nc,nr))<1e-7
        # Each axial segment sweeps a capsule. Check all neighboring shelf squares.
        for rr in range(int(min(r,nr))-1,int(max(r,nr))+2):
            for cc in range(int(min(c,nc))-1,int(max(c,nc))+2):
                if not grid.free((rr,cc)):
                    dy = max(min(r,nr)-rr,rr-max(r,nr),0)
                    dx = max(min(c,nc)-cc,cc-max(c,nc),0)
                    assert hypot(max(0,dy-.5),max(0,dx-.5))>.38
        closest = float('inf')
        for path in paths:
            a,b = path[t+10:t+12]
            start = (c-a[0],r-a[1])
            end = (nc-b[0],nr-b[1])
            u,v,w = hypot(*start),hypot(*end),dist(start,end)
            z = min(u,v)
            if w and abs(u*u-v*v)<w*w:
                z = abs(start[0]*end[1]-start[1]*end[0])/w
            closest = min(closest,z)
        assert abs(closest-.73-gap)<1e-7
    return len(trace)


if __name__=='__main__':
    tables = load()
    total = sum(verify(seed,m,table) for seed in range(50000,55100,17) for m,table in tables.items())
    print('900 exact row replays matched across the three methods.')
    print(total,'ticks checked for wheel odometry, static clearance and swept obstacle separation.')
