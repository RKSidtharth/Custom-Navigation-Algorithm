"""Free-heading closed-loop control, common travel budget and absolute-time map events."""
import csv,math
from time import perf_counter
from itertools import pairwise
import numpy as np
from algorithms.grid_search import theta_star
from algorithms.adaptive.certified_suffix import CertifiedSuffix
from algorithms.adaptive.certified_direct import CertifiedDirect
from algorithms.sampling_based import rrt,rrt_star
from experiments.tournament.grid import world,OUT
from experiments.tournament.continuous import scene_for


def clearance(scene,a,b):
    length=math.dist(a,b)
    k=max(1,math.ceil(length*8))
    low=math.inf
    for i in range(k+1):
        x,y=(a[j]+(b[j]-a[j])*i/k for j in (0,1))
        low=min(low,x-scene.bounds.xmin,scene.bounds.xmax-x,y-scene.bounds.ymin,scene.bounds.ymax-y)
        for o in scene.obstacles:
            low=min(low,math.hypot(max(o.xmin-x,0,x-o.xmax),max(o.ymin-y,0,y-o.ymax)))
    return max(0,low-length/(2*k))


def simulate(name,family,seed):
    grid,start,goal=world(family,seed,13)
    position=start[::-1]
    dest=goal[::-1]
    scene=scene_for(grid)
    engine=None
    dist=0.
    least=math.inf
    last_dir=None
    turns=0
    for tick in range(52):
        cell=(3+seed%5,7)
        edit=(cell,tick%8==2) if tick%8 in (2,5) else None
        if edit:
            grid.set_obstacle(*edit)
            scene=scene_for(grid)
        if not scene.free(position):
            yield tick,'occupied_by_event',None,dist,turns,least
            return
        before=perf_counter()
        if name in ('rrt','rrt_star'):
            module=rrt if name=='rrt' else rrt_star
            r=module.plan(scene,position,dest,seed=seed*100+tick,max_iterations=220)
            path=r.path
        else:
            # Connect continuous pose to an adjacent grid center through a
            # checked segment. Use goal distance to break exact ties.
            x,y=position
            near=[(j,i) for i in {math.floor(x),math.ceil(x)} for j in {math.floor(y),math.ceil(y)}
                  if grid.free((j,i)) and scene.edge_free(position,(i,j))]
            if not near:
                yield tick,'no_grid_connector',(perf_counter()-before)*1000,dist,turns,least
                return
            anchor=min(near,key=lambda p:(math.dist(position,p[::-1]),math.dist(p,goal),p))
            if name=='theta_star':
                r=theta_star.plan(grid,anchor,goal)
            else:
                if engine is None:
                    engine=CertifiedDirect(grid) if name=="direct" else CertifiedSuffix(grid)
                if edit:
                    engine.set_obstacle(*edit)
                r=engine.plan(anchor,goal)
            route=[p[::-1] for p in r.path]
            if len(route)>1 and position!=route[0] and scene.edge_free(position,route[1]):
                # Connect the current fractional pose directly to the next
                # waypoint when the intervening segment is collision-free.
                route=route[1:]
            path=(position,*route) if r.success else ()
        elapsed=(perf_counter()-before)*1000
        if not path:
            yield tick,'no_plan',elapsed,dist,turns,least
            return
        remaining=1.
        for a,b in pairwise(path):
            length=math.dist(a,b)
            if not length:
                continue
            moved=min(remaining,length)
            nxt=tuple(a[j]+(b[j]-a[j])*moved/length for j in (0,1)) if moved<length else b
            assert scene.edge_free(position,nxt)
            least=min(least,clearance(scene,position,nxt))
            direction=tuple(round((b[j]-a[j])/length,7) for j in (0,1))
            turns+=last_dir is not None and direction!=last_dir
            last_dir=direction
            position=nxt
            dist+=moved
            remaining-=moved
            if remaining<=1e-10:
                break
        status='arrived' if math.dist(position,dest)<1e-8 else 'moving'
        if tick==51 and status=='moving':
            status='step_limit'
        yield tick,status,elapsed,dist,turns,least
        if status=='arrived':
            return


if __name__=='__main__':
    with (OUT/'free_motion.csv').open('w') as f:
        w=csv.writer(f)
        w.writerow('seed family planner tick status plan_ms travelled turns clearance_lower_cells'.split())
        for seed in range(9101,9109):
            for family in ('empty','rooms','u_shape'):
                for name in ('cert','theta_star','rrt','rrt_star','direct'):
                    for row in simulate(name,family,seed):
                        w.writerow([seed,family,name,*row])
                    f.flush()
