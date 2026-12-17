"""Three-tick discrete MPC following a hybrid global path."""
from math import hypot, pi
from algorithms.adaptive.hybrid import HybridPlanner
from algorithms.adaptive.predictive import DIRECTIONS, Track, clearance

# Clockwise angle in the row-down map frame. Wheel separation is 0.6 m.
def wheels(action):
    v = {'F':1.,'B':-.5,'S':.5}.get(action,0.)
    omega = {'R':pi/2,'L':-pi/2}.get(action,0.)
    return v+.3*omega,v-.3*omega


def advance(p,h,action,grid):
    if action in 'LRW':
        return p,(h+{'L':-1,'R':1,'W':0}[action])%4
    speed = {'F':1,'S':.5,'B':-.5}[action]
    dr,dc = DIRECTIONS[h]
    q = p[0]+speed*dr,p[1]+speed*dc
    # Do not drive sideways from the middle of an edge.
    if (dr and p[1]%1) or (dc and p[0]%1):
        return None
    r,c = q
    if not (0<=r<grid.shape[0] and 0<=c<grid.shape[1]):
        return None
    for a,b in ((int(r),int(c)),(int(r+.5),int(c+.5))):
        if grid[a,b]:
            return None
    if speed==1 and (p[0]%1 or p[1]%1):
        return None
    return q,h


class Navigator:
    def __init__(self,grid,start,goal,evasive=True,*,cautious=None):
        self.global_plan = HybridPlanner(grid)
        self.grid = self.global_plan.grid._occupancy
        self.goal = goal
        self.evasive = evasive
        self.cautious = evasive if cautious is None else cautious
        self.reroutes = self.stalls = self.outages = 0
        self.route = self.global_plan.plan(start,goal).path
        if not self.route:
            raise ValueError('unreachable goal')
        self.idle = 0
        self.best = float('inf')

    def update_route(self,p):
        if p in self.route:
            self.route = self.route[self.route.index(p):]
        distance = hypot(p[0]-self.goal[0],p[1]-self.goal[1])
        if distance<self.best:
            self.best,self.idle = distance,0
        else:
            self.idle += 1
        if not self.evasive or self.idle<6 or p[0]%1 or p[1]%1:
            return
        self.idle = 0
        self.stalls += 1
        start = tuple(map(int,p))
        skip = self.route[1] if len(self.route)>2 else None
        if skip==start:
            skip = None
        if skip:
            self.global_plan.set_obstacle(skip,True)
        try:
            new = self.global_plan.plan(start,self.goal)
        finally:
            if skip:
                self.global_plan.set_obstacle(skip,False)
        if new.success:
            self.route = new.path
            self.reroutes += 1
            self.best = distance

    def decide(self,p,h,tracks,t):
        if p==self.goal:
            return "W"
        self.update_route(p)
        if any(o.time is None or t-o.time>3 for o in tracks):
            self.outages += 1
            return 'W'
        # Convert Kalman x,y to grid row,column once per observation.
        nearby = []
        for o in tracks:
            f = o.predict(t)
            if hypot(f.y-p[0],f.x-p[1])>7+3*hypot(f.vx,f.vy):
                continue
            nearby.append((Track((f.y,f.x),(f.vy,f.vx)),
                           [(2.5 if self.cautious else 1.5)*o.predict(t+j).sigma for j in (1,2,3)]))
        target = self.route[min(3,len(self.route)-1)]
        scripts = ['FFF','FFW','FWW','SWW','WWW','LFF','RFF','LLF','RRF','FLF','FRF','LFR','RFL','FLL','FRR','SSF']
        if self.evasive:
            scripts += ['BWW','BBW','BBL','BBR']
        score,choice = float('inf'),'W'
        cache = {}
        for script in scripts:
            a,k = p,h
            total = 0.
            for j,act in enumerate(script):
                if a==self.goal:
                    act = 'W'
                key = a,k,act,j
                if key not in cache:
                    step = advance(a,k,act,self.grid)
                    penalty = 0.
                    if step:
                        b,_ = step
                        for track,margins in nearby:
                            gap = clearance(a,b,j,track,.38)
                            shortfall = margins[j]-gap
                            penalty += max(0.,shortfall)**2*(20 if self.cautious and j==0 else 8)
                            if gap<=0:
                                penalty += 100
                    cache[key] = step,penalty
                step,penalty = cache[key]
                if not step:
                    break
                a,k = step
                total += (penalty*(1-.23*j)+.045*(act in 'LR')+.12*(act=='B')
                          +.1*hypot(a[0]-target[0],a[1]-target[1]))
            else:
                total += hypot(a[0]-target[0],a[1]-target[1])
                total += .35*min(hypot(a[0]-r,a[1]-c) for r,c in self.route[:6])
                if total<score:
                    score,choice = total,script[0]
        return choice
