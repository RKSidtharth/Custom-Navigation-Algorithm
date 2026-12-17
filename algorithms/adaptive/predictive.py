"""Finite-horizon space-time A* for a stop-and-turn circular robot."""
from dataclasses import dataclass
from heapq import heappop, heappush
from itertools import count
from math import hypot, isfinite, dist

DIRECTIONS = ((0,1),(1,0),(0,-1),(-1,0))


@dataclass(frozen=True)
class Track:
    position: tuple
    velocity: tuple
    radius: float = .35

    def __post_init__(self):
        if (len(self.position)!=2 or len(self.velocity)!=2 or self.radius < 0
                or not all(isfinite(x) for x in (*self.position,*self.velocity,self.radius))):
            raise ValueError("invalid track")

    @classmethod
    def observe(cls, previous, current, radius=.35):
        return cls(current, tuple(y-x for x,y in zip(previous,current)),radius)

    def at(self,t):
        return tuple(x+t*v for x,v in zip(self.position,self.velocity))


def clearance(a,b,t,track,radius):
    """Minimum disc surface separation over an entire tick of linear motion."""
    x,y = track.at(t)
    u,v = a[0]-x,a[1]-y
    dx,dy = b[0]-a[0]-track.velocity[0],b[1]-a[1]-track.velocity[1]
    norm = dx*dx+dy*dy
    tau = min(1.,max(0.,-(u*dx+v*dy)/norm)) if norm else 0.
    return hypot(u+tau*dx,v+tau*dy)-radius-track.radius


@dataclass(frozen=True)
class Route:
    poses: tuple
    actions: tuple
    effort: float
    risk: float
    cost: float
    expanded: int


class PredictivePlanner:
    def __init__(self,grid,radius=.38,energy_weight=.25,risk_weight=.5):
        if not all(isfinite(x) and x>=0 for x in (radius,energy_weight,risk_weight)):
            raise ValueError("invalid radius or weight")
        self.grid = grid.copy()
        self.radius = radius
        self.energy_weight = energy_weight
        self.risk_weight = risk_weight
        self._free = {}

    def free(self,p):
        if p not in self._free:
            # Blocked squares include their boundary. Along a cardinal unit
            # move the closest approach to any square occurs at an endpoint.
            n = int(self.radius+.5)
            self._free[p] = all(self.grid.free((p[0]+i,p[1]+j))
                for i in range(-n,n+1) for j in range(-n,n+1)
                if hypot(max(0,abs(i)-.5),max(0,abs(j)-.5))<=self.radius)
        return self._free[p]

    def plan(self,start,goal,tracks=(),*,heading=0,horizon=100,budget=100000):
        if any(type(x) is not int for x in (heading,horizon,budget)) or not 0<=heading<4 or horizon<0 or budget<1:
            raise ValueError("invalid heading, horizon or expansion budget")
        if not self.grid.in_bounds(start) or not self.grid.in_bounds(goal):
            raise ValueError("invalid endpoints")
        tracks = tuple(tracks)
        if not self.free(start) or not self.free(goal) or any(
                dist(start,o.position)<=self.radius+o.radius for o in tracks):
            return None

        def lower(p,h):
            dy,dx = goal[0]-p[0],goal[1]-p[1]
            dirs = ([0 if dx>0 else 2] if dx else [])+([1 if dy>0 else 3] if dy else [])
            turns = min((min((d-h)%4,(h-d)%4) for d in dirs),default=0)+int(len(dirs)==2)
            moves = abs(dx)+abs(dy)
            return moves+turns+self.energy_weight*(moves+.45*turns)

        root = start,heading,0
        serial = count()
        queue = [(lower(start,heading),0,next(serial),root)]
        best = {root:0.}
        parent = {}
        expanded = 0
        while queue:
            _,negative,_,state = heappop(queue)
            cost = -negative
            if cost>best[state]:
                continue
            p,h,t = state
            if p==goal:
                poses,actions = [(p,h)],[]
                effort = risk = 0.
                while state!=root:
                    state,label,e,r = parent[state]
                    actions.append(label)
                    poses.append(state[:2])
                    effort += e
                    risk += r
                return Route(tuple(reversed(poses)),tuple(reversed(actions)),effort,risk,cost,expanded)
            if t>=horizon:
                continue
            if expanded>=budget:
                return None
            expanded += 1
            dy,dx = DIRECTIONS[h]
            for label,q,k,e in [('F',(p[0]+dy,p[1]+dx),h,1.),('W',p,h,.08),
                                ('L',p,(h-1)%4,.45),('R',p,(h+1)%4,.45)]:
                if abs(q[0]-goal[0])+abs(q[1]-goal[1])+t+1>horizon or not self.free(q):
                    continue
                gap = min((clearance(p,q,t,o,self.radius) for o in tracks),default=float('inf'))
                if gap<=1e-10:
                    continue
                r = max(0.,1.-gap)**2
                new = cost+1+self.energy_weight*e+self.risk_weight*r
                child = q,k,t+1
                if new<best.get(child,float('inf')):
                    best[child] = new
                    parent[child] = state,label,e,r
                    heappush(queue,(new+lower(q,k),-new,next(serial),child))
        return None
