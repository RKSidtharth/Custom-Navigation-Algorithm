"""Longitudinal speed supervisor for a straight, prevalidated route segment."""
from dataclasses import dataclass
from math import hypot, sqrt, isfinite


@dataclass(frozen=True)
class Forecast:
    x: float
    y: float
    vx: float
    vy: float
    sigma: float


class KalmanTrack:
    """Two independent constant-velocity axes sharing a 2x2 covariance."""
    def __init__(self, noise, acceleration=.065):
        if not all(isfinite(v) and v>0 for v in (noise,acceleration)):
            raise ValueError("positive standard deviations required")
        self.r, self.q = noise**2, acceleration**2
        self.time = None

    def observe(self, t, x, y):
        if type(t) is not int or not all(map(isfinite,(x,y))):
            raise ValueError("expected integer tick and finite coordinates")
        if self.time is None:
            self.x,self.y,self.vx,self.vy = x,y,0.,0.
            self.p,self.c,self.v = self.r,0.,1.
        else:
            d = t-self.time
            if d<=0:
                raise ValueError("measurements must be ordered by acquisition tick")
            p,c,v = self.covariance(d)
            dx,dy = x-self.x-d*self.vx,y-self.y-d*self.vy
            k,l = p/(p+self.r),c/(p+self.r)
            self.x += d*self.vx+k*dx
            self.y += d*self.vy+k*dy
            self.vx += l*dx
            self.vy += l*dy
            self.p,self.c,self.v = k*self.r,l*self.r,v-l*c
        self.time = t

    def covariance(self,d):
        # Sum process noise from d independent unit acceleration samples.
        return (self.p+2*d*self.c+d*d*self.v+self.q*d*(4*d*d-1)/12,
                self.c+d*self.v+self.q*d*d/2,self.v+d*self.q)

    def predict(self,t):
        if self.time is None or type(t) is not int or t<self.time:
            raise ValueError("forecast requires a past observation")
        d = t-self.time
        return Forecast(self.x+d*self.vx,self.y+d*self.vy,self.vx,self.vy,
                        sqrt(self.covariance(d)[0]))


def stopping_distance(speed):
    """Distance to rest with half-unit speed decrements each tick."""
    if speed not in (0.,.5,1.):
        raise ValueError("speed outside lattice")
    total = 0.
    while speed>0:
        end = max(0.,speed-.5)
        total += (speed+end)/2
        speed = end
    return total


def line_gap(x,y,dx,dy):
    squared = dx*dx+dy*dy
    a = max(0.,min(1.,-(x*dx+y*dy)/squared)) if squared else 0.
    return hypot(x+a*dx,y+a*dy)


class Supervisor:
    """One-second ticks, speed lattice {0, .5, 1}, discs totaling .73 m."""
    def __init__(self,margin=2.,hold=3):
        if not isfinite(margin) or margin<0 or type(hold) is not int or hold<0:
            raise ValueError("invalid margin or hold")
        self.margin,self.hold = margin,hold

    def decide(self,x,speed,goal,tracks,t):
        if speed not in (0,.5,1) or not isfinite(x) or not isfinite(goal) or goal-x<stopping_distance(speed):
            raise ValueError("invalid speed or insufficient stopping room")
        forecasts = [[o.predict(t+j) for j in range(4+self.hold)] for o in tracks]
        for target in (1.,.5,0.):
            if abs(target-speed)>.5 or x+(speed+target)/2+stopping_distance(target)>goal:
                continue
            if self.accept(x,speed,target,forecasts):
                return target,'proceed' if target else 'hold'
        return max(0.,speed-.5),'emergency'

    def accept(self,x,v,target,forecasts):
        # One commanded tick, then maximum braking and a stationary dwell.
        for j in range(1+int(target*2)+self.hold):
            end = target if not j else max(0.,v-.5)
            travel = (v+end)/2
            for series in forecasts:
                a,b = series[j:j+2]
                gap = line_gap(a.x-x,a.y,a.vx-travel,a.vy)
                # Constant acceleration differs from the chord by <= |a|/8.
                if gap<=.73+abs(end-v)/8+self.margin*max(a.sigma,b.sigma):
                    return False
            x += travel
            v = end
        return True
