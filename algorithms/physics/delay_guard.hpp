#pragma once
#include "mpc.hpp"

namespace rover {
// Use static shelf returns close to the predicted wall. Correct only on the
// axis normal to a face. Reject corners and foreground obstacle returns.
inline Point registration(const Map&m,const Frame&scan,const Pose&at_capture){
    vector<double> rx,ry;
    for(int j=0;j<72;j++){
        double z=scan.ranges[j];
        if(z<=0||z>5.5)continue;
        Point d=unit(at_capture.yaw+2*pi*j/72);
        double expected=m.ray(at_capture.p,d);
        if(std::abs(z-expected)>.15)continue;
        Point hit=at_capture.p+d*expected;
        if(std::abs(d.x)>.75 && std::abs(hit.x-std::floor(hit.x)-.5)<1e-6)
            rx.push_back((expected-z)*d.x);
        else if(std::abs(d.y)>.75 && std::abs(hit.y-std::floor(hit.y)-.5)<1e-6)
            ry.push_back((expected-z)*d.y);
    }
    auto robust=[](vector<double>&a){
        if(a.size()<5)return 0.;
        std::sort(a.begin(),a.end());
        return clamp(a[a.size()/2],-.05,.05);
    };
    return {robust(rx),robust(ry)};
}

struct Fusion {
    int rejected=0, last_fix=-1, recovered=0;
    Point pending{};
    bool waiting=false;
    // Require confirmation of a discontinuous absolute position fix.
    void fix(Pose &p,Point z,double heading,int tick){
        if((p.p-z).norm()>.24 || std::abs(std::remainder(heading-p.yaw,2*pi))>.2){
            Point delta=z-p.p;
            if(!waiting || (delta-pending).norm()>.09){
                pending=delta;waiting=true;rejected++;return;
            }
        }
        if(waiting || (last_fix>=0 && tick-last_fix>2))recovered++;
        p.p=z;p.yaw=heading;waiting=false;last_fix=tick;
    }
    // Machine model supplies encoder increments and a separate simulated gyro.
    void propagate(Pose& est,Point prior,double yaw,double angle){
        Point travel=est.p-prior;
        est.p=prior+travel*.965;
        est.yaw=yaw+.93*angle+.07*(est.yaw-yaw);
    }
};

struct Guard {
    const Map& map;
    const vector<Track>& tracks;
    double time, age;
    int usable;

    // Simulate one action followed by braking on the low traction surface.
    // Nonnegative margin is required for each enumerated hypothesis.
    double margin(Pose p, Command action,int drive=3) const {
        double reserve=10;
        for(int j=1;j<=20;j++){
            Point old=p.p;
            step(p,j<=drive?Command{action.v,j<=3?action.w:0.}:Command{},1./12,Terrain{.105,.035,.035});
            double t=time+j/12.;
            if(map.wall(p.p)<.402)return -100.;

            for(const auto&o:tracks){
                double stale=time-o.seen;
                if(stale>1.5 || (o.pos-old).dot(o.pos-old)>36)continue;
                double pad=.07+.14*stale+.025*(t-time);
                for(double factor:{.7,1.,1.3}){
                    Point speed=o.velocity*factor;
                    Point end=o.pos+speed*(t-o.seen);
                    double gap=swept(old-end+speed*(1./12),p.p-end)-.73-pad;
                    reserve=std::min(reserve,gap);

                }
            }
        }
        return reserve;
    }

    Command filter(const Pose&p,Command u,bool& limited,bool& fallback)const{
        if(age>.75 || usable<24){
            limited=true;fallback=true;return {};
        }
        // Aisle openings are occluded when a lateral ray crosses shelving.
        Point forward=unit(p.yaw);
        Point normal={-forward.y,forward.x};
        double sight=std::min(map.ray(p.p,normal),map.ray(p.p,normal*(-1)));
        double cap=sight<1.6 ? 1.08-.27*age : 1.15;
        if(u.v>cap){
            double scale=cap/u.v;
            u.v=cap;u.w*=scale;limited=true;
        }
        if(margin(p,u)>=0 || margin(p,u,12)>=0)return u;
        limited=true;
        // Do not stop inside the predicted crossing just because the
        // braking envelope is infeasible. Consider clearing it in either direction.
        Command best{};
        double value=margin(p,{});
        if(value>=0)return {};
        fallback=true;
        for(auto cand:{u,Command{.95,0},Command{-.55,0},Command{.45,u.w}}){
            double score=margin(p,cand,12);
            if(score>value+.002){value=score;best=cand;}
        }
        return best;
    }
};
}
