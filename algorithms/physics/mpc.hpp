#pragma once
#include "rover.hpp"
namespace rover {
inline Command pursuit(const Map&m,const Pose&s){
    auto delta=m.target(s.p.x+1.1)-s.p;
    double angle=std::remainder(std::atan2(delta.y,delta.x)-s.yaw,2*pi);
    double v=std::min(1.08,1.5*delta.norm())*std::max(0.,std::cos(angle));
    return {v,clamp(2*v*std::sin(angle)/std::max(.45,delta.norm())+(v<.15?angle:0.),-2.,2.)};
}
struct Plan {Command a,b;};
struct Controller {
    const Map &map;
    const vector<Track> &tracks;
    double time;
    bool forecast;
    double extra_clearance=0.;
    double score(Pose s,Plan plan)const{
        double cost=0;
        for(int k=1;k<=10;k++){
            Command u=k<=3?plan.a:(k<=7?plan.b:Command{});
            auto old=s.p;
            step(s,u,dt,Terrain{.135,.035,.035});
            double wall=map.wall(s.p);
            if(wall<.40)cost+=100*(11-k);
            cost+=85*sq(std::max(0.,.54-wall));
            for(auto &o:tracks){
                if(time-o.seen>1.25)continue;
                double t0=time+(forecast?(k-1)*dt:0),t1=time+(forecast?k*dt:0);
                double gap=swept(old-o.at(t0),s.p-o.at(t1))-.73;
                if(gap<.05)cost+=120*(11-k);
                cost+=14*sq(std::max(0.,.38+extra_clearance+.1*(time-o.seen)+.022*k-gap));
            }
            double lateral=(s.p-map.target(s.p.x)).norm();
            cost+=.27*sq(lateral)+.021*sq(u.w);
        }
        auto goal=Point{21,7}-s.p;
        auto aim=map.target(s.p.x+.9)-s.p;
        double align=aim.norm()<.2?0:1-aim.dot(unit(s.yaw))/aim.norm();
        return cost+3*goal.norm()+align+.1*sq(plan.a.v-plan.b.v);
    }
    Command decide(Pose s,int policy,bool &brake)const{
        Command guide=pursuit(map,s);
        brake=false;
        if(policy==0){
            for(auto &o:tracks)if(time-o.seen<=1.25){
                auto rel=o.at(time)-s.p;
                if(rel.norm()<1.42&&rel.dot(unit(s.yaw))>0){brake=true;return {};}
            }
            return guide;
        }
        Plan best{};
        double value=score(s,best);
        auto test=[&](Plan p){
            double candidate=score(s,p);
            if(candidate<value){value=candidate;best=p;}
        };
        test({guide,guide});
        for(double turn:{-.6,-.3,-.15,0.,.15,.3,.6}){
            test({{.52,turn},{.62,-turn}});
            test({{.26,turn},{.38,-turn*.7}});
        }
        test({guide,{}});
        test({{-.38,0},{}});
        for(double w:{-1.25,-.55,0.,.55,1.25})
            test({{.94,w},{.95,-w*.8}});
        // Bounded coordinate search over both continuous control blocks.
        for(double scale:{.38,.15,.06}){
            for(int j=0;j<4;j++){
                auto base=best;
                for(double sign:{-1.,1.}){
                    Plan p=base;
                    Command &u=j<2?p.a:p.b;
                    if(j%2)u.w=clamp(u.w+sign*scale,-2.,2.);
                    else u.v=clamp(u.v+sign*scale,-.5,1.15);
                    test(p);
                }
            }
        }
        if(value>450){brake=true;return {};}
        brake=best.a.v<=0&&s.l+s.r>.5;
        return best.a;
    }
};
}
