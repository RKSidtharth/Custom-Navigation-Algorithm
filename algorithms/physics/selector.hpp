#pragma once
#include "delay_guard.hpp"
#include <stdexcept>

namespace rover {
constexpr int states=3*4*2*2*3, actions=3, period=8;
using Table=array<int,states>;

inline int context(const Map& m,const Pose& p,const vector<Track>& tracks,
                   double t,double age,int lag){
    if(lag<0 || lag>2)throw std::invalid_argument("invalid delay");
    double gap=10.;
    Point motion=unit(p.yaw)*std::max(.45,(p.l+p.r)*.5);
    for(auto &o:tracks)if(t-o.seen<=1.5)
        gap=std::min(gap,swept(p.p-o.at(t),p.p+motion*2.-o.at(t+2)));
    int risk=age>.75?3:(gap<1.35?2:(gap<3.?1:0));
    int tight=m.wall(p.p)<.88 || m.wall(m.target(p.p.x+1.))<.88;
    int moving=std::abs(p.l+p.r)>1.;
    int stage=p.p.x<7.?0:(p.p.x<15.?1:2);
    return (((lag*4+risk)*2+tight)*2+moving)*3+stage;
}

inline Command execute(const Guard& guard,const Pose& p,Command u,int action,
                       bool& limited,bool& emergency){
    if(action<0||action>=actions)throw std::invalid_argument("invalid profile");
    constexpr double caps[]={1.15,.80,.52};
    if(u.v>caps[action]){
        u.w*=caps[action]/u.v;
        u.v=caps[action];
    }
    // The learned policy never bypasses the independent Phase 7 filter.
    return guard.filter(p,u,limited,emergency);
}
}
