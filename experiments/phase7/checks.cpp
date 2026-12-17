#include "../../algorithms/physics/delay_guard.hpp"
#include <cassert>
#include <iostream>
using namespace rover;

int main(){
    Map m;
    for(int y=0;y<15;y++)for(int x=0;x<23;x++)
        m.blocked[y][x]=(x==0||y==0||x==22||y==14);
    Pose p;
    p.p={10,7};
    Fusion f;
    f.fix(p,p.p,0,0);
    f.fix(p,{10,7.58},0,2);
    assert(f.rejected==1 && p.p.y==7);
    f.fix(p,{10,7.01},0,14);
    assert(f.recovered==1 && !f.waiting);
    p.p.y=7;
    // Delayed scan matching returns an offset at acquisition time.
    m.blocked[7][12]=1;
    for(int j=1;j<=13;j++)m.blocked[j][12]=1;
    Pose actual=p;
    actual.p.x+=.04;
    Frame scan{};
    for(int i=0;i<72;i++)
        scan.ranges[i]=m.ray(actual.p,unit(2*pi*i/72));
    auto offset=registration(m,scan,p);
    assert(std::abs(offset.x-.04)<1e-6);
    vector<Track> obs;
    Guard g{m,obs,1.,0.,72};
    assert(g.margin(p,{.25,0})>0);
    Pose rolling=p;rolling.l=rolling.r=1.;
    assert(g.margin(rolling,{1.,0},12)<0);
    bool limited=false,fallback=false;
    g.age=1;
    auto cmd=g.filter(p,{1,0},limited,fallback);
    assert(limited&&fallback&&cmd.v==0&&cmd.w==0);
    g.age=0;
    obs.push_back(Track{{10,5.5},{0,1},1});
    assert(g.margin(p,{})<0);
    obs[0].seen=-10;
    assert(g.margin(p,{})>0);
    // A crossing can be safe at nominal speed but unsafe for the faster branch.
    obs[0]=Track{{10,4.1},{0,1},1};
    assert(g.margin(p,{})<0);
    assert(2.9-20./12>.73+.07+.025*20./12);
    std::cout<<"Guard, scan alignment, localization rejection and recovery checks passed.\n";
}
