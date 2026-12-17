#include "../../algorithms/physics/mpc.hpp"
#include <cassert>
#include <iostream>
using namespace rover;
int main(){
    Pose a,b,c;
    step(a,{1.,0},.1,Terrain{.5,0,0});
    assert(std::abs(a.r-.15)<1e-10 && std::abs(a.p.x-1.0075)<1e-10);
    step(b,{1.,0},.1,Terrain{.1,.1,.1},&c);
    assert(std::abs(b.l-.0981)<1e-10 && b.p.x<c.p.x);
    step(b,{},.1,Terrain{.1,.1,.1});
    assert(b.l==0 && b.r==0);
    Pose turn;
    move(turn,.7,1.3,pi/2);
    assert((turn.p-Point{2,8}).norm()<1e-10);
    assert(std::abs(turn.yaw-pi/2)<1e-10);
    Map m;
    for(int y=0;y<15;y++)for(int x=0;x<23;x++)
        m.blocked[y][x]=y==0||y==14||x==0||x==22;
    Point p{1,7};
    assert(m.ray(p,{-1,0})==.5);
    assert(m.ray(p,{1,0})==7);
    m.blocked[7][4]=1;
    assert(m.ray(p,{1,0})==2.5);
    assert(std::abs(m.wall({3.25,7})-.25)<1e-10);
    Scene scene{12,0,0,{{}}};
    scene.objects[0].x=5;scene.objects[0].y.fill(7);
    std::mt19937 rng(17);
    Pose start;
    assert(scan(m,scene,start,start,0,rng).count[0]==0);
    m.blocked[7][4]=0;
    assert(scan(m,scene,start,start,0,rng).count[0]>0);
    assert(swept({1,0},{-1,0})==0);
    std::cout<<"Torque, traction, slip, braking, arc, ray, occlusion and crossing checks passed.\n";
}
