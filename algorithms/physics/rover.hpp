#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>
#include <random>
#include <istream>

namespace rover {
using std::array;
using std::vector;
using std::clamp;
constexpr double pi=3.141592653589793, dt=.25, mass=22., radius=.1, width=.6;
constexpr double torque=1.65, top=1.35;
inline double sq(double x){return x*x;}
struct Point {
    double x=0,y=0;
    Point operator+(Point b)const{return {x+b.x,y+b.y};}
    Point operator-(Point b)const{return {x-b.x,y-b.y};}
    Point operator*(double a)const{return {x*a,y*a};}
    double dot(Point b)const{return x*b.x+y*b.y;}
    double norm()const{return std::sqrt(dot(*this));}
};
inline Point unit(double a){return {std::cos(a),std::sin(a)};}
inline double swept(Point a,Point b){
    auto d=b-a;
    return (a+d*clamp(-a.dot(d)/std::max(1e-15,d.dot(d)),0.,1.)).norm();
}
struct Command {double v=0,w=0;};
struct Pose {Point p={1,7}; double yaw=0,l=0,r=0;};
inline void move(Pose &s,double left,double right,double h){
    double turn=(right-left)*h/width;
    double scale=std::abs(turn)<1e-8 ? 1. : std::sin(turn/2)/(turn/2);
    s.p=s.p+unit(s.yaw+turn/2)*((right+left)*h*.5*scale);
    s.yaw+=turn;
}
struct Terrain {double friction=.18,slipL=.025,slipR=.025;};
// Independent wheel force limit. Each wheel supports half the chassis mass.
inline void step(Pose &s,Command u,double h,const Terrain &floor,Pose *odom=nullptr){
    const double limit=h*std::min(2*torque/(radius*mass),floor.friction*9.81);
    auto next=[&](double v,double ref){
        return v+clamp(clamp(ref,-top,top)-v,-limit,limit);
    };
    double l=next(s.l,u.v-width*u.w/2),r=next(s.r,u.v+width*u.w/2);
    double a=(s.l+l)/2,b=(s.r+r)/2;
    if(odom) move(*odom,a*1.003,b*.997,h);
    move(s,a*(1-floor.slipL),b*(1-floor.slipR),h);
    s.l=l;s.r=r;
}

struct Map {
    int blocked[15][23]{};
    vector<Point> route;
    double wall(Point p)const{
        if(p.x<.5||p.x>=21.5||p.y<.5||p.y>=13.5)return 0;
        double result=4;
        int x=int(p.x+.5),y=int(p.y+.5);
        for(int j=y-1;j<=y+1;j++)for(int i=x-1;i<=x+1;i++)
            if(blocked[j][i])result=std::min(result,sq(std::max(0.,std::abs(p.x-i)-.5))+sq(std::max(0.,std::abs(p.y-j)-.5)));
        return std::sqrt(result);
    }
    // Exact ray traversal through occupied unit squares.
    double ray(Point p,Point d)const{
        int x=int(p.x+.5),y=int(p.y+.5);
        int sx=d.x>=0?1:-1,sy=d.y>=0?1:-1;
        double dx=1/std::max(1e-12,std::abs(d.x)),dy=1/std::max(1e-12,std::abs(d.y));
        double tx=(.5+sx*(x-p.x))*dx,ty=(.5+sy*(y-p.y))*dy;
        while(std::min(tx,ty)<7){
            if(tx<ty){x+=sx;if(blocked[y][x])return tx;tx+=dx;}
            else{y+=sy;if(blocked[y][x])return ty;ty+=dy;}
        }
        return 7;
    }
    Point target(double x)const{
        x=clamp(x,1.,21.);
        auto a=route[int(x)-1],b=route[std::min(20,int(x))];
        return a+(b-a)*(x-int(x));
    }
};
struct Object {
    double x;
    array<double,61> y;
    Point at(double time)const{
        int k=std::min(59,int(time));
        return {x,y[k]+(time-k)*(y[k+1]-y[k])};
    }
};
struct Scene {int seed,lag;double noise;vector<Object> objects;};
struct Track {
    Point pos,velocity;
    double seen=-100;
    Point at(double t)const{return pos+velocity*(t-seen);}
    void observe(Point z,double t){
        double h=t-seen;
        if(h>1.5){pos=z;velocity={};}
        else {
            auto residual=z-at(t);
            pos=at(t)+residual*.68;
            velocity=velocity+residual*(.23/h);
            if(velocity.norm()>1.5) velocity=velocity*(1.5/velocity.norm());
        }
        seen=t;
    }
};
struct Frame {
    array<Point,4> sum{};
    array<int,4> count{};
    array<double,72> ranges{};
};
// Simulated index identifies each return. True centers never enter the controller.
inline Frame scan(const Map&m,const Scene&scene,const Pose&s,const Pose&odom,double t,std::mt19937 &rng){
    Frame f;
    std::normal_distribution<double> noise(0,scene.noise*.4);
    std::uniform_real_distribution<double> uniform(0,1);
    array<Point,4> centers;
    for(size_t i=0;i<scene.objects.size();i++)centers[i]=scene.objects[i].at(t)-s.p;
    for(int j=0;j<72;j++){
        double angle=2*pi*j/72;
        auto d=unit(s.yaw+angle);
        double range=m.ray(s.p,d);
        int id=-1;
        for(size_t i=0;i<scene.objects.size();i++){
            auto c=centers[i];double projection=c.dot(d);
            double disc=sq(.35)-c.dot(c)+sq(projection);
            if(projection<=0||disc<0)continue;
            double hit=projection-std::sqrt(disc);
            if(hit<range){range=hit;id=int(i);}
        }
        range=clamp(range+noise(rng),.01,7.);
        if(uniform(rng)<.06){f.ranges[j]=-1;continue;}
        f.ranges[j]=range;
        if(id>=0){
            f.sum[id]=f.sum[id]+odom.p+unit(odom.yaw+angle)*(range+.35);
            f.count[id]++;
        }
    }
    return f;
}
}
