#pragma once
#include "rover.hpp"
#include <stdexcept>

namespace rover {
using Ranges=array<double,72>;

// Rectangular Hungarian minimum-cost assignment, including one available
// unmatched column per row. Costs above the gate cannot force a match.
inline vector<int> assign(const vector<vector<double>>& cost,double gate){
    int n=cost.size();
    if(!n)return {};
    int real=cost.front().size(),m=n+real;
    vector<double> u(n+1),v(m+1);
    vector<int> owner(m+1),pred(m+1),answer(n,-1);
    for(int i=1;i<=n;i++){
        owner[0]=i;
        int j=0;
        vector<double> best(m+1,1e12);
        vector<bool> used(m+1);
        do{
            used[j]=true;
            int a=owner[j],next=0;
            double delta=1e12;
            for(int b=1;b<=m;b++)if(!used[b]){
                double c=(b<=real?cost[a-1][b-1]:gate)-u[a]-v[b];
                if(c<best[b]){best[b]=c;pred[b]=j;}
                if(best[b]<delta){delta=best[b];next=b;}
            }
            for(int b=0;b<=m;b++){
                if(used[b]){u[owner[b]]+=delta;v[b]-=delta;}
                else best[b]-=delta;
            }
            j=next;
        }while(owner[j]);
        do{int old=pred[j];owner[j]=owner[old];j=old;}while(j);
    }
    for(int j=1;j<=real;j++)if(owner[j]&&cost[owner[j]-1][j-1]<gate)
        answer[owner[j]-1]=j-1;
    return answer;
}

struct Return {Point hit,center;};
// DBSCAN with minPts=2 including self. Every non-isolated point is core.
inline vector<Point> clusters(const vector<Return>& cloud,double eps=.65){
    vector<bool> used(cloud.size());
    vector<Point> out;
    for(size_t i=0;i<cloud.size();i++)if(!used[i]){
        vector<size_t> q{i};
        used[i]=true;
        Point total{};
        for(size_t j=0;j<q.size();j++){
            auto &a=cloud[q[j]];
            total=total+a.center;
            for(size_t k=0;k<cloud.size();k++)if(!used[k]&&(cloud[k].hit-a.hit).norm()<=eps){
                used[k]=true;q.push_back(k);
            }
        }
        if(q.size()>=2)out.push_back(total*(1./q.size()));
    }
    return out;
}

struct Target {int id;Track motion;};
struct Tracker {
    vector<Target> active;
    int next_id=1;
    void update(const vector<Point>& z,double t){
        active.erase(std::remove_if(active.begin(),active.end(),[&](const auto&o){
            return t-o.motion.seen>1.5;
        }),active.end());
        vector<vector<double>> costs;
        for(auto &o:active){
            costs.emplace_back();
            double age=t-o.motion.seen;
            for(Point p:z)costs.back().push_back((p-o.motion.at(t)).norm()/(.48+.78*age));
        }
        auto ids=assign(costs,1.);
        vector<bool> used(z.size());
        for(size_t i=0;i<ids.size();i++)if(ids[i]>=0){
            active[i].motion.observe(z[ids[i]],t);
            used[ids[i]]=true;
        }
        for(size_t j=0;j<z.size();j++)if(!used[j])
            active.push_back({next_id++,Track{z[j],{},t}});
    }
};

struct Mapper {
    Map map{};
    int evidence[15][23]{};
    bool observed[15][23]{};
    double dynamic[15][23]{};
    Mapper(){
        for(int r=0;r<15;r++)for(int c=0;c<23;c++)
            map.blocked[r][c]=r==0||r==14||c==0||c==22;
        for(int i=1;i<=21;i++)map.route.push_back({double(i),7});
    }
    static bool inside(int x,int y){return x>=1&&x<=21&&y>=1&&y<=13;}

    void integrate(const Ranges& ranges,const Pose& pose){
        int vote[15][23]{};
        for(int j=0;j<72;j++){
            double z=ranges[j];
            if(!std::isfinite(z)||z<=0||z>7)continue;
            Point d=unit(pose.yaw+2*pi*j/72);
            for(double s=0;s<z-.19;s+=.22){
                Point p=pose.p+d*s;
                int x=std::lround(p.x),y=std::lround(p.y);
                if(inside(x,y))vote[y][x]=-1;
            }
            if(z>=6.92)continue;
            Point hit=pose.p+d*z;
            // Shelves are unit squares with faces on half-integer planes.
            Point inner=hit+d*.15;
            int x=std::lround(inner.x),y=std::lround(inner.y);
            if(!inside(x,y)||vote[y][x]<0)continue;
            if((std::abs(d.x)>.45&&std::abs(hit.x-x+std::copysign(.5,d.x))<.09)||
               (std::abs(d.y)>.45&&std::abs(hit.y-y+std::copysign(.5,d.y))<.09))
                vote[y][x]++;
        }
        bool changed=false;
        for(int y=1;y<=13;y++)for(int x=1;x<=21;x++)if(vote[y][x]){
            observed[y][x]=true;
            int &e=evidence[y][x];
            e=clamp(e+(vote[y][x]<0?-3:std::min(3,vote[y][x])), -4,9);
            bool blocked=e>=4;
            if(map.blocked[y][x]!=blocked){changed=true;map.blocked[y][x]=blocked;}
        }
        if(changed)route();
    }
    // Optimize a monotone route through observed shelves. Unknown cells
    // remain traversable. Emergency local control still uses occupied cells.
    void route(){
        double cost[22][15]{};
        int prev[22][15]{};
        for(int y=1;y<=13;y++)cost[1][y]=y==7?0:1e8;
        for(int x=2;x<=21;x++)for(int y=1;y<=13;y++){
            cost[x][y]=1e10;
            for(int k=std::max(1,y-1);k<=std::min(13,y+1);k++){
                double c=cost[x-1][k]+.05*std::abs(y-7)+.42*(k!=y);
                if(map.blocked[y][x]||map.blocked[k][x]||map.blocked[y][x-1])c+=1000;
                if(c<cost[x][y]){cost[x][y]=c;prev[x][y]=k;}
            }
        }
        for(int x=21,y=7;x>=1;x--){map.route[x-1].y=y;y=prev[x][y];}
    }
    void project(const vector<Target>& targets,double t){
        for(auto &row:dynamic)for(double &v:row)v=0;
        for(auto&o:targets)for(int k=0;k<5;k++){
            Point p=o.motion.at(t+k*.25);
            int x=std::lround(p.x),y=std::lround(p.y);
            if(inside(x,y))dynamic[y][x]=std::max(dynamic[y][x],std::exp(-(t-o.motion.seen)-k*.25));
        }
    }
};

// Suppress long, aligned shelf faces while the map is still sparse.
// A single modeled disc cannot span more than 0.70 m.
inline vector<Return> remove_faces(const vector<Return>& points){
    vector<Return> result;
    for(auto &a:points){
        bool face=false;
        for(bool swap:{false,true}){
            double x=swap?a.hit.y:a.hit.x,y=swap?a.hit.x:a.hit.y;
            double plane=std::floor(x)+.5;
            if(std::abs(x-plane)>.085)continue;
            double lo=y,hi=y;
            int count=0;
            for(auto &b:points){
                double u=swap?b.hit.y:b.hit.x,v=swap?b.hit.x:b.hit.y;
                if(std::abs(u-plane)<.085 && std::abs(y-v)<1.4){
                    count++;
                    lo=std::min(lo,v);
                    hi=std::max(hi,v);
                }
            }
            if(count>=3 && hi-lo>.76)face=true;
        }
        if(!face)result.push_back(a);
    }
    return result;
}

struct Perception {
    Mapper mapper;
    Tracker tracker;
    double last=-100;
    vector<Track> process(const Ranges& z,const Pose& pose,double t,const Map* known=nullptr){
        if(!std::isfinite(t)||t<=last)throw std::invalid_argument("out-of-order scan");
        last=t;
        if(!known)mapper.integrate(z,pose);
        const Map& walls=known?*known:mapper.map;
        vector<Return> cloud;
        for(int j=0;j<72;j++){
            if(!std::isfinite(z[j])||z[j]<=0||z[j]>=6.92)continue;
            Point d=unit(pose.yaw+2*pi*j/72);
            Point hit=pose.p+d*z[j];
            if(walls.wall(hit)<.115)continue;
            cloud.push_back({hit,hit+d*.35});
        }
        tracker.update(clusters(known?cloud:remove_faces(cloud)),t);
        mapper.project(tracker.active,t);
        vector<Track> tracks;
        for(auto&o:tracker.active)tracks.push_back(o.motion);
        return tracks;
    }
};
}
