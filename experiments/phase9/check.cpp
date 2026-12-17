#include "../../algorithms/physics/perception.hpp"
#include <cassert>
#include <iostream>
using namespace rover;

double brute(const vector<vector<double>>& cost,int i,int mask){
    if(i==int(cost.size()))return 0;
    double best=1.+brute(cost,i+1,mask);
    for(int j=0;j<int(cost[i].size());j++)
        if(!(mask&(1<<j)))best=std::min(best,cost[i][j]+brute(cost,i+1,mask|(1<<j)));
    return best;
}

int main(){
    std::mt19937 rng(44);
    for(int trial=0;trial<1000;trial++){
        int n=1+rng()%5,m=rng()%6;
        vector<vector<double>> cost(n,vector<double>(m));
        for(auto &row:cost)for(auto &c:row)c=(rng()%200)*.01;
        auto a=assign(cost,1.);
        int used=0;double total=0;
        for(int i=0;i<n;i++){
            if(a[i]<0){total+=1;continue;}
            assert(a[i]<m && !(used&(1<<a[i])));
            used|=1<<a[i];total+=cost[i][a[i]];
        }
        assert(std::abs(total-brute(cost,0,0))<1e-8);
    }
    vector<Return> pts;
    for(double x:{0.,.3,.7,2.,2.1,5.})pts.push_back({{x,1},{x,1}});
    assert(clusters(pts).size()==2);
    assert(remove_faces({{{.5,1},{}},{{.5,1.5},{}},{{.5,2},{}}}).empty());
    Tracker tracker;
    tracker.update({{2,4},{8,1}},0);
    tracker.update({{8.1,1},{2,4.1}},.25);
    assert(tracker.active.size()==2&&tracker.active[0].motion.pos.y>4);
    tracker.update({},.75);
    tracker.update({{2,4.3}},1.);
    assert(tracker.active[0].id==1&&tracker.active[0].motion.seen==1.);
    tracker.update({{2,4.3}},3.);
    assert(tracker.active.size()==1&&tracker.active[0].id==3);
    Perception engine;
    Ranges r;r.fill(-1);
    r[0]=r[1]=2;
    Pose p;
    assert(engine.process(r,p,0).size()==1);
    assert(engine.mapper.dynamic[7][3]>0);
    r.fill(-1);r[7]=NAN;
    assert(engine.process(r,p,.25).size()==1);
    assert(engine.process(r,p,2.).empty());
    assert(engine.mapper.dynamic[7][3]==0);
    bool rejected=false;
    try{engine.process(r,p,2.);}catch(const std::invalid_argument&){rejected=true;}
    assert(rejected);
    Mapper mapper;
    r.fill(-1);r[0]=2.5;
    for(int i=0;i<6;i++)mapper.integrate(r,p);
    assert(mapper.map.blocked[7][4]&&mapper.map.route[3].y!=7);
    r[0]=7;
    for(int i=0;i<6;i++)mapper.integrate(r,p);
    assert(!mapper.map.blocked[7][4]&&mapper.map.route[3].y==7);
    std::cout<<"1,000 optimal assignment checks and perception regression checks passed.\n";
}
