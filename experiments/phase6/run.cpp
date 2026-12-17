#include "../../algorithms/physics/mpc.hpp"
#include <iostream>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <string>
#include <stdexcept>
using namespace rover;
using namespace std;

string trial(const Map&m,const Scene&sc,int method,ostream* log){
    mt19937 rng(sc.seed);
    uniform_real_distribution<double> slip(.005,.065);
    Terrain floor{sc.seed%2?.105:.23,slip(rng),slip(rng)};
    Pose s,est;
    vector<Track> tracks(sc.objects.size());
    array<Frame,3> history;
    int brakes=0,dwell=0,ticks=0;
    double travel=0,error=0,max_speed=0;
    string status="timeout";
    normal_distribution<double> fix(0,.009);
    for(int i=0;i<240;i++){
        double t=i*dt;
        if(i%2==0){
            est.p=s.p+Point{fix(rng),fix(rng)};
            est.yaw=s.yaw+fix(rng)*.55;
        }
        error=max(error,(s.p-est.p).norm());
        history[i%3]=scan(m,sc,s,est,t,rng);
        if(i>=sc.lag){
            auto &obs=history[(i-sc.lag)%3];
            for(size_t j=0;j<tracks.size();j++)if(obs.count[j])
                tracks[j].observe(obs.sum[j]*(1./obs.count[j]),t-sc.lag*dt);
        }
        bool brake=false;
        est.l=s.l;est.r=s.r;
        Command u=Controller{m,tracks,t,method==2}.decide(est,method,brake);
        if(!brake && (est.p-Point{21,7}).norm()<.85){
            double dx=21-est.p.x,dy=7-est.p.y;
            double a=remainder(atan2(dy,dx)-est.yaw,2*pi);
            u={.4*max(0.,cos(a)),clamp(2*a,-1.4,1.4)};
            if(hypot(dx,dy)<.28)u={};
        }
        if((est.p-Point{21,7}).norm()<.28)u={};
        brakes+=brake;
        if(log){
            *log<<t<<','<<s.p.x<<','<<s.p.y<<','<<s.yaw<<','<<est.p.x<<','<<est.p.y<<','<<s.l<<','<<s.r<<','<<u.v<<','<<u.w<<','<<brake;
            for(double range:history[i%3].ranges)*log<<','<<range;
            *log<<'\n';
        }
        ticks++;
        for(int j=0;j<5;j++){
            auto prev=s.p;
            step(s,u,.05,floor,&est);
            travel+=(s.p-prev).norm();
            max_speed=max({max_speed,abs(s.l),abs(s.r)});
            if(m.wall(s.p)<=.38)status="shelf";
            for(auto &o:sc.objects){
                double a=t+j*.05;
                if(swept(prev-o.at(a),s.p-o.at(a+.05))<=.73)
                    status=(s.p-prev).norm()<.0005?"stopped_hit":"moving_hit";
            }
            if(status!="timeout")break;
        }
        if(status!="timeout")break;
        dwell=((s.p-Point{21,7}).norm()<.35&&max(abs(s.l),abs(s.r))<.03)?dwell+1:0;
        if(dwell>=12){status="arrival";break;}
    }
    const char* names[]={"pursuit","static_mpc","forecast_mpc"};
    ostringstream out;
    out<<sc.seed<<','<<sc.seed%3<<','<<names[method]<<','<<sc.lag<<','<<floor.friction<<','<<status<<','<<ticks*dt<<','<<travel<<','<<error<<','<<max_speed<<','<<brakes;
    return out.str();
}

int main(int argc,char**argv){
    if(argc<4)return 2;
    ifstream in(argv[1]);
    Map maps[3];
    for(auto &m:maps){
        for(auto &row:m.blocked)for(auto &cell:row)in>>cell;
        int n=0;in>>n;
        if(n!=21)throw runtime_error("expected monotone warehouse route");
        for(int i=0;i<n;i++){Point p;in>>p.x>>p.y;if(p.x!=i+1)throw runtime_error("bad route");m.route.push_back(p);}
    }
    vector<Scene> scenes;
    Scene s;
    int n;
    while(in>>s.seed>>s.lag>>s.noise>>n){
        if(n<1||n>4||s.lag<0||s.lag>2)return 3;
        s.objects.resize(n);
        for(auto &o:s.objects){in>>o.x;for(auto &v:o.y)in>>v;}
        if(!in)return 4;
        if(s.seed>=stoi(argv[2])&&s.seed<stoi(argv[3]))scenes.push_back(s);
    }
    cout<<"seed,layout,method,lag,friction,status,seconds,meters,max_drift,max_wheel,brakes\n";
    vector<string> results(scenes.size()*3);
    #pragma omp parallel for schedule(dynamic,4) num_threads(7)
    for(int j=0;j<int(results.size());j++){
        auto &sc=scenes[j/3];
        ofstream log;
        if(argc>4)log.open(string(argv[4])+to_string(sc.seed)+"_"+to_string(j%3)+".csv");
        results[j]=trial(maps[sc.seed%3],sc,j%3,argc>4?&log:nullptr);
    }
    for(auto &line:results)cout<<line<<'\n';
}
