#include "../../algorithms/physics/delay_guard.hpp"
#include <iostream>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <string>
#include <stdexcept>
using namespace rover;
using namespace std;

string trial(const Map&m,const Scene&sc,int method,ostream* log,bool scheduled){
    mt19937 rng(sc.seed);
    uniform_real_distribution<double> slip(.005,.065);
    Terrain floor{sc.seed%2?.105:.23,slip(rng),slip(rng)};
    Pose s,est;
    const bool stress=sc.seed>=70000;
    int fault=16+(sc.seed%7)*4;
    Fusion fusion;
    array<Pose,3> capture;
    mt19937 gyro(sc.seed+100000);
    normal_distribution<double> jitter(0.,.0008);
    int limited=0,fallback=0,last_scan=-10,usable=0;
    vector<Track> tracks(sc.objects.size());
    array<Frame,3> history;
    int brakes=0,dwell=0,ticks=0;
    double travel=0,error=0,max_speed=0;
    string status="timeout";
    normal_distribution<double> fix(0,.009);
    for(int i=0;i<240;i++){
        double t=i*dt;
        if(i%2==0){
            Point z=s.p+Point{fix(rng),fix(rng)};
            double heading=s.yaw+fix(rng)*.55;
            if(stress&&i==fault)z.y+=.58;
            if(!stress||i<=fault||i>fault+10){
                if(method)fusion.fix(est,z,heading,i);
                else{est.p=z;est.yaw=heading;}
            }
        }
        error=max(error,(s.p-est.p).norm());
        capture[i%3]=est;
        history[i%3]=scan(m,sc,s,est,t,rng);
        int stamp=i-sc.lag;
        if(stamp>=0 && !(stress && stamp>=fault+3 && stamp<fault+7)){
            auto &obs=history[(i-sc.lag)%3];
            last_scan=stamp;
            usable=count_if(obs.ranges.begin(),obs.ranges.end(),[](double z){return z>0;});
            if(method && i-fusion.last_fix>2){
                Point correction=registration(m,obs,capture[stamp%3]);
                est.p=est.p+correction*.4;
            }
            for(size_t j=0;j<tracks.size();j++)if(obs.count[j])
                tracks[j].observe(obs.sum[j]*(1./obs.count[j]),t-sc.lag*dt);
        }
        bool brake=false;
        est.l=s.l;est.r=s.r;
        Command u=Controller{m,tracks,t,true}.decide(est,2,brake);
        if(!brake && (est.p-Point{21,7}).norm()<.85){
            double dx=21-est.p.x,dy=7-est.p.y;
            double a=remainder(atan2(dy,dx)-est.yaw,2*pi);
            u={.4*max(0.,cos(a)),clamp(2*a,-1.4,1.4)};
            if(hypot(dx,dy)<.28)u={};
        }
        if((est.p-Point{21,7}).norm()<.28)u={};
        bool slow=false,emergency=false;
        if(method==2 && (!scheduled || sc.lag==2)){
            Guard guard{m,tracks,t,(i-last_scan)*dt,usable};
            u=guard.filter(est,u,slow,emergency);
            limited+=slow;fallback+=emergency;
        }
        brakes+=brake;
        if(log){
            *log<<t<<','<<s.p.x<<','<<s.p.y<<','<<s.yaw<<','<<est.p.x<<','<<est.p.y<<','<<s.l<<','<<s.r<<','<<u.v<<','<<u.w<<','<<slow<<','<<emergency<<','<<last_scan;
            for(double range:history[i%3].ranges)*log<<','<<range;
            *log<<'\n';
        }
        ticks++;
        for(int j=0;j<5;j++){
            auto prev=s.p;
            double yaw=est.yaw,actual=s.yaw;
            auto prior=est.p;
            step(s,u,.05,floor,&est);
            if(method)fusion.propagate(est,prior,yaw,s.yaw-actual+jitter(gyro));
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
    const char* names[]={"phase6","fusion","guarded"};
    ostringstream out;
    out<<sc.seed<<','<<sc.seed%3<<','<<(method==2 && scheduled?"scheduled":names[method])<<','<<sc.lag<<','<<floor.friction<<','<<status<<','<<ticks*dt<<','<<travel<<','<<error<<','<<max_speed<<','<<brakes<<','<<limited<<','<<fallback<<','<<fusion.rejected<<','<<fusion.recovered;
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
    cout<<"seed,layout,method,lag,friction,status,seconds,meters,max_drift,max_wheel,brakes,limited,fallback,rejected,recovered\n";
    const bool scheduled=argc>4 && string(argv[4])=="--scheduled";
    const bool logging=argc>4 && !scheduled;
    vector<string> results(scenes.size()*3);
    #pragma omp parallel for schedule(dynamic,4) num_threads(7)
    for(int j=0;j<int(results.size());j++){
        auto &sc=scenes[j/3];
        ofstream log;
        if(logging)log.open(string(argv[4])+to_string(sc.seed)+"_"+to_string(j%3)+".csv");
        results[j]=trial(maps[sc.seed%3],sc,j%3,logging?&log:nullptr,scheduled);
    }
    for(auto &line:results)cout<<line<<'\n';
}
