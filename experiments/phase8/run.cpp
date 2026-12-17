#include "../../algorithms/physics/selector.hpp"
#include <iostream>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <string>
#include <stdexcept>
using namespace rover;
using namespace std;

struct Case: Scene {int layout;bool stress;};
string trial(const Map&m,const Case&sc,int method,ostream* log,const Table& policy){
    mt19937 rng(sc.seed);
    uniform_real_distribution<double> slip(.005,.065);
    Terrain floor{sc.seed%2?.105:.23,slip(rng),slip(rng)};
    Pose s,est;
    const bool stress=sc.stress;
    mt19937 explore(sc.seed+200000);
    int action=0,state=0,counts[3]={},changes=0;
    double x0=0;
    ostringstream transitions;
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
                fusion.fix(est,z,heading,i);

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
            if(i-fusion.last_fix>2){
                Point correction=registration(m,obs,capture[stamp%3]);
                est.p=est.p+correction*.4;
            }
            for(size_t j=0;j<tracks.size();j++)if(obs.count[j])
                tracks[j].observe(obs.sum[j]*(1./obs.count[j]),t-sc.lag*dt);
        }
        bool brake=false;
        est.l=s.l;est.r=s.r;
        if(i%period==0){
            int next=context(m,est,tracks,t,(i-last_scan)*dt,sc.lag);
            if(i && method==-1)
                transitions<<sc.seed<<','<<state<<','<<action<<','<<est.p.x-x0<<','<<next<<",step\n";
            state=next;x0=est.p.x;
            int prev=action;
            action=method<0?uniform_int_distribution<int>(0,2)(explore):
                (method==4?policy[state]:(method==3?0:method));
            if(method==5)action=t<36?2:policy[state];
            if(method==6)action=t<36?2:0;
            if(i && prev!=action)changes++;
            counts[action]++;
        }
        constexpr double pads[]={0.,.13,.25};
        Command u=Controller{m,tracks,t,true,pads[action]}.decide(est,method==3?0:2,brake);
        if(!brake && (est.p-Point{21,7}).norm()<.85){
            double dx=21-est.p.x,dy=7-est.p.y;
            double a=remainder(atan2(dy,dx)-est.yaw,2*pi);
            u={.4*max(0.,cos(a)),clamp(2*a,-1.4,1.4)};
            if(hypot(dx,dy)<.28)u={};
        }
        if((est.p-Point{21,7}).norm()<.28)u={};
        bool slow=false,emergency=false;
        {
            Guard guard{m,tracks,t,(i-last_scan)*dt,usable};
            u=execute(guard,est,u,action,slow,emergency);
            limited+=slow;fallback+=emergency;
        }
        brakes+=brake;
        if(log){
            *log<<t<<','<<s.p.x<<','<<s.p.y<<','<<s.yaw<<','<<est.p.x<<','<<est.p.y<<','<<s.l<<','<<s.r<<','<<u.v<<','<<u.w<<','<<slow<<','<<emergency<<','<<last_scan<<','<<state<<','<<action;
            for(double range:history[i%3].ranges)*log<<','<<range;
            *log<<'\n';
        }
        ticks++;
        for(int j=0;j<5;j++){
            auto prev=s.p;
            double yaw=est.yaw,actual=s.yaw;
            auto prior=est.p;
            step(s,u,.05,floor,&est);
            fusion.propagate(est,prior,yaw,s.yaw-actual+jitter(gyro));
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
    if(method<0){
        transitions<<sc.seed<<','<<state<<','<<action<<','<<est.p.x-x0<<",-1,"<<status<<'\n';
        return transitions.str();
    }
    const char* names[]={"standard","moderate","cautious","pursuit","learned","late_q","late_fixed"};
    ostringstream out;
    out<<sc.seed<<','<<sc.layout<<','<<stress<<','<<sc.lag<<','<<names[method]<<','<<status
       <<','<<ticks*dt<<','<<travel<<','<<limited<<','<<fallback<<','<<counts[0]<<','<<counts[1]
       <<','<<counts[2]<<','<<changes<<'\n';
    return out.str();
}

int main(int argc,char**argv){
    if(argc<5)return 2;
    bool training=string(argv[4])=="train";
    Table policy{};
    if(!training){
        ifstream in(argv[4]);
        for(int &a:policy)if(!(in>>a)||a<0||a>=actions)return 3;
    }
    ifstream in(argv[1]);
    Map maps[16];
    for(auto &m:maps){
        for(auto &row:m.blocked)for(auto &cell:row)in>>cell;
        int n=0;in>>n;
        if(n!=21)throw runtime_error("expected monotone route");
        for(int i=0;i<n;i++){Point p;in>>p.x>>p.y;if(p.x!=i+1)throw runtime_error("bad route");m.route.push_back(p);}
    }
    vector<Case> scenes;
    Case sc;
    int n;
    while(in>>sc.seed>>sc.layout>>sc.stress>>sc.lag>>sc.noise>>n){
        if(n<1||n>4||sc.layout<0||sc.layout>=16||sc.lag<0||sc.lag>2)return 4;
        sc.objects.resize(n);
        for(auto &o:sc.objects){in>>o.x;for(auto &v:o.y)in>>v;}
        if(!in)return 5;
        if(sc.seed>=stoi(argv[2])&&sc.seed<stoi(argv[3]))scenes.push_back(sc);
    }
    if(scenes.empty())return 6;
    const bool late=argc>5 && string(argv[5])=="--late";
    if(training&&late)return 7;
    const bool logging=argc>5&&!late;
    int methods=training?1:(late?2:5);
    cout<<(training?"seed,state,action,progress,next,status\n":
          "seed,layout,fault,lag,method,status,seconds,meters,limited,fallback,standard,moderate,cautious,switches\n");
    vector<string> results(scenes.size()*methods);
    #pragma omp parallel for schedule(dynamic,4) num_threads(7)
    for(int j=0;j<int(results.size());j++){
        auto &c=scenes[j/methods];
        ofstream log;
        if(logging)log.open(string(argv[5])+to_string(c.seed)+"_"+to_string(j%methods)+".csv");
        results[j]=trial(maps[c.layout],c,training?-1:(late?5:0)+j%methods,logging?&log:nullptr,policy);
    }
    for(auto &line:results)cout<<line;
}
