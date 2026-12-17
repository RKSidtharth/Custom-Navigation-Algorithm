#include "../../algorithms/physics/selector.hpp"
#include "measure.hpp"
#include <iostream>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <string>
#include <stdexcept>
using namespace rover;
using namespace std;

struct Case: Scene {int layout;bool stress;};
string trial(const Map&truth,const Case&sc,int method,ostream* log,ostream* sensor){
    Perception raw;
    Audit audit;
    const Map& m=method==2?raw.mapper.map:truth;
    mt19937 rng(sc.seed);
    uniform_real_distribution<double> slip(.005,.065);
    Terrain floor{sc.seed%2?.105:.23,slip(rng),slip(rng)};
    Pose s,est;
    const bool stress=sc.stress;

    int fault=16+(sc.seed%7)*4;
    Fusion fusion;
    array<Pose,3> capture;
    mt19937 gyro(sc.seed+100000);
    normal_distribution<double> jitter(0.,.0008);
    int last_scan=-10,usable=0;
    vector<Track> tracks;
    if(method==0)tracks.resize(sc.objects.size());
    array<Frame,3> history;
    int dwell=0,ticks=0;
    double travel=0;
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
        capture[i%3]=est;
        history[i%3]=scan(truth,sc,s,est,t,rng);
        int stamp=i-sc.lag;
        if(stamp>=0 && !(stress && stamp>=fault+3 && stamp<fault+7)){
            auto &obs=history[(i-sc.lag)%3];
            if(sensor){
                const auto& snapshot=capture[stamp%3];
                *sensor<<setprecision(17)<<stamp*dt<<','<<snapshot.p.x<<','<<snapshot.p.y<<','<<snapshot.yaw;
                for(double z:obs.ranges)*sensor<<','<<z;
                *sensor<<'\n';
            }
            last_scan=stamp;
            usable=count_if(obs.ranges.begin(),obs.ranges.end(),[](double z){return z>0;});
            if(i-fusion.last_fix>2){
                Frame sanitized{}; sanitized.ranges=obs.ranges;
                Point correction=registration(m,sanitized,capture[stamp%3]);
                est.p=est.p+correction*.4;
            }
            if(method==0){
                for(size_t j=0;j<tracks.size();j++)if(obs.count[j])
                    tracks[j].observe(obs.sum[j]*(1./obs.count[j]),stamp*dt);
            }else{
                tracks=raw.process(obs.ranges,capture[stamp%3],stamp*dt,method==1?&m:nullptr);
                audit.measure(sc,obs,raw.tracker,stamp);
            }
        }
        bool brake=false;
        est.l=s.l;est.r=s.r;
        int action=t<36?2:0;
        constexpr double pads[]={0.,.13,.25};
        Command u=Controller{m,tracks,t,true,pads[action]}.decide(est,2,brake);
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
        }
        if(log){
            *log<<t<<','<<s.p.x<<','<<s.p.y<<','<<s.yaw<<','<<est.p.x<<','<<est.p.y<<','<<last_scan;
            for(auto &row:raw.mapper.evidence)for(int v:row)*log<<','<<v;
            for(auto &row:raw.mapper.dynamic)for(double v:row)*log<<','<<v;
            for(auto &o:raw.tracker.active){
                auto p=o.motion.at(t);
                *log<<','<<o.id<<','<<p.x<<','<<p.y<<','<<o.motion.seen;
            }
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
            if(truth.wall(s.p)<=.38)status="shelf";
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
    int mapped=0,valid=0,shelves=0,observed=0;
    for(int y=1;y<14;y++)for(int x=1;x<22;x++){
        shelves+=truth.blocked[y][x];
        observed+=raw.mapper.observed[y][x];
        if(raw.mapper.map.blocked[y][x]){mapped++;valid+=truth.blocked[y][x];}
    }
    const char* names[]={"labeled","raw_map","raw_unknown"};
    ostringstream out;
    out<<sc.seed<<','<<sc.layout<<','<<stress<<','<<sc.lag<<','<<names[method]<<','<<status
       <<','<<ticks*dt<<','<<travel<<','<<audit.frames<<','<<audit.visible<<','<<audit.detections
       <<','<<audit.correct<<','<<audit.sum_error<<','<<audit.switches<<','<<audit.returns<<','<<audit.same
       <<','<<observed<<','<<mapped<<','<<valid<<','<<shelves<<','<<audit.hidden<<','<<audit.reacquired<<'\n';
    return out.str();
}

int main(int argc,char**argv){
    if(argc<4)return 2;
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
    cout<<"seed,layout,fault,lag,method,status,seconds,meters,frames,visible,detections,correct,error_sum,switches,returns,same,observed,mapped,valid,shelves,hidden,reacquired\n";
    vector<string> results(scenes.size()*3);
    #pragma omp parallel for schedule(dynamic,4) num_threads(7)
    for(int j=0;j<int(results.size());j++){
        auto &c=scenes[j/3];
        ofstream log,sensor;
        if(argc>4&&j%3==2){
            auto prefix=string(argv[4])+to_string(c.seed);
            log.open(prefix+"_state.csv");
            sensor.open(prefix+"_ranges.csv");
        }
        results[j]=trial(maps[c.layout],c,j%3,log.is_open()?&log:nullptr,sensor.is_open()?&sensor:nullptr);
    }
    for(auto &line:results)cout<<line;
}
