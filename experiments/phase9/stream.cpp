// Standalone replay: no scene, destination, prior shelf map or obstacle IDs.
#include "../../algorithms/physics/perception.hpp"
#include <iostream>
#include <iomanip>
#include <sstream>
#include <string>

int main(){
    using namespace rover;
    Perception perception;
    std::string line;
    int number=0;
    std::cout<<"time,id,x,y,vx,vy,last_observed\n"<<std::setprecision(17);
    while(std::getline(std::cin,line)){
        number++;
        std::replace(line.begin(),line.end(),',',' ');
        std::istringstream in(line);
        Pose pose;
        double t;
        Ranges scan{};
        if(!(in>>t>>pose.p.x>>pose.p.y>>pose.yaw) || pose.p.x<0 || pose.p.x>22 ||
                pose.p.y<0 || pose.p.y>14 || t<0 || t<=perception.last){
            std::cerr<<"Invalid pose or timestamp on row "<<number<<'\n';return 2;
        }
        for(double& d:scan)if(!(in>>d) || (d!=-1 && (d<=0||d>7))){
            std::cerr<<"Invalid range on row "<<number<<'\n';return 3;
        }
        std::string extra;
        if(in>>extra){std::cerr<<"Unexpected column on row "<<number<<'\n';return 4;}
        perception.process(scan,pose,t);
        for(auto&o:perception.tracker.active){
            auto p=o.motion.at(t);
            std::cout<<t<<','<<o.id<<','<<p.x<<','<<p.y<<','<<o.motion.velocity.x<<','
                     <<o.motion.velocity.y<<','<<o.motion.seen<<'\n';
        }
    }
    return number?0:1;
}
