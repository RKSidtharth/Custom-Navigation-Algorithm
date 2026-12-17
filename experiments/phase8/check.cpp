#include "../../algorithms/physics/selector.hpp"
#include <cassert>
using namespace rover;

int main(){
    Map m;
    for(int r=0;r<15;r++)for(int c=0;c<23;c++)
        m.blocked[r][c]=r==0||r==14||c==0||c==22;
    for(int i=1;i<22;i++)m.route.push_back({double(i),7.});
    Pose p;
    p.p={10.,7.};
    vector<Track> tracks;
    Guard g{m,tracks,1.,0.,72};
    for(int a=0;a<actions;a++){
        bool limited=false,emergency=false;
        g.age=1;
        Command u=execute(g,p,{1.1,.25},a,limited,emergency);
        assert(limited&&emergency&&u.v==0&&u.w==0);
        g.age=0;
        u=execute(g,p,{1.1,0},a,limited,emergency);
        assert(u.v==(a==0?1.1:(a==1?.8:.52)));
        for(int lag=0;lag<3;lag++){
            int state=context(m,p,tracks,1,.5,lag);
            assert(state>=0&&state<states && state/48==lag);
        }
    }
    bool limited=false,emergency=false;
    try{execute(g,p,{},3,limited,emergency);return 1;}
    catch(const std::invalid_argument&){}
}
