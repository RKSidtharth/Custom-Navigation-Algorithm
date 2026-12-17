#pragma once
#include "../../algorithms/physics/perception.hpp"
namespace rover {
// Hidden simulation labels are only available in this scorer.
struct Audit {
    int hidden=0,reacquired=0;
    array<bool,4> missing{};
    int frames=0,visible=0,detections=0,correct=0,switches=0,returns=0,same=0;
    array<int,4> last_id{},last_tick{};
    double sum_error=0;
    void measure(const Scene& scene,const Frame& f,const Tracker& tracker,int tick){
        double time=tick*dt;
        frames++;
        for(size_t i=0;i<scene.objects.size();i++)if(!f.count[i])missing[i]=true;
        vector<int> ids;
        vector<const Target*> fresh;
        for(size_t j=0;j<scene.objects.size();j++)if(f.count[j]>=2)ids.push_back(j);
        for(auto &o:tracker.active)if(o.motion.seen==time)fresh.push_back(&o);
        detections+=fresh.size();visible+=ids.size();
        vector<vector<double>> cost;
        for(int i:ids){
            cost.emplace_back();
            for(auto obj:fresh)
                cost.back().push_back((scene.objects[i].at(time)-obj->motion.pos).norm());
        }
        auto match=assign(cost,.55);
        for(size_t k=0;k<ids.size();k++)if(match[k]>=0){
            int j=ids[k],id=fresh[match[k]]->id;
            correct++;sum_error+=cost[k][match[k]];
            if(last_id[j] && tick-last_tick[j]<=6){
                switches+=id!=last_id[j];
                if(tick-last_tick[j]>1){
                    returns++;same+=last_id[j]==id;
                    if(missing[j]){hidden++;reacquired+=last_id[j]==id;}
                }
            }
            missing[j]=false;last_id[j]=id;last_tick[j]=tick;
        }
    }
};
}
