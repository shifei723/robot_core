// Offline evaluator uses exactly the production snapshot acceptance/FRS code.
#include "plan_manage/intent_frs.hpp"
#include <iostream>
#include <iomanip>
int main(){
    haven_planner::SnapshotTracks bank;
    size_t index,count;double time,query;uint64_t epoch;int healthy;
    std::cout<<"index,time,query_time,accepted,id,coasting,horizon,cx,cy,hx,hy,radius,ax,ay,ahx,ahy,learning\n"<<std::setprecision(16);
    while(std::cin>>index>>time>>epoch>>healthy>>count>>query){
        std::vector<haven_planner::ObstacleSample> samples;
        for(size_t k=0;k<count;++k){haven_planner::ObstacleSample s;int state,observed;
            std::cin>>s.id>>state>>observed>>s.last_observed>>s.position.x()>>s.position.y()>>s.velocity.x()>>s.velocity.y()>>s.radius;
            s.observed=observed;s.unknown=state==3;
            for(int r=0;r<4;++r)for(int c=0;c<4;++c)std::cin>>s.covariance(r,c);
            samples.push_back(s);
        }
        if(!std::cin)return 2;
        const bool ok=bank.accept(time,epoch,healthy,samples,query,.48,.2);
        if(!ok){std::cout<<index<<","<<time<<","<<query<<",0,,0,0,0,0,0,0,0,0,0,0,0,0\n";continue;}
        for(const auto& [id,t]:bank.bank.tracks)for(double horizon:{0.,.5,1.,1.5}){
            const auto box=t.predict(std::max(0.,query-time)+horizon,"frs");
            std::cout<<index<<","<<time<<","<<query<<",1,"<<id<<","<<t.coasting<<","<<horizon<<","<<box.center.x()<<","<<box.center.y()<<","<<box.half.x()<<","<<box.half.y()<<","<<t.collision_radius<<","<<t.center.x()<<","<<t.center.y()<<","<<t.half.x()<<","<<t.half.y()<<","<<t.acceleration_learning_ready<<"\n";
        }
    }
}
