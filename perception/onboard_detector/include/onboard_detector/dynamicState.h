#pragma once
#include <cmath>
#include <stdexcept>
namespace onboardDetector {
struct DynamicStateConfig {
    double semantic_grace=.5, stationary_confirm=.6, motion_hold=.6;
    void validate() const {
        if(!std::isfinite(semantic_grace)||semantic_grace<0||semantic_grace>2 ||
           !std::isfinite(stationary_confirm)||stationary_confirm<=0||stationary_confirm>3 ||
           !std::isfinite(motion_hold)||motion_hold<=0||motion_hold>2)
            throw std::invalid_argument("invalid timed dynamic state configuration");
    }
};
// State belongs to one stable tracker ID. Only real observations may call update.
struct DynamicState {
    bool active=false, semantic_grace=false;
    double last_time=-1, last_semantic=-1, last_motion=-1, still_since=-1;
    bool recentSemantic(double time,const DynamicStateConfig& c) const {
        return active && last_semantic>=0 && time>=last_semantic && time-last_semantic<=c.semantic_grace;
    }
    bool update(double time,bool semantic_required,bool semantic_ok,bool moving,
                bool stationary,bool startup_confirmed,const DynamicStateConfig& c) {
        if(!std::isfinite(time)||time<0)return active;
        if(last_time>=0 && (time<last_time || time-last_time>1.0)) *this=DynamicState{};
        if(time==last_time)return active;
        last_time=time;semantic_grace=false;
        if(semantic_ok)last_semantic=time;
        if(!active) {
            // Width/velocity fluctuations alone must not start a new dynamic ID.
            if(startup_confirmed && moving && (!semantic_required||semantic_ok)) {
                active=true;last_motion=time;still_since=-1;
            }
            return active;
        }
        const bool semantic_allowed=!semantic_required||semantic_ok||recentSemantic(time,c);
        if(moving && semantic_allowed)last_motion=time;
        if(stationary && !moving) {if(still_since<0)still_since=time;}
        else still_since=-1;
        if(still_since>=0 && time-still_since>=c.stationary_confirm)active=false;
        else {
            const bool waiting_for_stop=still_since>=0 && time-still_since<c.stationary_confirm;
            active=semantic_allowed && (waiting_for_stop || (last_motion>=0 && time-last_motion<=c.motion_hold));
        }
        semantic_grace=active&&semantic_required&&!semantic_ok;
        return active;
    }
};
}
