#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace haven_planner {
struct TerminalStopDecision { double speed_cap; bool braking=false,reached=false,reacquire=false; };
// Per TASK, not per local trajectory. Only a newly accepted task resets HOLD.
class TerminalStop {
 public:
  double deceleration=.20, lag=1.0, capture_radius=.08, reached_radius=.18;
  double velocity_tolerance=.03,yaw_tolerance=.05,settle_duration=.5;
  void validate() const {
    for(double x:{deceleration,lag,capture_radius,reached_radius,velocity_tolerance,yaw_tolerance,settle_duration})
      if(!std::isfinite(x)||x<=0) throw std::invalid_argument("invalid terminal stop parameter");
    if(capture_radius>=reached_radius)throw std::invalid_argument("terminal capture must be inside reached radius");
  }
  void reset(){braking_=reached_=false;quiet_since_=-1.;last_time_=-1.;reference_motion_=0.;reacquire_since_=-1.;}
  void correctReference(double distance,double change) {
    // Re-localization before completion is a target correction, not a new task.
    // Single-frame odometry noise cannot release braking; persistent quiet
    // pose corrections are handled separately by step(). Completed HOLD stays latched.
    if(!reached_ && braking_ && std::isfinite(change) && change>0.)reference_motion_+=change;
    if(!reached_ && braking_ && reference_motion_>.025 && distance>reached_radius+.02) {
      braking_=false;quiet_since_=-1.;reference_motion_=0.;
    }
  }
  TerminalStopDecision step(double now,double distance,double measured_v,double measured_w,bool auxiliary_settled=true) {
    if(!std::isfinite(now)||!std::isfinite(distance)||!std::isfinite(measured_v)||!std::isfinite(measured_w))
      return {0.,true,false};
    if(now<last_time_)quiet_since_=reacquire_since_=-1.;
    last_time_=now;
    const double budget=std::max(0.,distance-capture_radius);
    const double a_lag=deceleration*lag;
    const double nominal=std::max(0.,std::sqrt(a_lag*a_lag+2*deceleration*budget)-a_lag);
    // Counter physical overspeed instead of treating the retained command as measured velocity.
    const double cap=std::max(0.,nominal-.8*std::max(0.,measured_v-nominal));
    // Capture the position goal SET when a conservative stopping envelope fits
    // inside its existing acceptance radius. This avoids chasing a noisy
    // point bearing (or turning around after a tiny overshoot) at low speed.
    // Triangle inequality makes this independent of heading/scene/leg height.
    const double speed=std::abs(measured_v);
    const double stop_travel=speed*lag+speed*speed/(2*deceleration);
    const bool safe_goal_capture=distance+stop_travel<=reached_radius;
    // Finite low-speed capture prevents asymptotic creeping at the zero-cap boundary.
    // This 15 mm entry band stays well inside the independently checked reached radius.
    if(!braking_ && (safe_goal_capture || distance<=capture_radius || (distance<=capture_radius+.015 && std::abs(measured_v)<velocity_tolerance))) {
      braking_=true;reference_motion_=0.;
    }
    bool reacquire=false;
    if(braking_ && !reached_) {
      // Before completion, a persistent position correction can invalidate
      // capture even without a map-goal transform update. Wait for low measured
      // motion and a full settling window outside the existing hysteresis band;
      // a single pose jump or a moving body cannot restart motion. Completed
      // HOLD is deliberately excluded and remains latched until a new task.
      const bool outside=distance>reached_radius+.02 && speed<velocity_tolerance &&
                         std::abs(measured_w)<yaw_tolerance;
      if(!outside)reacquire_since_=-1.;
      else if(reacquire_since_<0.)reacquire_since_=now;
      if(reacquire_since_>=0. && now-reacquire_since_>=settle_duration) {
        braking_=false;quiet_since_=-1.;reference_motion_=0.;reacquire_since_=-1.;reacquire=true;
      }
    }
    if(braking_ && !reached_) {
      const bool quiet=auxiliary_settled && distance<=reached_radius && std::abs(measured_v)<velocity_tolerance && std::abs(measured_w)<yaw_tolerance;
      if(!quiet)quiet_since_=-1.;else if(quiet_since_<0.)quiet_since_=now;
      if(quiet_since_>=0. && now-quiet_since_>=settle_duration)reached_=true;
    }
    return {braking_?0.:cap,braking_,reached_,reacquire};
  }
 private:
  bool braking_=false,reached_=false;
  double quiet_since_=-1.,last_time_=-1.,reference_motion_=0.,reacquire_since_=-1.;
};
}
