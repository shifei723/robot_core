// Replay recorded (stamp, goal_distance, measured_v, measured_w) through the
// production state machine. This is a state-transition counterfactual only:
// recorded robot motion is unchanged and is NOT a closed-loop success claim.
#include <plan_manage/terminal_stop.hpp>
#include <iostream>
#include <iomanip>
int main() {
  haven_planner::TerminalStop stop;stop.validate();
  bool previous=false;double t,d,v,w;
  std::cout<<"stamp,distance,braking,reached,released\n";
  while(std::cin>>t>>d>>v>>w) {
    const auto result=stop.step(t,d,v,w);
    std::cout<<std::setprecision(12)<<t<<","<<d<<","<<result.braking<<","<<result.reached<<","<<(previous&&!result.braking)<<"\n";
    previous=result.braking;
  }
}
