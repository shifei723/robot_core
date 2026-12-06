#ifndef ONBOARD_DETECTOR_TRACK_ID_POOL_H
#define ONBOARD_DETECTOR_TRACK_ID_POOL_H
#include <cstdint>
#include <cstddef>
#include <limits>
#include <set>
#include <vector>
namespace onboardDetector {
struct TrackIdentity { int slot=-1;uint64_t generation=0; };
class TrackIdPool {
 struct Slot { bool used=false;uint64_t generation=0;double released=-std::numeric_limits<double>::infinity(); };
 std::vector<Slot> slots_;double delay_;
 public:
 explicit TrackIdPool(std::size_t capacity=256,double reuse_delay=2.):slots_(capacity),delay_(reuse_delay){}
 void synchronize(const std::set<int>& alive,double now) {
  for(std::size_t i=0;i<slots_.size();++i)if(slots_[i].used&&!alive.count(int(i))){slots_[i].used=false;slots_[i].released=now;}
 }
 TrackIdentity allocate(double now) {
  for(std::size_t i=0;i<slots_.size();++i)if(!slots_[i].used&&now-slots_[i].released>=delay_){slots_[i].used=true;return {int(i),++slots_[i].generation};}
  return {};
 }
};
}
#endif
