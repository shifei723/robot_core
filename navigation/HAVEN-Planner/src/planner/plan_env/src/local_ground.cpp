#include <plan_env/local_ground.hpp>
#include <Eigen/Geometry>
#include <Eigen/Eigenvalues>
#include <random>
#include <unordered_map>

namespace haven_planner::ground {
Result classify(const std::vector<Eigen::Vector3d>& input,size_t count,
                       const Eigen::Vector3d& sensor,double expected_z,double max_ray,const Config& c) {
  Result out;count=std::min(count,input.size());out.ground.assign(count,0);
  if(!c.valid()||!sensor.allFinite()||!std::isfinite(expected_z)||!std::isfinite(max_ray)||max_ray<=0) {
    out.reason="invalid_input";return out;
  }
  // Bounded lower-envelope sample in XY. Never fit max-range/invalid-depth rays.
  std::unordered_map<std::uint64_t,Eigen::Vector3d> cells;cells.reserve(2048);
  auto inRange=[&](const Eigen::Vector3d& p){return p.allFinite()&&
    (p-sensor).squaredNorm()<=max_ray*max_ray&&
    (p-sensor).head<2>().squaredNorm()<=c.max_radius*c.max_radius;};
  for(size_t i=0;i<count;++i) {
    const auto& p=input[i];if(!inRange(p)||std::abs(p.z()-expected_z)>c.seed_band)continue;
    const double ix=std::floor((p.x()-sensor.x())/c.voxel_size),iy=std::floor((p.y()-sensor.y())/c.voxel_size);
    // Reject pathological user configurations before any floating-to-integer conversion.
    if (std::abs(ix)>std::numeric_limits<std::int32_t>::max() ||
        std::abs(iy)>std::numeric_limits<std::int32_t>::max()) continue;
    const auto key=(std::uint64_t(std::uint32_t(std::int32_t(ix)))<<32)|std::uint32_t(std::int32_t(iy));
    auto it=cells.find(key);if(it==cells.end())cells.emplace(key,p);else if(p.z()<it->second.z())it->second=p;
  }
  std::vector<std::pair<std::uint64_t,Eigen::Vector3d>> sorted(cells.begin(),cells.end());
  std::sort(sorted.begin(),sorted.end(),[](const auto& a,const auto& b){return a.first<b.first;});
  std::vector<Eigen::Vector3d> sample;const size_t stride=std::max(size_t(1),(sorted.size()+c.max_samples-1)/c.max_samples);
  for(size_t i=0;i<sorted.size();i+=stride)sample.push_back(sorted[i].second);
  out.samples=sample.size();if(sample.size()<size_t(c.min_points)){out.reason="insufficient_ground_seeds";return out;}
  const double min_nz=std::cos(c.max_tilt_deg*3.141592653589793/180.);
  auto eligible=[&](const Plane& p){return p.normal.allFinite()&&std::isfinite(p.d)&&p.normal.z()>=min_nz&&
    std::abs(p.height(sensor.x(),sensor.y())-expected_z)<=c.max_height_error;};
  auto score=[&](const Plane& p,std::vector<size_t>* selected){
    size_t below=0,hits=0;double error=0;Eigen::Vector2d lo=Eigen::Vector2d::Constant(std::numeric_limits<double>::infinity()),hi=-lo;
    if(selected)selected->clear();
    for(size_t i=0;i<sample.size();++i){double e=p.normal.dot(sample[i])+p.d;
      if(e < -c.distance*.5)++below;
      if(std::abs(e)<=c.distance){++hits;error+=e*e;lo=lo.cwiseMin(sample[i].head<2>());hi=hi.cwiseMax(sample[i].head<2>());if(selected)selected->push_back(i);}
    }
    // A raised horizontal surface must not replace a lower visible support plane.
    if(hits<size_t(c.min_points)||double(hits)/sample.size()<c.min_inlier_ratio||
       (below>=3&&double(below)/sample.size()>c.max_below_ratio)||
       (hi-lo).minCoeff()<c.min_span)return std::pair<size_t,double>{0,0};
    return std::pair<size_t,double>{hits,error/hits};
  };
  std::mt19937 rng(0x47524f55);std::uniform_int_distribution<size_t> pick(0,sample.size()-1);
  Plane best;size_t best_hits=0;double best_error=std::numeric_limits<double>::infinity();
  for(int k=0;k<c.iterations;++k){size_t a=pick(rng),b=pick(rng),d=pick(rng);if(a==b||a==d||b==d)continue;
    Eigen::Vector3d n=(sample[b]-sample[a]).cross(sample[d]-sample[a]);if(n.squaredNorm()<1e-10)continue;n.normalize();if(n.z()<0)n=-n;
    Plane p;p.normal=n;p.d=-n.dot(sample[a]);if(!eligible(p))continue;
    auto s=score(p,nullptr);if(s.first>best_hits||(s.first==best_hits&&s.first>0&&s.second<best_error)){best=p;best_hits=s.first;best_error=s.second;}
  }
  if(best_hits==0){out.reason="no_supported_gravity_plane";return out;}
  std::vector<size_t> inliers;score(best,&inliers);Eigen::Vector3d center=Eigen::Vector3d::Zero();
  for(auto i:inliers) { center+=sample[i]; }
  center/=inliers.size();
  Eigen::Matrix3d covariance=Eigen::Matrix3d::Zero();
  for(auto i:inliers){auto v=sample[i]-center;covariance+=v*v.transpose();}
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
  if(solver.info()!=Eigen::Success){out.reason="plane_refinement_failed";return out;}
  best.normal=solver.eigenvectors().col(0);if(best.normal.z()<0)best.normal=-best.normal;best.d=-best.normal.dot(center);
  auto final=score(best,&inliers);if(!eligible(best)||final.first==0){out.reason="refined_plane_rejected";return out;}
  best.lower=Eigen::Vector2d::Constant(std::numeric_limits<double>::infinity());best.upper=-best.lower;
  for(auto i:inliers){best.lower=best.lower.cwiseMin(sample[i].head<2>());best.upper=best.upper.cwiseMax(sample[i].head<2>());}best.valid=true;
  out.plane=best;out.inliers=final.first;out.rms=std::sqrt(final.second);out.height_error=best.height(sensor.x(),sensor.y())-expected_z;out.reason="ready";
  for(size_t i=0;i<count;++i){const auto& p=input[i];if(inRange(p)&&best.supports(p.x(),p.y(),c.support_margin)&&std::abs(best.normal.dot(p)+best.d)<=c.distance){out.ground[i]=1;++out.ground_count;}}
  return out;
}
} // namespace haven_planner::ground
