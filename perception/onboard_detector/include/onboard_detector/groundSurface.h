#pragma once
// Cached local surfaces from labelled map ground. No ROS/PCL dependencies.
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <random>
#include <stdexcept>
#include <unordered_map>
#include <vector>

namespace onboardDetector {
struct GroundSurfaceOptions {
  double cell_size = 0.6;
  double radius = 0.9;
  double layer_height = 0.4;
  double layer_window = 0.45;
  double distance = 0.04;
  double fit_distance = 0.025;
  double max_rmse = 0.02;
  double max_slope_degrees = 25.;
  double support_distance = 0.18;
  double min_xy_variance = 0.002;
  double min_inlier_ratio = 0.35;
  int min_points = 24;
  int points_per_cell = 128;
  int max_fit_points = 512;
  int ransac_trials = 40;
  int max_layers = 3;
};

class GroundSurface {
 public:
  struct Key {
    int x, y, z;
    bool operator==(const Key& other) const { return x==other.x && y==other.y && z==other.z; }
  };
  struct Hash {
    size_t operator()(const Key& k) const {
      size_t h=std::hash<int>{}(k.x);
      h ^= std::hash<int>{}(k.y)+0x9e3779b9+(h<<6)+(h>>2);
      h ^= std::hash<int>{}(k.z)+0x9e3779b9+(h<<6)+(h>>2);
      return h;
    }
  };
  struct Plane {
    Eigen::Vector3d normal=Eigen::Vector3d::UnitZ();
    double offset=0., rmse=0.;
    std::vector<Eigen::Vector3d> support;
  };
  explicit GroundSurface(const GroundSurfaceOptions& options=GroundSurfaceOptions()) : options_(options) {
    if (options.cell_size<=0 || options.radius<=0 || options.layer_height<=0 || options.layer_window<=0 ||
        options.distance<=0 || options.fit_distance<=0 || options.max_rmse<=0 ||
        options.max_slope_degrees<=0 || options.max_slope_degrees>=60 || options.min_points<6 ||
        options.points_per_cell<options.min_points || options.max_fit_points<options.min_points ||
        options.support_distance<=0 || options.min_xy_variance<=0 || options.ransac_trials<1 ||
        options.max_layers<1 || options.min_inlier_ratio<=0 || options.min_inlier_ratio>1)
      throw std::invalid_argument("Invalid map-ground surface parameters");
  }
  void clear() { cells_.clear(); cache_.clear(); point_count_=0; }
  void update(const std::vector<Eigen::Vector3d>& points) {
    clear();
    for (const auto& p:points) {
      if (!p.allFinite() || p.cwiseAbs().maxCoeff()>1.e5) continue;
      Key key{int(std::floor(p.x()/options_.cell_size)),int(std::floor(p.y()/options_.cell_size)),0};
      auto& cell=cells_[key]; ++cell.seen; ++point_count_;
      // Deterministic reservoir: don't retain only one edge of a dense map cell.
      if (cell.points.size()<size_t(options_.points_per_cell)) cell.points.push_back(p);
      else {
        uint64_t v=uint64_t(cell.seen)*11400714819323198485ull+uint64_t(Hash{}(key));
        v^=v>>30;v*=0xbf58476d1ce4e5b9ull;v^=v>>27;
        size_t index=size_t(v%cell.seen);
        if (index<cell.points.size()) cell.points[index]=p;
      }
    }
  }
  bool empty() const { return point_count_<size_t(options_.min_points); }
  size_t pointCount() const { return point_count_; }
  size_t cellCount() const { return cells_.size(); }
  size_t cacheCount() const { return cache_.size(); }
  bool isGround(const Eigen::Vector3d& p, bool* has_support=nullptr) {
    if (has_support) *has_support=false;
    if (empty() || !p.allFinite() || p.cwiseAbs().maxCoeff()>1.e5) return false;
    Key key{int(std::floor(p.x()/options_.cell_size)),int(std::floor(p.y()/options_.cell_size)),
            int(std::floor(p.z()/options_.layer_height))};
    auto it=cache_.find(key);
    if (it==cache_.end()) {
      if (cache_.size()>=8192) cache_.clear();
      it=cache_.emplace(key,fitLocal(key)).first;
    }
    for (const auto& plane:it->second) {
      double closest=std::numeric_limits<double>::infinity();
      for (const auto& q:plane.support) closest=std::min(closest,(q.head<2>()-p.head<2>()).squaredNorm());
      if (closest>options_.support_distance*options_.support_distance) continue;
      if (has_support) *has_support=true;
      // Distance to a labelled ground surface, not a global z threshold.
      if (std::abs(plane.normal.dot(p)+plane.offset)<=options_.distance) return true;
    }
    return false;
  }
 private:
  struct Cell { std::vector<Eigen::Vector3d> points; size_t seen=0; };
  GroundSurfaceOptions options_;
  std::unordered_map<Key,Cell,Hash> cells_;
  std::unordered_map<Key,std::vector<Plane>,Hash> cache_;
  size_t point_count_=0;
  bool allowedNormal(const Eigen::Vector3d& n) const {
    return std::abs(n.z())>=std::cos(options_.max_slope_degrees*3.14159265358979323846/180.);
  }
  std::vector<Plane> fitLocal(const Key& key) const {
    std::vector<Eigen::Vector3d> points;
    Eigen::Vector2d center((key.x+.5)*options_.cell_size,(key.y+.5)*options_.cell_size);
    double height=(key.z+.5)*options_.layer_height;
    int reach=int(std::ceil(options_.radius/options_.cell_size));
    size_t seen=0;std::mt19937 rng(uint32_t(Hash{}(key)));
    for (int dx=-reach;dx<=reach;++dx) for (int dy=-reach;dy<=reach;++dy) {
      auto it=cells_.find(Key{key.x+dx,key.y+dy,0});if(it==cells_.end())continue;
      for(const auto& p:it->second.points) {
        if ((p.head<2>()-center).squaredNorm()>options_.radius*options_.radius ||
            std::abs(p.z()-height)>options_.layer_window) continue;
        ++seen;
        if(points.size()<size_t(options_.max_fit_points))points.push_back(p);
        else {size_t i=size_t(rng())%seen;if(i<points.size())points[i]=p;}
      }
    }
    std::vector<Plane> planes;
    const size_t original=points.size();
    for(int layer=0;layer<options_.max_layers && points.size()>=size_t(options_.min_points);++layer) {
      std::vector<size_t> best;
      for(int trial=0;trial<options_.ransac_trials;++trial) {
        size_t a=rng()%points.size(),b=rng()%points.size(),c=rng()%points.size();
        if(a==b || a==c || b==c)continue;
        Eigen::Vector3d n=(points[b]-points[a]).cross(points[c]-points[a]);
        if(n.norm()<1.e-8)continue;
        n.normalize();
        if(!allowedNormal(n))continue;
        double d=-n.dot(points[a]);std::vector<size_t> ids;
        for(size_t j=0;j<points.size();++j)if(std::abs(n.dot(points[j])+d)<=options_.fit_distance)ids.push_back(j);
        if(ids.size()>best.size())best=std::move(ids);
      }
      if(best.size()<size_t(options_.min_points) || double(best.size())/double(original)<options_.min_inlier_ratio)break;
      Eigen::Vector3d mean=Eigen::Vector3d::Zero();for(auto i:best)mean+=points[i];mean/=double(best.size());
      Eigen::Matrix3d cov=Eigen::Matrix3d::Zero();for(auto i:best){auto delta=points[i]-mean;cov+=delta*delta.transpose();}cov/=double(best.size());
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(cov);
      if(eigen.info()!=Eigen::Success || eigen.eigenvalues()(1)<options_.min_xy_variance)break;
      Plane plane;plane.normal=eigen.eigenvectors().col(0);
      if(plane.normal.z()<0)plane.normal=-plane.normal;
      plane.offset=-plane.normal.dot(mean);
      if(!allowedNormal(plane.normal))break;
      std::vector<Eigen::Vector3d> remaining;
      double error=0;
      for(const auto& p:points) {
        double r=plane.normal.dot(p)+plane.offset;
        if(std::abs(r)<=options_.fit_distance){plane.support.push_back(p);error+=r*r;}
        else remaining.push_back(p);
      }
      if(plane.support.size()<size_t(options_.min_points))break;
      plane.rmse=std::sqrt(error/double(plane.support.size()));
      if(plane.rmse>options_.max_rmse)break;
      planes.push_back(std::move(plane));points=std::move(remaining);
    }
    return planes;
  }
};
} // namespace onboardDetector
