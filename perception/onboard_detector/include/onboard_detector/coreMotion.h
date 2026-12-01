#pragma once
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <vector>

namespace onboardDetector {
// A robust visible-surface centre, not an anatomical torso or full object centroid.
inline Eigen::Vector2d coreCenterXY(const std::vector<Eigen::Vector3d>& points,
                                    const Eigen::Vector2d& fallback) {
    std::vector<double> zs;
    for (const auto& p : points) if (p.allFinite()) zs.push_back(p.z());
    if (zs.size() < 6) return fallback;
    std::sort(zs.begin(), zs.end());
    const double lo = zs[size_t(.35*(zs.size()-1))], hi = zs[size_t(.85*(zs.size()-1))];
    std::vector<double> xs, ys;
    for (const auto& p : points) if (p.allFinite() && p.z()>=lo && p.z()<=hi) {
        xs.push_back(p.x()); ys.push_back(p.y());
    }
    if (xs.size()<5) return fallback;
    const size_t mid=xs.size()/2;
    std::nth_element(xs.begin(),xs.begin()+mid,xs.end());
    std::nth_element(ys.begin(),ys.begin()+mid,ys.end());
    return {xs[mid],ys[mid]};
}

struct CoreMotionSample {
    double time;
    Eigen::Vector2d center;
    bool observed = true;
};
struct CoreMotionEvidence {
    bool valid=false;
    Eigen::Vector2d velocity=Eigen::Vector2d::Zero();
    double displacement=0., residual=0., span=0.;
    bool accepted(const Eigen::Vector2d& kfVelocity, double minimumSpeed) const {
        if (!valid || !kfVelocity.allFinite()) return false;
        const double speed=velocity.norm(), kfSpeed=kfVelocity.norm();
        if (displacement<.06 || speed<minimumSpeed || kfSpeed<minimumSpeed) return false;
        return velocity.dot(kfVelocity)/(speed*kfSpeed)>.7 &&
            residual<=std::min(.06,.025+.1*displacement);
    }
};
// Real observations only, timestamp based. Input order may be newest-first.
inline CoreMotionEvidence fitCoreMotion(const std::vector<CoreMotionSample>& input) {
    CoreMotionEvidence out;
    std::vector<CoreMotionSample> s;
    for (const auto& p: input) if (p.observed && std::isfinite(p.time) && p.center.allFinite()) s.push_back(p);
    if(s.size()<5) return out;
    std::sort(s.begin(),s.end(),[](const auto& a,const auto& b){return a.time<b.time;});
    for(size_t k=1;k<s.size();++k) if(s[k].time-s[k-1].time<=1e-6) return out;
    out.span=s.back().time-s.front().time;
    if(out.span<.2 || out.span>2.) return out;
    const double origin=s.front().time;
    double mt=0.,den=0.; Eigen::Vector2d mc=Eigen::Vector2d::Zero();
    for(const auto& p:s){mt+=(p.time-origin)/s.size();mc+=p.center/double(s.size());}
    for(const auto& p:s){const double t=p.time-origin-mt;den+=t*t;out.velocity+=t*(p.center-mc);}
    if(den<1e-9) return out;
    out.velocity/=den;
    for(const auto& p:s) out.residual+=(p.center-mc-out.velocity*(p.time-origin-mt)).squaredNorm();
    out.residual=std::sqrt(out.residual/s.size());
    out.displacement=out.velocity.norm()*out.span;
    // Both halves must support the fitted translation; oscillation is not motion evidence.
    const auto& mid=s[s.size()/2];
    const Eigen::Vector2d early=mid.center-s.front().center, late=s.back().center-mid.center;
    if(early.dot(out.velocity)<=0 || late.dot(out.velocity)<=0) return out;
    out.valid=out.velocity.allFinite() && std::isfinite(out.residual);
    return out;
}
}
