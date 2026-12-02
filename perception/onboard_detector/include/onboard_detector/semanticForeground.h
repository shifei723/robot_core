#pragma once
#include <Eigen/Dense>
#include "onboard_detector/dbscan.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <vector>
namespace onboardDetector {
struct SemanticRoi {
    double cx,cy,width,height,stamp;
    double preferred_depth=std::numeric_limits<double>::quiet_NaN();
    bool predicted_only=false;
};
struct ForegroundConfig {
    double inset=.05, core_fraction=.6, depth_bin=.1, depth_half=.25, depth_slope=.03;
    double epsilon=.20, max_extent=3.;
    int min_points=5, min_cluster=12;
};
struct ForegroundGroup {
    std::vector<size_t> indices;
    size_t roi_index;
    double depth,seed_stamp;
    bool predicted_only;
};
// The selected points remain in the published filtered cloud. Only their
// membership in GENERIC DBSCAN is removed, preventing duplicate large clusters.
inline std::vector<ForegroundGroup> extractSemanticForeground(
    const std::vector<Eigen::Vector3d>& world,const Eigen::Matrix4d& color_from_world,
    double fx,double fy,double cx,double cy,const std::vector<SemanticRoi>& rois,
    const ForegroundConfig& cfg,std::vector<bool>& claimed) {
    struct Projection {double u,v,z;bool valid;};
    std::vector<Projection> projection;projection.reserve(world.size());
    claimed.assign(world.size(),false);
    for(const auto& p:world) {
        const Eigen::Vector4d c=color_from_world*Eigen::Vector4d(p.x(),p.y(),p.z(),1.);
        const bool valid=c.allFinite()&&c.z()>.1;
        projection.push_back({valid?fx*c.x()/c.z()+cx:0.,valid?fy*c.y()/c.z()+cy:0.,c.z(),valid});
    }
    std::vector<ForegroundGroup> groups;
    for(size_t r=0;r<rois.size();++r) {
        const auto& roi=rois[r];
        if(!std::isfinite(roi.cx)||!std::isfinite(roi.cy)||!std::isfinite(roi.width)||!std::isfinite(roi.height)||roi.width<4||roi.height<4)continue;
        bool duplicate=false;
        for(const auto& group:groups) {
            const auto& prior=rois[group.roi_index];
            const double w=std::max(0.,std::min(roi.cx+roi.width/2,prior.cx+prior.width/2)-std::max(roi.cx-roi.width/2,prior.cx-prior.width/2));
            const double h=std::max(0.,std::min(roi.cy+roi.height/2,prior.cy+prior.height/2)-std::max(roi.cy-roi.height/2,prior.cy-prior.height/2));
            duplicate=duplicate || w*h/std::max(1.,roi.width*roi.height+prior.width*prior.height-w*h)>.7;
        }
        if(duplicate)continue;
        const double left=roi.cx-roi.width*(.5-cfg.inset),right=roi.cx+roi.width*(.5-cfg.inset);
        const double top=roi.cy-roi.height*(.5-cfg.inset),bottom=roi.cy+roi.height*(.5-cfg.inset);
        auto core=[&](const Projection& p){return std::abs(p.u-roi.cx)<=roi.width*cfg.core_fraction*.5 && std::abs(p.v-roi.cy)<=roi.height*cfg.core_fraction*.5;};
        std::map<int,double> histogram;size_t core_count=0;
        for(size_t i=0;i<world.size();++i) {
            const auto& p=projection[i];
            if(claimed[i]||!p.valid||p.u<left||p.u>right||p.v<top||p.v>bottom||!core(p))continue;
            double weight=1./(p.z*p.z); // approximate angular support after metric voxelisation
            if(std::isfinite(roi.preferred_depth))weight/=1.+std::pow((p.z-roi.preferred_depth)/.3,2);
            histogram[int(std::floor(p.z/cfg.depth_bin))]+=weight;++core_count;
        }
        if(core_count<size_t(cfg.min_points))continue;
        int best_bin=0;double best_score=-1.;
        for(const auto& h:histogram) {
            double score=0.;for(int j=-1;j<=1;++j){auto p=histogram.find(h.first+j);if(p!=histogram.end())score+=p->second;}
            if(score>best_score){best_score=score;best_bin=h.first;}
        }
        std::vector<double> depths;
        for(size_t i=0;i<world.size();++i) {
            const auto& p=projection[i];
            if(!claimed[i]&&p.valid&&core(p)&&p.u>=left&&p.u<=right&&p.v>=top&&p.v<=bottom&&
               std::abs(p.z-(best_bin+.5)*cfg.depth_bin)<=1.5*cfg.depth_bin)depths.push_back(p.z);
        }
        if(depths.empty())continue;
        std::nth_element(depths.begin(),depths.begin()+depths.size()/2,depths.end());const double mode=depths[depths.size()/2];
        if(roi.predicted_only && (!std::isfinite(roi.preferred_depth)||std::abs(mode-roi.preferred_depth)>.5))continue;
        const double half=cfg.depth_half+cfg.depth_slope*mode;
        std::vector<size_t> indices;std::vector<Point> input;
        for(size_t i=0;i<world.size();++i) {
            const auto& p=projection[i];
            if(claimed[i]||!p.valid||p.u<left||p.u>right||p.v<top||p.v>bottom||std::abs(p.z-mode)>half)continue;
            indices.push_back(i);Point q;q.x=world[i].x();q.y=world[i].y();q.z=world[i].z();q.clusterID=UNCLASSIFIED;input.push_back(q);
        }
        if(indices.size()<size_t(cfg.min_cluster))continue;
        DBSCAN cluster(cfg.min_points,cfg.epsilon,std::move(input));cluster.run();
        struct Score {std::vector<size_t> indices;double weight=0.;int core_points=0;};
        std::map<int,Score> components;
        for(size_t k=0;k<cluster.m_points.size();++k)if(cluster.m_points[k].clusterID>0) {
            auto& s=components[cluster.m_points[k].clusterID];const size_t index=indices[k];s.indices.push_back(index);
            if(core(projection[index])){s.weight+=1./(projection[index].z*projection[index].z);++s.core_points;}
        }
        const Score* best=nullptr;
        for(const auto& component:components) {
            const auto& s=component.second;if(s.indices.size()<size_t(cfg.min_cluster)||s.core_points<cfg.min_points)continue;
            Eigen::Vector3d lo=world[s.indices.front()],hi=lo;
            for(size_t i:s.indices){lo=lo.cwiseMin(world[i]);hi=hi.cwiseMax(world[i]);}
            if((hi-lo).maxCoeff()>cfg.max_extent)continue;
            if(!best||s.weight>best->weight)best=&s;
        }
        if(!best)continue;
        groups.push_back({best->indices,r,mode,roi.stamp,roi.predicted_only});
        for(size_t i:best->indices)claimed[i]=true;
    }
    return groups;
}
}
