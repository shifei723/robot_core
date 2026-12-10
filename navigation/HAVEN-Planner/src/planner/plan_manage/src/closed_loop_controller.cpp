#include "plan_manage/wheel_height_envelope.hpp"
#include "plan_manage/terminal_stop.hpp"
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <stdexcept>
#include <haven_planner_msgs/msg/dynamic_obstacle_array.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <sstream>
#include <vector>

#include <Eigen/Eigen>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <haven_planner_msgs/msg/bspline.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include "plan_manage/height_safety.hpp"
#include "plan_manage/height_cloud.hpp"
#include "plan_manage/heading_tracker.hpp"
#include "plan_manage/spatial_tracker.hpp"
#include "plan_manage/static_motion_safety.hpp"
#include "plan_manage/intent_frs.hpp"
#include "plan_manage/active_escape.hpp"
#include "plan_manage/joint_rollout.hpp"
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/utils.hpp>

#include "bspline_opt/uniform_bspline.h"

namespace haven_planner
{
class ClosedLoopController : public rclcpp::Node
{
public:
  ClosedLoopController() : Node("closed_loop_controller")
  {
    declare_parameter<bool>("static_lateral_feedback", false);
    declare_parameter<bool>("static_spatial_tracking",false);
    declare_parameter<bool>("frs_spatial_tracking",true);
    declare_parameter<bool>("height_spatial_tracking",false);
    declare_parameter<bool>("odom_twist_in_world",false);
    declare_parameter<double>("static_cruise_speed",.5);
    declare_parameter<double>("static_acceleration_limit",.5);
    for(const auto *name:{"static_acceleration_limit","static_cruise_speed"}) {
      const double value=get_parameter(name).as_double();
      if(!std::isfinite(value) || value<=0.) throw std::invalid_argument("static tracking limits must be finite and positive");
    }
    execution_phase_pub_=create_publisher<std_msgs::msg::Float64MultiArray>("planning/execution_phase",10);
    declare_parameter<double>("static_body_radius",.30);
    declare_parameter<double>("static_body_offset",.18);
    declare_parameter<double>("static_map_resolution",.05);
    declare_parameter<double>("static_progress_timeout",2.5);
    declare_parameter<double>("static_ground_height",0.);
    replan_request_pub_=create_publisher<std_msgs::msg::Bool>("planning/request_replan",10);
    tracking_metrics_pub_=create_publisher<std_msgs::msg::String>("planning/tracking_metrics",10);
    time_forward_ = declare_parameter<double>("time_forward", 0.8);
    heading_error_threshold_ = declare_parameter<double>("heading_error_threshold", 0.8);
    kp_pos_ = declare_parameter<double>("kp_pos", 0.8);
    kp_yaw_ = declare_parameter<double>("kp_yaw", 1.5);
    max_vx_ = declare_parameter<double>("max_vx", 0.75);
    max_vy_ = declare_parameter<double>("max_vy", 0.35);
    max_vyaw_ = std::min(declare_parameter<double>("max_vyaw", 1.0), kMaxVYawLimit);
    finish_dist_ = declare_parameter<double>("finish_dist", 0.15);
    const double requested_height_min = declare_parameter<double>("leg_height_min", 0.14);
    if (!std::isfinite(requested_height_min))
      throw std::invalid_argument("leg_height_min must be finite");
    // Slash mechanical safety floor: old parameter overrides cannot command a deeper squat.
    leg_height_min_ = std::max(0.14, requested_height_min);
    leg_height_max_ = declare_parameter<double>("leg_height_max", 0.36);
    if (!std::isfinite(leg_height_max_) || leg_height_max_ < leg_height_min_)
      throw std::invalid_argument("invalid leg height limits");
    if (requested_height_min < leg_height_min_) {
      set_parameter(rclcpp::Parameter("leg_height_min", leg_height_min_));
      RCLCPP_WARN(get_logger(), "Raised leg_height_min to Slash safety floor 0.14 m");
    }
    leg_height_default_ = declare_parameter<double>("leg_height_default", 0.25);
    if(!std::isfinite(leg_height_default_))throw std::invalid_argument("invalid default leg height");
    last_height_cmd_=std::clamp(leg_height_default_,leg_height_min_,leg_height_max_);
    // base_link 世界高度 = 腿高 + 偏置 (轮半径 0.0922 - 高电机高 0.06)
    base_z_offset_ = declare_parameter<double>("base_z_offset", 0.0322);

    height_safety_enabled_ = declare_parameter<bool>("height_safety_enabled", false);
    height_command_enabled_ = declare_parameter<bool>("height_command_enabled", true);
    if(height_safety_enabled_ && !height_command_enabled_)
      throw std::invalid_argument("height safety requires height command output");
    safety_.top=declare_parameter<double>("body_top_offset",.328);
    safety_.margin=declare_parameter<double>("ceiling_margin",.03);
    if(!std::isfinite(safety_.top)||safety_.top<0||!std::isfinite(safety_.margin)||safety_.margin<0)
      throw std::invalid_argument("invalid height envelope geometry");
    prior_required_=declare_parameter<bool>("static_prior_required",false);
    if(prior_required_) prior_applied_sub_=create_subscription<sensor_msgs::msg::PointCloud2>("grid_map/static_prior_applied",1,
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
        const double stamp=rclcpp::Time(msg->header.stamp).seconds();
        if(msg->header.frame_id=="world" && stamp<=now().seconds()+.05 && now().seconds()-stamp<.8)
          prior_applied_stamp_=stamp;
      });
    dynamic_mode_=declare_parameter<std::string>("dynamic_prediction", "off");
    dynamic_input_=declare_parameter<std::string>("dynamic_input", "legacy");
    dynamic_horizon_=declare_parameter<double>("dynamic_horizon",3.0);
    dynamic_soft_=declare_parameter<bool>("dynamic_soft_constraint",false);
    dynamic_weight_=declare_parameter<double>("dynamic_frs_weight",2.0);
    dynamic_safety_margin_=declare_parameter<double>("dynamic_safety_margin",.20);
    dynamic_braking_=declare_parameter<double>("dynamic_braking_deceleration",.3);
    if(!std::isfinite(dynamic_braking_) || dynamic_braking_<=0.)
      throw std::invalid_argument("dynamic_braking_deceleration must be finite and positive");
    if(!std::isfinite(dynamic_safety_margin_) || dynamic_safety_margin_<.10)
      throw std::invalid_argument("dynamic_safety_margin must be finite and >=0.10");
    if(!std::isfinite(dynamic_weight_) || dynamic_weight_<0) throw std::invalid_argument("negative FRS weight");
    if(!std::isfinite(dynamic_horizon_) || dynamic_horizon_<0.5 || dynamic_horizon_>3.0)
      throw std::invalid_argument("dynamic_horizon must be within [0.5,3.0]");
    if(dynamic_input_!="legacy" && dynamic_input_!="array") throw std::invalid_argument("dynamic_input must be legacy/array");
    dynamic_min_tracks_=declare_parameter<int>("dynamic_min_tracks",1);
    if(dynamic_min_tracks_<1) throw std::invalid_argument("dynamic_min_tracks must be positive");
    if(dynamic_mode_!="off" && dynamic_mode_!="cv" && dynamic_mode_!="frs" && dynamic_mode_!="physical")
      throw std::invalid_argument("dynamic_prediction must be off/cv/frs/physical");
    local_speed_required_=declare_parameter<bool>("planned_local_speed_required",false);
    joint_rollout_required_=declare_parameter<bool>("joint_rollout_required",false);
    joint_rollout_sub_=create_subscription<std_msgs::msg::Float64MultiArray>("planning/joint_rollout",rclcpp::QoS(8).reliable().transient_local(),
      [this](std_msgs::msg::Float64MultiArray::ConstSharedPtr m){
        JointRolloutPacket p;
        if(!JointRolloutPacket::decode(m->data,now().seconds(),max_vx_,max_vyaw_,p))return;
        auto old=joint_packets_.find(p.id);
        if(old!=joint_packets_.end() && old->second.stamp>p.stamp)return;
        joint_packets_[p.id]=std::move(p);while(joint_packets_.size()>8)joint_packets_.erase(joint_packets_.begin());
      });
    local_speed_sub_=create_subscription<std_msgs::msg::Float64MultiArray>("planning/local_speed_limit",rclcpp::QoS(8).reliable().transient_local(),
      [this](std_msgs::msg::Float64MultiArray::ConstSharedPtr m) {
        if(m->data.size()!=3)return;
        const double id=m->data[0],stamp=m->data[1],speed=m->data[2],time=now().seconds();
        if(!std::isfinite(id) || id<0 || id>1e12 || std::abs(id-std::round(id))>1e-6 ||
           !std::isfinite(stamp) || stamp>time+.05 || time-stamp>1. ||
           !std::isfinite(speed) || speed<0 || speed>max_vx_+1e-6)return;
        local_speed_limits_[static_cast<std::int64_t>(std::llround(id))]=speed;
        RCLCPP_DEBUG(get_logger(),"Accepted local speed id=%.0f cap=%.3f",id,speed);
        while(local_speed_limits_.size()>8)local_speed_limits_.erase(local_speed_limits_.begin());
      });
    active_escape_.config.enabled=declare_parameter<bool>("active_escape_enabled",false);
    if((local_speed_required_ || joint_rollout_required_) && active_escape_.config.enabled)
      throw std::invalid_argument("local planner and controller escape cannot both own motion");
    active_escape_.config.horizon=declare_parameter<double>("active_escape_horizon",2.5);
    active_escape_.config.max_speed=std::min(max_vx_,declare_parameter<double>("active_escape_max_speed",.5));
    active_escape_.config.max_yaw_rate=max_vyaw_;
    active_escape_.config.acceleration=get_parameter("static_acceleration_limit").as_double();
    active_escape_.config.braking=dynamic_braking_;
    if(!std::isfinite(active_escape_.config.horizon) || active_escape_.config.horizon<1. || active_escape_.config.horizon>3. ||
       !std::isfinite(active_escape_.config.max_speed) || active_escape_.config.max_speed<=0.)
      throw std::invalid_argument("invalid active escape horizon/speed");
    dynamic_log_=create_publisher<std_msgs::msg::String>("dynamic_navigation/decision",10);
    frs_marker_pub_=create_publisher<visualization_msgs::msg::MarkerArray>("/planning/frs_markers",10);
    if(dynamic_mode_!="off" && dynamic_input_=="array") {
      obstacle_sub_=create_subscription<haven_planner_msgs::msg::DynamicObstacleArray>("/dynamic_obstacles/tracks",10,
        [this](haven_planner_msgs::msg::DynamicObstacleArray::ConstSharedPtr msg) {
          std::vector<ObstacleSample> samples;
          for(const auto& o:msg->obstacles) {
            ObstacleSample s; s.id=o.id; s.position={o.position.x,o.position.y};
            s.velocity={o.velocity.x,o.velocity.y}; s.radius=o.radius; s.observed=o.observed; s.unknown=o.state==haven_planner_msgs::msg::DynamicObstacle::UNKNOWN;
            s.last_observed=rclcpp::Time(o.last_observed).seconds();
            for(int i=0;i<4;++i) for(int j=0;j<4;++j) s.covariance(i,j)=o.covariance[i*4+j];
            samples.push_back(s);
          }
          obstacle_tracks_.accept(rclcpp::Time(msg->header.stamp).seconds(),msg->epoch,
            msg->healthy && msg->header.frame_id=="world",samples,now().seconds(),
            height_safety_enabled_?.43:get_parameter("static_body_radius").as_double()+std::abs(get_parameter("static_body_offset").as_double()),dynamic_safety_margin_);
          visualization_msgs::msg::MarkerArray frs_markers;
          visualization_msgs::msg::Marker clear;
          clear.header.stamp=now(); clear.header.frame_id="world"; clear.action=visualization_msgs::msg::Marker::DELETEALL;
          frs_markers.markers.push_back(clear);
          const double t_now=now().seconds();
          for(const auto& tr:obstacle_tracks_.bank.views(t_now)) {
            if(!obstacle_tracks_.healthy)continue;
            if(tr.track->unknown) {
              visualization_msgs::msg::Marker m;
              m.header=clear.header;m.ns="frs_unknown_region";m.id=static_cast<int>(frs_markers.markers.size());
              m.type=visualization_msgs::msg::Marker::CYLINDER;m.action=visualization_msgs::msg::Marker::ADD;
              m.pose.position.x=tr.track->position.x();m.pose.position.y=tr.track->position.y();m.pose.position.z=.12;m.pose.orientation.w=1.;
              m.scale.x=m.scale.y=2.*tr.track->collision_radius;m.scale.z=.05;
              m.color.r=.45f;m.color.g=.48f;m.color.b=.52f;m.color.a=.28f;
              frs_markers.markers.push_back(m);
              continue; // A frozen uncertainty region has no future motion rectangles.
            }
            for(int k=0;k<=6;++k) {
              const double dt=0.5*k;
              if(dt>dynamic_horizon_) break;
              const auto b=tr.track->predict(tr.age+dt,"frs");
              visualization_msgs::msg::Marker m;
              m.header.stamp=clear.header.stamp; m.header.frame_id="world";
              m.ns="frs_reachable_set"; m.id=static_cast<int>(frs_markers.markers.size());
              // Position FRS is an axis-aligned rectangle; display its full extent.
              m.type=visualization_msgs::msg::Marker::CUBE;
              m.action=visualization_msgs::msg::Marker::ADD;
              m.pose.position.x=b.center.x(); m.pose.position.y=b.center.y(); m.pose.position.z=0.15;
              m.pose.orientation.w=1.0;
              m.scale.x=std::max(0.1,2.0*b.half.x()); m.scale.y=std::max(0.1,2.0*b.half.y()); m.scale.z=0.05;
              m.color.r=1.0f; m.color.g=0.55f; m.color.b=0.0f; m.color.a=static_cast<float>(std::max(0.12,0.45-0.05*k));
              frs_markers.markers.push_back(m);
            }
          }
          frs_marker_pub_->publish(frs_markers);
        });
    }
    if(dynamic_mode_!="off" && dynamic_input_=="legacy") {
      pedestrian_sub_=create_subscription<nav_msgs::msg::Odometry>("dynamic_navigation/pedestrian",10,
        [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
          // Independent histories keyed by stable tracker identity.
          if(msg->header.frame_id!="world") return;
          const double stamp=rclcpp::Time(msg->header.stamp).seconds();
          if(stamp>now().seconds()+0.05) return;
          pedestrians_.update(msg->child_frame_id,stamp,{msg->pose.pose.position.x,msg->pose.pose.position.y},
                                    {msg->twist.twist.linear.x,msg->twist.twist.linear.y});
        });
    }
    stable_heading_ = declare_parameter<bool>("stable_heading", true);
    height_rate_ = declare_parameter<double>("height_command_rate", 0.08);
    height_tolerance_ = declare_parameter<double>("height_tolerance", 0.008);
    data_timeout_ = declare_parameter<double>("data_timeout", 0.8);
    expected_odom_frame_ = declare_parameter<std::string>("expected_odom_frame", "");
    require_leg_feedback_ = declare_parameter<bool>("require_leg_feedback", false);
    terminal_enabled_=declare_parameter<bool>("terminal_stop_enabled",false);
    terminal_stop_.deceleration=declare_parameter<double>("terminal_deceleration",.20);
    terminal_stop_.lag=declare_parameter<double>("terminal_response_lag",1.0);
    terminal_stop_.capture_radius=declare_parameter<double>("terminal_capture_radius",.08);
    terminal_stop_.reached_radius=declare_parameter<double>("terminal_reached_radius",.18);
    terminal_stop_.settle_duration=declare_parameter<double>("terminal_settle_duration",.5);
    terminal_stop_.validate();
    terminal_reference_required_=declare_parameter<bool>("terminal_reference_required",false);
    spatial_tracker_.lookahead_base=declare_parameter<double>("spatial_lookahead_base",.12);
    spatial_tracker_.lookahead_time=declare_parameter<double>("spatial_lookahead_time",.20);
    spatial_tracker_.heading_deadband=declare_parameter<double>("spatial_heading_deadband",0.);
    spatial_tracker_.yaw_response_time=declare_parameter<double>("spatial_yaw_response_time",0.);
    spatial_tracker_.yaw_acceleration=declare_parameter<double>("spatial_yaw_acceleration",2.);
    for(double value:{spatial_tracker_.lookahead_base,spatial_tracker_.lookahead_time,spatial_tracker_.heading_deadband,spatial_tracker_.yaw_response_time,spatial_tracker_.yaw_acceleration})
      if(!std::isfinite(value)||value<0.)throw std::invalid_argument("invalid spatial steering parameter");
    if(spatial_tracker_.lookahead_base<=0 || spatial_tracker_.yaw_acceleration<=0)throw std::invalid_argument("zero spatial steering bound");
    const auto goal_qos=rclcpp::QoS(1).reliable().transient_local();
    task_completed_pub_=create_publisher<geometry_msgs::msg::PoseStamped>("planning/task_completed",goal_qos);
    task_goal_sub_=create_subscription<geometry_msgs::msg::PoseStamped>("planning/task_goal",goal_qos,
      [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr m){acceptTaskGoal(*m,false);});
    task_reference_sub_=create_subscription<geometry_msgs::msg::PoseStamped>("planning/task_goal_reference",goal_qos,
      [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr m){acceptTaskGoal(*m,true);});
    state_pub_ = create_publisher<std_msgs::msg::String>("height_control/state", 10);
    if (height_safety_enabled_) {
      planner_status_sub_ = create_subscription<std_msgs::msg::String>("planning/status", 10,
          [this](std_msgs::msg::String::ConstSharedPtr msg) {
            if (msg->data=="NO_PATH") no_path_=true;
            else if (msg->data=="GEN_NEW_TRAJ" || msg->data=="EXEC_TRAJ") no_path_=false;
          });
      map_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>("grid_map/occupancy",
          rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
            if (msg->header.frame_id != "world" || (now()-rclcpp::Time(msg->header.stamp)).seconds() < -.05 ||
                (now()-rclcpp::Time(msg->header.stamp)).seconds() > data_timeout_) return;
            std::vector<Eigen::Vector3d> occupied;std::vector<double> lower;
            if(!readHeightCloud(*msg,occupied,lower))return;
            safety_.ceiling_lower_bounds=std::move(lower);
            safety_.occupied=std::move(occupied); map_time_=now(); have_map_=true;
          });
      const auto observation_topic=declare_parameter<std::string>("map_observation_topic", "");
      if(!observation_topic.empty()) {
        observation_sub_=create_subscription<nav_msgs::msg::Odometry>(observation_topic,
            rclcpp::SensorDataQoS(), [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
              const auto stamp=rclcpp::Time(msg->header.stamp);
              const double age=(now()-stamp).seconds();
              if(msg->header.frame_id!="world" || age<-.05 || age>data_timeout_)return;
              cloud_time_=stamp;have_cloud_=true;
            });
      } else cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>("cloud",
          rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr) {
            cloud_time_=now(); have_cloud_=true;
          });
    }
    if((get_parameter("static_spatial_tracking").as_bool() || get_parameter("frs_spatial_tracking").as_bool()) && !height_safety_enabled_) {
      static_safety_.radius=get_parameter("static_body_radius").as_double();
      static_safety_.offset=get_parameter("static_body_offset").as_double();
      static_safety_.resolution=get_parameter("static_map_resolution").as_double();
      static_safety_.ground=get_parameter("static_ground_height").as_double();
      static_safety_.margin=0.;
      static_map_sub_=create_subscription<sensor_msgs::msg::PointCloud2>("grid_map/occupancy",rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg){
          if(!have_odom_)return;
          if(msg->header.frame_id!=odom_frame_) {
            RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,
                "Static map frame '%s' differs from odometry frame '%s'",
                msg->header.frame_id.c_str(),odom_frame_.c_str());return;
          }
          if(msg->data.empty()) {
            static_safety_.occupied.clear();static_safety_.ceiling_lower_bounds.clear();static_map_time_=now().seconds();return;
          }
          std::vector<Eigen::Vector3d> occupied;std::vector<double> lower;
          const double roi=std::max(2.,max_vx_*max_vx_/(2.*get_parameter("static_acceleration_limit").as_double())+1.);
          if(!readHeightCloud(*msg,occupied,lower,&odom_pos_,roi))return;
          static_safety_.ceiling_lower_bounds=std::move(lower);
          static_safety_.occupied=std::move(occupied);static_map_time_=now().seconds();
        });
    }
    bspline_sub_ = create_subscription<haven_planner_msgs::msg::Bspline>(
        "planning/bspline", 10,
        std::bind(&ClosedLoopController::bsplineCallback, this, std::placeholders::_1));
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "body_pose", rclcpp::SensorDataQoS(),
        std::bind(&ClosedLoopController::odomCallback, this, std::placeholders::_1));
    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 20);
    leg_height_pub_ = create_publisher<std_msgs::msg::Float32>("leg_height_cmd", 10);
    const bool stamped_leg=declare_parameter<bool>("require_stamped_leg_height",false);
    auto ingest_height=[this](double h,double stamp) {
      if(!std::isfinite(h) || h<.08 || h>.45)return;
      latest_leg_height_=h;latest_leg_height_time_=stamp;
      if(!height_reference_initialized_ && !receive_traj_) {
        last_height_cmd_=std::clamp(h,leg_height_min_,leg_height_max_);height_reference_initialized_=true;
      }
    };
    if(stamped_leg) {
      stamped_leg_height_sub_=create_subscription<sensor_msgs::msg::JointState>("/robot/leg_height_stamped",1,
        [this,ingest_height](sensor_msgs::msg::JointState::ConstSharedPtr msg) {
          const double stamp=rclcpp::Time(msg->header.stamp).seconds();const double age=now().seconds()-stamp;
          if(msg->header.frame_id!="base_link" || msg->name!=std::vector<std::string>{"leg_height"} ||
             msg->position.size()!=1 || age<-.05 || age>.3 || stamp<=latest_leg_height_time_)return;
          ingest_height(msg->position[0],stamp);
        });
    } else leg_height_sub_=create_subscription<std_msgs::msg::Float32>("/robot/leg_height",10,
        [this,ingest_height](std_msgs::msg::Float32::ConstSharedPtr msg){ingest_height(msg->data,now().seconds());});
    execution_frozen_pub_ = create_publisher<std_msgs::msg::Bool>("planning/go2_execution_frozen", 10);
    cmd_timer_ = create_wall_timer(std::chrono::milliseconds(10),
                                   std::bind(&ClosedLoopController::cmdCallback, this));
    last_update_time_ = now();
    RCLCPP_INFO(get_logger(), "Closed-loop controller ready");
  }

private:
  TerminalStop terminal_stop_;
  bool terminal_enabled_=false,have_task_goal_=false,terminal_reference_required_=false;
  bool task_reference_received_=false,task_completed_sent_=false;
  int64_t task_id_=-1;
  double task_reference_time_=-1.;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr task_reference_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr task_completed_pub_;
  Eigen::Vector2d task_goal_=Eigen::Vector2d::Zero();
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr task_goal_sub_;
  SpatialTracker spatial_tracker_;
  bool spatial_active_=false;
  double measured_forward_speed_=0.,measured_yaw_rate_=0.;
  std::string odom_frame_;
  HeightSafety static_safety_;
  double static_map_time_=-1.,last_replan_request_=-1.,last_progress_time_=-1.;
  Eigen::Vector2d progress_anchor_=Eigen::Vector2d::Zero();
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr static_map_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr replan_request_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr execution_phase_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr tracking_metrics_pub_;
  double last_tracking_report_=-1.;
  static constexpr double kMaxVYawLimit = 1.0;

  void acceptTaskGoal(const geometry_msgs::msg::PoseStamped &m,bool authoritative) {
    if(m.header.frame_id!="world" || !std::isfinite(m.pose.position.x) || !std::isfinite(m.pose.position.y))return;
    const int64_t id=rclcpp::Time(m.header.stamp).nanoseconds();
    if(id<task_id_ || (id==task_id_ && task_completed_sent_))return;
    if(!authoritative && id==task_id_ && task_reference_received_)return;
    const Eigen::Vector2d goal(m.pose.position.x,m.pose.position.y);
    if(id!=task_id_) {
      terminal_stop_.reset();task_completed_sent_=false;task_reference_received_=false;task_id_=id;
    } else terminal_stop_.correctReference((goal-odom_pos_.head<2>()).norm(),(goal-task_goal_).norm());
    task_goal_=goal;have_task_goal_=true;
    if(authoritative){task_reference_time_=now().seconds();task_reference_received_=true;}
  }

  static double normalizeAngle(double angle)
  {
    while (angle > M_PI) angle -= 2.0 * M_PI;
    while (angle < -M_PI) angle += 2.0 * M_PI;
    return angle;
  }

  static Eigen::Vector2d clampNorm(const Eigen::Vector2d &value, double max_norm)
  {
    const double norm = value.norm();
    return (norm <= max_norm || norm < 1e-6) ? value : value / norm * max_norm;
  }

  double estimateDesiredYaw(double t_cur, const Eigen::Vector3d &pos_des) const
  {
    const double t_look = std::min(traj_duration_, t_cur + time_forward_);
    Eigen::Vector3d direction = traj_[0].evaluateDeBoorT(t_look) - pos_des;
    if (direction.head<2>().squaredNorm() < 1e-4)
      direction = traj_[1].evaluateDeBoorT(t_cur);
    return direction.head<2>().squaredNorm() < 1e-4
        ? odom_yaw_ : std::atan2(direction.y(), direction.x());
  }

  void publishStop(double yaw_rate = 0.0)
  {
    geometry_msgs::msg::Twist cmd;
    cmd.angular.z = std::clamp(yaw_rate, -max_vyaw_, max_vyaw_);
    cmd_vel_pub_->publish(cmd);
  }

  void publishLegHeight(double h)
  {
    if(!height_command_enabled_)return;
    std_msgs::msg::Float32 msg;
    msg.data = static_cast<float>(std::clamp(h, leg_height_min_, leg_height_max_));
    leg_height_pub_->publish(msg);
    last_height_cmd_ = msg.data;
  }

  // 入参为轨迹的 base_link 世界高度, 换算成五连杆腿高后下发
  void publishLegHeightFromBaseZ(double base_z)
  {
    publishLegHeight(base_z - (traj_ground_z_ + base_z_offset_));
  }

  void publishExecutionFrozen(bool frozen)
  {
    std_msgs::msg::Bool msg;
    msg.data = frozen;
    execution_frozen_pub_->publish(msg);
  }

  void bsplineCallback(const haven_planner_msgs::msg::Bspline::ConstSharedPtr msg)
  {
    if (msg->order != 3 || msg->pos_pts.size() < 6 ||
        msg->knots.size() != msg->pos_pts.size() + msg->order + 1 ||
        !std::all_of(msg->pos_pts.begin(),msg->pos_pts.end(),[](const auto &p) {
          return std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.z); }) ||
        !std::all_of(msg->knots.begin(),msg->knots.end(),[](double t){return std::isfinite(t);}) ||
        !std::is_sorted(msg->knots.begin(),msg->knots.end()) ||
        msg->knots[msg->pos_pts.size()]<=msg->knots[msg->order])
    {
      RCLCPP_WARN(get_logger(), "Ignoring invalid B-spline");
      return;
    }
    Eigen::MatrixXd points(3, msg->pos_pts.size());
    for (size_t i = 0; i < msg->pos_pts.size(); ++i)
      points.col(i) << msg->pos_pts[i].x, msg->pos_pts[i].y, msg->pos_pts[i].z;
    Eigen::VectorXd knots(msg->knots.size());
    for (size_t i = 0; i < msg->knots.size(); ++i) knots(i) = msg->knots[i];
    UniformBspline position(points, msg->order, 0.1);
    position.setKnot(knots);
    traj_ = {position, position.getDerivative()};
    traj_.push_back(traj_[1].getDerivative());
    traj_duration_ = traj_[0].getTimeSum();
    const bool was_spatial=spatial_active_;
    spatial_active_=useSpatialTrajectoryTracking(
        get_parameter("static_spatial_tracking").as_bool(),
        get_parameter("frs_spatial_tracking").as_bool(),height_safety_enabled_,
        get_parameter("height_spatial_tracking").as_bool(),dynamic_mode_!="off",max_vy_,
        points.row(2).maxCoeff()-points.row(2).minCoeff());
    if(spatial_active_) {
      if(!was_spatial) spatial_tracker_.v=std::clamp(measured_forward_speed_,0.,max_vx_);
      std::vector<SpatialSample> points;
      double arc=0.;
      for(double t=0;t<traj_duration_+.04;t+=.04) {
        const double time=std::min(t,traj_duration_);
        const Eigen::Vector3d p=traj_[0].evaluateDeBoorT(time);
        if(!points.empty()) arc+=(p-points.back().p).head<2>().norm();
        points.push_back({p,time,arc,0.});
      }
      // Geometric curvature avoids singular derivatives at repeated end controls.
      for(size_t i=1;i+1<points.size();++i) {
        size_t a=i,b=i;
        while(a>0 && points[i].arc-points[a].arc<.06)--a;
        while(b+1<points.size() && points[b].arc-points[i].arc<.06)++b;
        const Eigen::Vector2d u=(points[i].p-points[a].p).head<2>();
        const Eigen::Vector2d z=(points[b].p-points[i].p).head<2>();
        const double length=.5*(u.norm()+z.norm());
        if(u.norm()>1e-5 && z.norm()>1e-5)
          points[i].curvature=std::atan2(u.x()*z.y()-u.y()*z.x(),u.dot(z))/length;
      }
      // Angular acceleration couples speed to the spatial curvature gradient.
      for(size_t i=0;i<points.size();++i) {
        size_t a=i,b=i;
        while(a>0 && points[i].arc-points[a].arc<.10)--a;
        while(b+1<points.size() && points[b].arc-points[i].arc<.10)++b;
        const double span=points[b].arc-points[a].arc;
        if(span>.02) points[i].curvature_rate=(points[b].curvature-points[a].curvature)/span;
      }
      if(arc<.01) spatial_tracker_.v=spatial_tracker_.w=0.;
      spatial_tracker_.setPath(std::move(points));
      progress_anchor_=odom_pos_.head<2>();last_progress_time_=now().seconds();
    }
    traj_id_ = msg->traj_id;
    if (have_odom_ && latest_leg_height_ > 0.0 && (now().seconds() - latest_leg_height_time_) < 0.5) {
      traj_ground_z_ = odom_pos_.z() - (latest_leg_height_ + base_z_offset_);
      safety_.ground=traj_ground_z_;
    } else
      traj_ground_z_ = static_safety_.ground;
    exec_time_ = 0.0;
    last_update_time_ = now();
    receive_traj_ = true;
    RCLCPP_INFO(get_logger(), "Received trajectory %lld, duration %.3fs",
                static_cast<long long>(traj_id_), traj_duration_);
  }

  void odomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr msg)
  {
    const auto stamp=rclcpp::Time(msg->header.stamp);
    const double age=(now()-stamp).seconds();
    if((!expected_odom_frame_.empty() && msg->header.frame_id!=expected_odom_frame_) ||
       stamp.nanoseconds()<=0 || age<-.05 || age>data_timeout_) {have_odom_=false;return;}
    if(have_odom_ && stamp<=odom_time_)return;
    odom_pos_ << msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z;
    odom_yaw_ = tf2::getYaw(msg->pose.pose.orientation);
    measured_forward_speed_=msg->twist.twist.linear.x;
    if(get_parameter("odom_twist_in_world").as_bool())
      measured_forward_speed_=std::cos(odom_yaw_)*msg->twist.twist.linear.x+
          std::sin(odom_yaw_)*msg->twist.twist.linear.y;
    measured_yaw_rate_=msg->twist.twist.angular.z;odom_frame_=msg->header.frame_id;
    if (!odom_pos_.allFinite() || !std::isfinite(odom_yaw_) ||
        !std::isfinite(measured_forward_speed_) || !std::isfinite(measured_yaw_rate_)) { have_odom_=false; return; }
    if (!have_odom_ && !height_reference_initialized_)
      last_height_cmd_ = (latest_leg_height_ > 0.0)
          ? std::clamp(latest_leg_height_, leg_height_min_, leg_height_max_)
          : std::clamp(leg_height_default_, leg_height_min_, leg_height_max_);
    have_odom_ = true;
    odom_time_=stamp;
  }

  double spatialCruise() const {
    double speed=std::min(max_vx_,get_parameter("static_cruise_speed").as_double());
    if(local_speed_required_) {
      const auto found=local_speed_limits_.find(traj_id_);
      speed=found==local_speed_limits_.end()?0.:std::min(speed,found->second);
    }
    return speed;
  }
  bool holdForLocalPlan() {
    if(!local_speed_required_ || !receive_traj_ || !have_odom_)return false;
    if(spatial_active_ && spatialCruise()>0)return false;
    RCLCPP_DEBUG_THROTTLE(get_logger(),*get_clock(),200,"Local speed hold id=%lld spatial=%d cap=%.3f cache=%zu",static_cast<long long>(traj_id_),spatial_active_,spatialCruise(),local_speed_limits_.size());
    spatial_tracker_.v=spatial_tracker_.w=0.;last_update_time_=now();
    publishStop();publishExecutionFrozen(true);
    publishLegHeight(last_height_cmd_);reportState("WAIT_LOCAL_PLAN");return true;
  }
  void legacyCmdCallback()
  {
    if (!receive_traj_ || !have_odom_)
    {
      if(spatial_active_) spatial_tracker_.v=spatial_tracker_.w=0.;
      publishExecutionFrozen(false);
      publishStop();
      publishLegHeight(last_height_cmd_);
      return;
    }
    if(holdForLocalPlan())return;
    const auto current_time = now();
    double dt = (current_time - last_update_time_).seconds();
    if (dt < 0.0 || dt > 0.2) dt = 0.0;
    if(spatial_active_) {
      if((current_time-odom_time_).seconds()>data_timeout_ || current_time.seconds()-static_map_time_>data_timeout_) {
        RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,
            "Static tracker waiting: odom age %.3f s, occupancy age %.3f s",
            (current_time-odom_time_).seconds(),current_time.seconds()-static_map_time_);
        spatial_tracker_.v=spatial_tracker_.w=0.;publishStop();
        std_msgs::msg::Float64MultiArray phase;
        phase.data={static_cast<double>(traj_id_),exec_time_,0.,get_parameter("static_acceleration_limit").as_double()};
        execution_phase_pub_->publish(phase);publishExecutionFrozen(true);
        last_update_time_=current_time;return;
      }
      const auto begin=std::chrono::steady_clock::now();
      const auto previous=spatial_tracker_;
      auto result=spatial_tracker_.step(odom_pos_.head<2>(),odom_yaw_,dt,
          spatialCruise(),max_vyaw_,get_parameter("static_acceleration_limit").as_double(),finish_dist_);
      auto safe=[&](double v,double w) {
        return brakingMotionFree(odom_pos_,odom_yaw_,v,w,measured_forward_speed_,measured_yaw_rate_,
          get_parameter("static_acceleration_limit").as_double(),
          [this](const Eigen::Vector3d &p,double yaw){return p.z()<=static_safety_.maxBaseHeight(p,yaw);});
      };
      bool feasible=safe(result.v,result.w);const bool nominal_safe=feasible;
      double selected_lookahead=1.;
      for(double scale:{.5,.25}) {
        if(feasible)break;
        spatial_tracker_=previous;selected_lookahead=scale;
        result=spatial_tracker_.step(odom_pos_.head<2>(),odom_yaw_,dt,
          spatialCruise(),max_vyaw_,
          get_parameter("static_acceleration_limit").as_double(),finish_dist_,scale);
        feasible=safe(result.v,result.w);
      }
      if(!feasible) for(double scale:{.75,.5,.25,0.}) {
        if(safe(result.v*scale,result.w)){result.v*=scale;feasible=true;break;}
      }
      if(!feasible){result.v=0.;result.w=0.;}
      spatial_tracker_.v=result.v;spatial_tracker_.w=result.w;
      if((odom_pos_.head<2>()-progress_anchor_).norm()>.08) {
        progress_anchor_=odom_pos_.head<2>();last_progress_time_=current_time.seconds();
      }
      const bool stalled=current_time.seconds()-last_progress_time_>
          get_parameter("static_progress_timeout").as_double() && result.remaining>.3;
      if((stalled || !feasible || result.error>.2 || (!nominal_safe && result.v<.01 && std::abs(result.w)<.1 && result.remaining>.3)) &&
         current_time.seconds()-last_replan_request_>.5){
        std_msgs::msg::Bool request;request.data=true;replan_request_pub_->publish(request);
        last_replan_request_=current_time.seconds();
      }
      exec_time_=result.phase;last_update_time_=current_time;
      geometry_msgs::msg::Twist command;command.linear.x=result.v;command.angular.z=result.w;
      cmd_vel_pub_->publish(command);
      // Geometric progress and the planner clock must agree for collision checking.
      publishExecutionFrozen(false);
      std_msgs::msg::Float64MultiArray phase;phase.data={static_cast<double>(traj_id_),exec_time_,std::max(result.v,measured_forward_speed_),
        get_parameter("static_acceleration_limit").as_double()};
      execution_phase_pub_->publish(phase);
      publishLegHeightFromBaseZ(traj_[0].evaluateDeBoorT(exec_time_).z());
      if(current_time.seconds()-last_tracking_report_>.2) {
        std_msgs::msg::String report;std::ostringstream data;
        data<<"v="<<result.v<<",w="<<result.w<<",error="<<result.error
            <<",yaw_error="<<result.yaw_error<<",remaining="<<result.remaining
            <<",stalled="<<stalled<<",aligning="<<spatial_tracker_.aligning<<",guard_limited="<<(!nominal_safe)<<",lookahead_scale="<<selected_lookahead<<",command_safe="<<feasible
            <<",control_ms="<<std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();
        report.data=data.str();tracking_metrics_pub_->publish(report);last_tracking_report_=current_time.seconds();
      }
      return;
    }
    const double t_eval = std::min(exec_time_, traj_duration_);
    Eigen::Vector3d pos_des = traj_[0].evaluateDeBoorT(t_eval);
    double yaw_error = normalizeAngle(estimateDesiredYaw(t_eval, pos_des) - odom_yaw_);
    double yaw_feedforward = 0.0;
    double corrected_speed = 0.0;
    const bool lateral_feedback=get_parameter("static_lateral_feedback").as_bool();
    if (lateral_feedback) {
      const Eigen::Vector3d velocity=traj_[1].evaluateDeBoorT(t_eval);
      const Eigen::Vector3d acceleration=traj_[2].evaluateDeBoorT(t_eval);
      Eigen::Vector2d tangent=velocity.head<2>();
      if(tangent.norm()<0.02) {
        for(double ahead=.1;ahead<=4.;ahead+=.1) {
          tangent=(traj_[0].evaluateDeBoorT(std::min(t_eval+ahead,traj_duration_))-pos_des).head<2>();
          if(tangent.norm()>=.08) break;
        }
      }
      const auto tracking=forwardHeadingCommand(tangent,(pos_des-odom_pos_).head<2>(),
          velocity.head<2>().norm(),kp_pos_,max_vx_,odom_yaw_);
      yaw_error=normalizeAngle(tracking.yaw-odom_yaw_);
      corrected_speed=tracking.speed*std::max(0.0,std::cos(yaw_error));
      if(velocity.head<2>().squaredNorm()>.0025)
        yaw_feedforward=(velocity.x()*acceleration.y()-velocity.y()*acceleration.x())/
                         velocity.head<2>().squaredNorm();
    }
    const double yaw_command = std::clamp(yaw_feedforward+kp_yaw_*yaw_error, -max_vyaw_, max_vyaw_);
    if (std::abs(yaw_error) > heading_error_threshold_)
    {
      publishExecutionFrozen(true);
      publishStop(yaw_command);
      publishLegHeightFromBaseZ(pos_des.z());
      last_update_time_ = current_time;
      return;
    }

    publishExecutionFrozen(false);
    exec_time_ = std::min(traj_duration_, exec_time_ + dt);
    last_update_time_ = current_time;
    pos_des = traj_[0].evaluateDeBoorT(exec_time_);
    const Eigen::Vector3d vel_des = traj_[1].evaluateDeBoorT(exec_time_);
    const Eigen::Vector2d pos_error(pos_des.x() - odom_pos_.x(), pos_des.y() - odom_pos_.y());
    const Eigen::Vector2d vel_world = clampNorm(
        Eigen::Vector2d(vel_des.x(), vel_des.y()) + kp_pos_ * pos_error,
        std::max(max_vx_, max_vy_));
    const double c = std::cos(odom_yaw_);
    const double s = std::sin(odom_yaw_);
    geometry_msgs::msg::Twist command;
    command.linear.x = lateral_feedback ? corrected_speed :
        std::clamp(c * vel_world.x() + s * vel_world.y(), -max_vx_, max_vx_);
    command.linear.y = std::clamp(-s * vel_world.x() + c * vel_world.y(), -max_vy_, max_vy_);
    command.angular.z = yaw_command;
    if (exec_time_ >= traj_duration_ && pos_error.norm() < finish_dist_)
      command = geometry_msgs::msg::Twist();
    cmd_vel_pub_->publish(command);
    publishLegHeightFromBaseZ(pos_des.z());
  }

  void reportState(const std::string &state) {
    std_msgs::msg::String msg; msg.data=state; state_pub_->publish(msg);
  }

  bool executeJointRollout()
  {
    const double time=now().seconds();auto found=joint_packets_.find(traj_id_);
    auto hold=[&](const std::string& state){
      joint_executing_=false;joint_v_=joint_w_=0.;last_update_time_=now();
      publishStop();publishExecutionFrozen(true);reportState(state);
      publishLegHeight(last_height_cmd_);
    };
    if(!receive_traj_){hold("IDLE");return true;}
    if(found==joint_packets_.end()){hold("WAIT_JOINT_PLAN");return true;}
    const auto& packet=found->second;
    // Completion must publish the same phase feedback as normal execution.
    // Otherwise the FSM suppresses replans near goal while waiting forever for
    // an end phase, and the expiring sequence masks GOAL_REACHED.
    if(spatial_active_ && !height_safety_enabled_ && have_odom_ && time-odom_time_.seconds()<=data_timeout_ &&
       (odom_pos_.head<2>()-traj_[0].evaluateDeBoorT(traj_duration_).head<2>()).norm()<finish_dist_){
      exec_time_=traj_duration_;hold("GOAL_REACHED");publishExecutionFrozen(false);
      std_msgs::msg::Float64MultiArray phase;phase.data={double(traj_id_),exec_time_,0.,get_parameter("static_acceleration_limit").as_double()};
      execution_phase_pub_->publish(phase);return true;
    }
    if(time-packet.stamp>.75 || packet.stamp>time+.05){hold("WAIT_JOINT_PLAN");return true;}
    // An explicit inactive packet delegates empty scenes and nonplanar height
    // references to the existing tracker. It never authorises stale perception.
    if(!packet.active){joint_executing_=false;return false;}
    const double age=time-packet.stamp;
    if(!have_odom_ || time-odom_time_.seconds()>data_timeout_){hold("WAIT_ODOM");return true;}
    if(odom_frame_!="world" || !spatial_active_ || height_safety_enabled_){hold("JOINT_UNSUPPORTED_CONFIG");return true;}
    if(time-static_map_time_>data_timeout_ || (prior_required_ && (prior_applied_stamp_<0 || time-prior_applied_stamp_>.8))){hold("WAIT_MAP");return true;}
    if(!obstacle_tracks_.fresh(time)){hold("WAIT_TRACK");return true;}
    if(age<-.05 || age>.75 || !packet.feasible || packet.controls.empty()){
      hold(packet.feasible?"WAIT_JOINT_PLAN":"JOINT_NO_SAFE_SEQUENCE");return true;
    }
    const auto begin=std::chrono::steady_clock::now();
    const auto views=obstacle_tracks_.bank.views(time);
    const double acc=get_parameter("static_acceleration_limit").as_double();
    double dt=std::clamp(time-last_update_time_.seconds(),0.,.05);last_update_time_=now();
    if(!joint_executing_){joint_v_=std::clamp(measured_forward_speed_,0.,max_vx_);joint_w_=std::clamp(measured_yaw_rate_,-max_vyaw_,max_vyaw_);joint_executing_=true;}
    const auto control=[&](double t){return packet.controls[std::min(size_t(std::max(0.,t)/packet.step),packet.controls.size()-1)];};
    auto target=control(age);
    const Eigen::Vector2d local_goal=traj_[0].evaluateDeBoorT(traj_duration_).head<2>();
    target.v=std::min(target.v,std::sqrt(2*dynamic_braking_*std::max(0.,(local_goal-odom_pos_.head<2>()).norm()-.06)));
    if(age<.05){target.v=joint_v_;target.w=joint_w_;}
    double v=joint_v_+std::clamp(target.v-joint_v_,-dynamic_braking_*dt,acc*dt);
    double w=joint_w_+std::clamp(target.w-joint_w_,-2.*dt,2.*dt);
    // Recheck the selected moving prefix with the newest observations. Do not
    // multiply it by an old path's timing scale, which can erase an escape.
    Eigen::Vector3d p=odom_pos_;double angle=odom_yaw_,pv=std::max(0.,measured_forward_speed_),pw=measured_yaw_rate_;
    bool safe=true;double gap=100.;std::vector<Eigen::Vector2d> prefix;
    for(double t=0;t<=.600001;t+=.05){
      prefix.push_back(p.head<2>());
      for(const auto& tr:views){const double g=jointHardGap(tr,t,p.head<2>(),.6);gap=std::min(gap,g);if(g<0)safe=false;}
      if(p.z()>static_safety_.maxBaseHeight(p,angle))safe=false;
      if(!safe)break;
      auto u=control(age+t);
      u.v=std::min(u.v,std::sqrt(2*dynamic_braking_*std::max(0.,(local_goal-p.head<2>()).norm()-.06)));
      if(age+t>=.05){pv+=std::clamp(u.v-pv,-dynamic_braking_*.05,acc*.05);pw+=std::clamp(u.w-pw,-.1,.1);}
      p.x()+=pv*.05*std::cos(angle+.025*pw);p.y()+=pv*.05*std::sin(angle+.025*pw);angle+=pw*.05;
    }
    safe=safe && brakingMotionFree(odom_pos_,odom_yaw_,v,w,measured_forward_speed_,measured_yaw_rate_,acc,
      [this,&views](const Eigen::Vector3d& q,double yaw){
        if(q.z()>static_safety_.maxBaseHeight(q,yaw))return false;
        for(const auto& tr:views)if(tr.track->unknown && jointHardGap(tr,0.,q.head<2>(),0.)<0)return false;
        return true;
      });
    if(!safe){v=w=0.;joint_executing_=false;}
    joint_v_=v;joint_w_=w;spatial_tracker_.v=v;spatial_tracker_.w=w;
    auto progress=spatial_tracker_.step(odom_pos_.head<2>(),odom_yaw_,0.,max_vx_,max_vyaw_,acc,finish_dist_);
    spatial_tracker_.v=v;spatial_tracker_.w=w;exec_time_=progress.phase;
    geometry_msgs::msg::Twist cmd;cmd.linear.x=v;cmd.angular.z=w;cmd_vel_pub_->publish(cmd);
    publishExecutionFrozen(!safe);reportState(safe?"JOINT_ROLLOUT":"JOINT_SAFETY_HOLD");
    std_msgs::msg::Float64MultiArray phase;phase.data={double(traj_id_),exec_time_,std::max(v,measured_forward_speed_),acc};execution_phase_pub_->publish(phase);
    publishLegHeight(last_height_cmd_);
    if(!safe && time-last_replan_request_>.2){std_msgs::msg::Bool request;request.data=true;replan_request_pub_->publish(request);last_replan_request_=time;}
    if(time-last_dynamic_log_>=.099){
      last_dynamic_log_=time;std::ostringstream out;out.precision(17);
      out<<"{\"stamp\":"<<time<<",\"mode\":\"frs\",\"joint_rollout\":true,\"plan_id\":"<<packet.id
        <<",\"plan_age\":"<<age<<",\"scale\":1,\"stale\":false,\"feasible\":"<<(safe?"true":"false")
        <<",\"shield\":"<<(!safe?"true":"false")<<",\"track_count\":"<<views.size()
        <<",\"decision_ms\":"<<std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count()
        <<",\"nominal_clearance\":"<<gap<<",\"chosen_clearance\":"<<gap<<",\"before_v\":"<<measured_forward_speed_
        <<",\"v\":"<<v<<",\"w\":"<<w<<",\"x\":"<<odom_pos_.x()<<",\"y\":"<<odom_pos_.y()<<",\"nominal_obstacle\":\"\",\"tracks\":[";
      bool first=true;for(const auto& tr:views){if(tr.track->unknown)continue;if(!first)out<<",";first=false;
        out<<"{\"id\":\""<<tr.id<<"\",\"boxes\":[";
        for(int k=0;k<=6;++k){const double t=.5*k;const auto b=tr.track->predict(tr.age+t,"frs");if(k)out<<",";out<<"["<<t<<","<<b.center.x()<<","<<b.center.y()<<","<<b.half.x()<<","<<b.half.y()<<"]";}out<<"]}";
      }
      out<<"],\"nominal_path\":[],\"chosen_path\":[";for(size_t i=0;i<prefix.size();++i){if(i)out<<",";out<<"["<<prefix[i].x()<<","<<prefix[i].y()<<"]";}out<<"]}";
      std_msgs::msg::String message;message.data=out.str();dynamic_log_->publish(message);
    }
    return true;
  }

  void cmdCallback()
  {
    if(joint_rollout_required_ && executeJointRollout())return;
    if(holdForLocalPlan())return;
    if (!height_safety_enabled_ && dynamic_mode_=="off") { legacyCmdCallback(); return; }
    // A fresh complete empty snapshot authorizes the proven static tracker,
    // never a missing packet or an unresolved/predicted target.
    if(spatial_active_ && !height_safety_enabled_ && dynamic_input_=="array" &&
        (!prior_required_ || (prior_applied_stamp_>=0 && now().seconds()-prior_applied_stamp_<.8)) &&
        obstacle_tracks_.fresh(now().seconds()) && obstacle_tracks_.bank.tracks.empty()) {
      if(now().seconds()-last_dynamic_log_>=.099) {
        last_dynamic_log_=now().seconds();
        std::ostringstream out;out.precision(17);
        out<<"{\"stamp\":"<<now().seconds()<<",\"mode\":\""<<dynamic_mode_
           <<"\",\"scale\":1,\"stale\":0,\"feasible\":1,\"shield\":0,\"track_count\":0,"
           <<"\"decision_ms\":0,\"nominal_clearance\":0,\"chosen_clearance\":0,\"spatial_tracking\":1,\"empty_fallback\":1,"
           <<"\"soft_constraint\":"<<dynamic_soft_<<",\"frs_weight\":"<<dynamic_weight_<<",\"horizon\":"<<dynamic_horizon_
           <<",\"before_v\":"<<spatial_tracker_.v<<",\"v\":"<<spatial_tracker_.v<<",\"x\":"<<odom_pos_.x()<<",\"y\":"<<odom_pos_.y()
           <<",\"nominal_obstacle\":\"\",\"boxes\":[],\"tracks\":[],\"nominal_path\":[],\"chosen_path\":[]}";
        std_msgs::msg::String message;message.data=out.str();dynamic_log_->publish(message);
      }
      active_escape_.reset();
      legacyCmdCallback();
      if(!have_odom_ || (now()-odom_time_).seconds()>data_timeout_) reportState("WAIT_ODOM");
      else if(now().seconds()-static_map_time_>data_timeout_) reportState("WAIT_MAP");
      else if(exec_time_>=traj_duration_ && std::abs(spatial_tracker_.v)<.02) reportState("GOAL_REACHED");
      else reportState(spatial_tracker_.aligning?"ALIGNING":"TRACKING");
      return;
    }
    const auto current=now();
    double dt=(current-last_update_time_).seconds();
    last_update_time_=current;
    dt=std::clamp(dt,0.0,0.05);
    auto hold = [&](const std::string &state) {
      height_goal_settled_=false;
      active_escape_.reset();
      spatial_tracker_.v=spatial_tracker_.w=0.;
      publishStop(); publishExecutionFrozen(true);
      // Hold the last commanded posture: never stand up blindly on a timeout.
      publishLegHeight(last_height_cmd_); reportState(state);
    };
    if (!have_odom_ || (current-odom_time_).seconds()>data_timeout_) { hold("WAIT_ODOM"); return; }
    if(require_leg_feedback_ && (latest_leg_height_<=0. || current.seconds()-latest_leg_height_time_>.5)) {
      hold("WAIT_LEG_FEEDBACK");return;
    }
    if (height_safety_enabled_ && (!have_map_ || !have_cloud_ ||
        (current-map_time_).seconds()>data_timeout_ || (current-cloud_time_).seconds()>data_timeout_)) {
      hold("WAIT_MAP"); return;
    }
    if(prior_required_ && (prior_applied_stamp_<0 || current.seconds()-prior_applied_stamp_>.8)) {
      hold("WAIT_STATIC_PRIOR");return;
    }
    if(terminal_enabled_ && terminal_reference_required_ && have_task_goal_ && !task_completed_sent_ &&
       (!task_reference_received_ || current.seconds()-task_reference_time_>.8)) {hold("WAIT_GOAL_REFERENCE");return;}
    if (no_path_ && !task_completed_sent_) { hold("NO_PATH"); return; }
    if (!receive_traj_) {
      // Preserve the captured reference, not the load-deflected measurement.
      // Replacing the command by FK on every tick integrates servo sag into a crouch.
      hold("IDLE");
      return;
    }

    SpatialCommand spatial;
    const double spatial_vmax=spatialCruise();
    const double spatial_acc=get_parameter("static_acceleration_limit").as_double();
    if(spatial_active_) {
      if(!height_safety_enabled_ && current.seconds()-static_map_time_>data_timeout_) {hold("WAIT_MAP");return;}
      const bool near_task=terminal_enabled_ && have_task_goal_ && height_safety_enabled_ &&
          (task_goal_-odom_pos_.head<2>()).norm()<.6;
      // The path tracker must not stop outside the task capture radius.
      const double tracking_finish=near_task?std::min(finish_dist_,terminal_stop_.capture_radius):finish_dist_;
      spatial=spatial_tracker_.step(odom_pos_.head<2>(),odom_yaw_,dt,spatial_vmax,max_vyaw_,spatial_acc,tracking_finish);
      exec_time_=spatial.phase;
    }
    const double t=std::min(exec_time_,traj_duration_);
    const Eigen::Vector3d desired=traj_[0].evaluateDeBoorT(t);
    const Eigen::Vector3d feedforward=traj_[1].evaluateDeBoorT(t);
    const Eigen::Vector2d error=desired.head<2>()-odom_pos_.head<2>();
    // Steer towards tracking correction as well as the tangent: a differential
    // drive cannot execute the lateral velocity discarded by max_vy=0.
    const Eigen::Vector2d velocity=feedforward.head<2>()+kp_pos_*error;
    double yaw_error=normalizeAngle(estimateDesiredYaw(t,desired)-odom_yaw_);
    if (velocity.norm()>0.02) yaw_error=normalizeAngle(std::atan2(velocity.y(),velocity.x())-odom_yaw_);
    double w=std::clamp(kp_yaw_*yaw_error,-max_vyaw_,max_vyaw_);
    double v=std::clamp(velocity.norm()*std::max(0.0,std::cos(yaw_error)),0.0,max_vx_);
    if (stable_heading_) {
      // A spatially meaningful forward secant survives vertical-only spline
      // segments and near-zero derivatives at replan boundaries.
      Eigen::Vector2d tangent=Eigen::Vector2d::Zero();
      for (double ahead=0.1;ahead<=4.0;ahead+=0.1) {
        tangent=(traj_[0].evaluateDeBoorT(std::min(t+ahead,traj_duration_))-desired).head<2>();
        if (tangent.norm()>=0.08) break;
      }
      if (tangent.norm()<0.005) {
        tangent=feedforward.head<2>();
        if (tangent.norm()<0.005) tangent=Eigen::Vector2d(std::cos(odom_yaw_),std::sin(odom_yaw_));
      }
      const auto tracking=forwardHeadingCommand(tangent,error,feedforward.head<2>().norm(),
                                                kp_pos_,max_vx_,odom_yaw_);
      yaw_error=normalizeAngle(tracking.yaw-odom_yaw_);
      w=std::clamp(kp_yaw_*yaw_error,-max_vyaw_,max_vyaw_);
      v=tracking.speed*std::max(0.0,std::cos(yaw_error));
    }
    if(spatial_active_) {v=spatial.v;w=spatial.w;yaw_error=spatial.yaw_error;}
    bool frozen=false;
    if (!spatial_active_ && std::abs(yaw_error)>heading_error_threshold_) { v=0; frozen=true; }
    if (!spatial_active_ && error.norm()>0.12) frozen=true;

    const bool terminal_active=terminal_enabled_ && have_task_goal_ && height_safety_enabled_;
    TerminalStopDecision terminal{max_vx_,false,false};
    if(terminal_active) {
      terminal=terminal_stop_.step(current.seconds(),(task_goal_-odom_pos_.head<2>()).norm(),measured_forward_speed_,measured_yaw_rate_,height_goal_settled_);
      if(terminal.reacquire) {
        std_msgs::msg::Bool request;request.data=true;replan_request_pub_->publish(request);
        last_replan_request_=current.seconds();
        RCLCPP_WARN(get_logger(),"Incomplete goal braking invalidated by sustained pose correction; request measured-state replan");
      }
      if(v>terminal.speed_cap && v>1e-6){w*=terminal.speed_cap/v;v=terminal.speed_cap;}
      if(terminal.braking){v=w=0.;frozen=true;}
    }
    double target_z=(terminal_active && terminal.braking)?traj_[0].evaluateDeBoorT(traj_duration_).z():desired.z();
    // Lower before the leading body edge reaches the lintel. Do not restore
    // height until the *trailing* edge has left it (current footprint cap).
    for(double ahead=0.1;!(terminal_active && terminal.braking) && ahead<=1.0;ahead+=0.1)
      target_z=std::min(target_z,traj_[0].evaluateDeBoorT(std::min(t+ahead,traj_duration_)).z());
    // Desired spline Z was generated with a ground-reference snapshot. Preserve
    // its physical leg-height target when the current VIO/FK floor reference
    // moves; do not overwrite VIO pose, and always check the measured body pose.
    double current_ground=traj_ground_z_;
    if(latest_leg_height_>0. && current.seconds()-latest_leg_height_time_<.5)
      current_ground=odom_pos_.z()-(latest_leg_height_+base_z_offset_);
    const HeightCommandReference height_reference{traj_ground_z_,current_ground,base_z_offset_};
    target_z=height_reference.rebaseWorldTarget(target_z);
    const double z_off=height_reference.currentOffset();
    safety_.ground=current_ground;
    if (height_safety_enabled_) {
      double cap=safety_.sweptMaxBaseHeight(odom_pos_,odom_yaw_,v,w,0.6);
      if (cap<leg_height_min_+z_off) {
        v=0; frozen=true;
        cap=safety_.sweptMaxBaseHeight(odom_pos_,odom_yaw_,0,w,0.6);
        if (cap<odom_pos_.z()) { hold("BLOCKED"); return; }
      }
      target_z=std::min(target_z,cap-0.005);
    }
    target_z=std::clamp(target_z,leg_height_min_+z_off,leg_height_max_+z_off);
    const double target_h=target_z-z_off;
    const double h=last_height_cmd_+std::clamp(target_h-last_height_cmd_,-height_rate_*dt,height_rate_*dt);
    publishLegHeight(h);
    // Planar braking does not forbid a separately collision-checked posture
    // recovery. Complete the task only after both motion and posture settle.
    height_goal_settled_=latest_leg_height_>0. && current.seconds()-latest_leg_height_time_<.5 &&
        std::abs(latest_leg_height_-target_h)<=height_tolerance_ && std::abs(h-target_h)<=height_tolerance_;
    std::string state=frozen ? "ALIGNING" : "TRACKING";
    if (stable_heading_) {
      if (odom_pos_.z()>target_z+height_tolerance_) lowering_=true;
      if (odom_pos_.z()<=target_z+0.003) lowering_=false;
    }
    if (odom_pos_.z()>target_z+height_tolerance_ || (stable_heading_ && lowering_)) {
      v=0; w=0; frozen=true; state="LOWERING";
    }
    if (height_safety_enabled_) {
      // Final check at measured height; lowering the command is not proof that
      // the physical body has reached that height yet.
      if (safety_.sweptMaxBaseHeight(odom_pos_,odom_yaw_,v,w,0.3)<odom_pos_.z()) {
        v=0; w=0; frozen=true; state="LOWERING";
      }
    }
    const Eigen::Vector2d endpoint=traj_[0].evaluateDeBoorT(traj_duration_).head<2>();
    const bool terminal_capture=stable_heading_ &&
        (endpoint-odom_pos_.head<2>()).norm()<std::min(0.01,finish_dist_) &&
        (endpoint-desired.head<2>()).norm()<0.03;
    if (!terminal_active && ((t>=traj_duration_ && error.norm()<finish_dist_) || terminal_capture)) {
      v=0;w=0;state="GOAL_REACHED";
      if (terminal_capture) { exec_time_=traj_duration_; frozen=false; }
    }
    double progress_scale=1.0;
    bool dynamic_escape_active=false,dynamic_completion_allowed=true;
    if(dynamic_mode_!="off") {
      const auto tracks=(dynamic_input_=="array" ? obstacle_tracks_.bank : pedestrians_).views(current.seconds());
      const bool stale=dynamic_input_=="array" ? !obstacle_tracks_.fresh(current.seconds()) :
        !pedestrians_.fresh(current.seconds(),dynamic_min_tracks_);
      TimingDecision decision;
      const double before_v=v;
      const auto clock_start=std::chrono::steady_clock::now();
      std::array<std::vector<Eigen::Vector2d>,5> rollouts;
      if(spatial_active_ && !stale && !tracks.empty()) {
        for(size_t i=0;i<kTimingScales.size();++i) {
          auto tracker=spatial_tracker_;
          Eigen::Vector2d p=odom_pos_.head<2>();double yaw=odom_yaw_;
          double pv=std::max(0.,measured_forward_speed_),pw=measured_yaw_rate_;
          rollouts[i].push_back(p);
          const double scale=frozen?0.:kTimingScales[i];
          for(int k=1;k<=120;++k) {
            const double h=.05;
            if(k>2) {
              const auto command=limitSpatialRisk(tracker.step(p,yaw,h,spatial_vmax,max_vyaw_,spatial_acc,finish_dist_),scale,spatial_vmax);
              pv+=std::clamp(command.v-pv,-dynamic_braking_*h,spatial_acc*h);
              pw+=std::clamp(command.w-pw,-2.*h,2.*h);
              tracker.v=pv;tracker.w=pw;
            }
            p+=pv*h*Eigen::Vector2d(std::cos(yaw+.5*pw*h),std::sin(yaw+.5*pw*h));
            yaw+=pw*h;rollouts[i].push_back(p);
          }
        }
      }
      auto candidate=[&](double scale,double ahead) -> Eigen::Vector2d {
          if(spatial_active_ && !rollouts[0].empty()) {
            size_t index=0;while(index+1<kTimingScales.size() && std::abs(kTimingScales[index]-scale)>1e-6)++index;
            const double q=std::clamp(ahead/.05,0.,120.);
            const size_t k=std::min(size_t(q),rollouts[index].size()-2);
            return rollouts[index][k]+(q-k)*(rollouts[index][k+1]-rollouts[index][k]);
          }
          // Freeze candidate progression when height/alignment already requires a hold.
          const double advance=frozen ? 0.0 : scale*ahead;
          Eigen::Vector2d point=odom_pos_.head<2>()+
            (traj_[0].evaluateDeBoorT(std::min(t+advance,traj_duration_))-desired).head<2>();
          return point;
        };
      if(!stale) {
        const double hard_horizon=0.5+std::abs(before_v)/dynamic_braking_;
        decision=dynamic_soft_ ? chooseSoftTiming(tracks,dynamic_mode_,candidate,dynamic_horizon_,hard_horizon,dynamic_weight_)
          : chooseTiming(tracks,dynamic_mode_,candidate,0.83,dynamic_horizon_);
      }
      if(!stale && dynamic_input_=="array" && tracks.empty()) { decision.scale=1.; decision.feasible=true; }
      progress_scale=stale ? 0.0 : decision.scale;
      if(spatial_active_) {
        SpatialCommand command;command.v=v;command.w=w;
        command=limitSpatialRisk(command,progress_scale,spatial_vmax);
        v=command.v;w=command.w;
      } else {v*=progress_scale;w*=progress_scale;}
      if(progress_scale==0) { frozen=true; state=stale ? "WAIT_TRACK" : "DYNAMIC_WAIT"; }
      else if(progress_scale<1) state="DYNAMIC_SLOW";
      // Independent reactive layer, identical in all prediction modes. Count separately.
      const bool shield=std::any_of(tracks.begin(),tracks.end(),[&](const auto &view) {
        return view.age>=0 && view.age<=0.5 && view.track->predict(view.age,"cv").clearance(odom_pos_.head<2>(),
          view.track->collision_radius>0 ? view.track->collision_radius-0.05 : 0.78)<0;
      });
      dynamic_completion_allowed=!stale && !shield;
      if(shield) { v=0;w=0;frozen=true;progress_scale=0;state="DYNAMIC_SHIELD"; }
      // A fixed unknown region at the image border cannot gain free-space
      // evidence while both translation and yaw are locked. Reobserve it by
      // turning in place, only with fresh inputs and a collision-checked sweep.
      // This never deletes occupancy or advances the reference trajectory.
      if(height_safety_enabled_ && !stale && !shield && progress_scale==0 &&
         !tracks.empty() && std::all_of(tracks.begin(),tracks.end(),
             [](const auto& view){return view.track->unknown;})) {
        const auto closest=std::min_element(tracks.begin(),tracks.end(),[this](const auto& a,const auto& b){
          return (a.track->position-odom_pos_.head<2>()).squaredNorm()<
                 (b.track->position-odom_pos_.head<2>()).squaredNorm();
        });
        const Eigen::Vector2d direction=closest->track->position-odom_pos_.head<2>();
        const double view_error=normalizeAngle(std::atan2(direction.y(),direction.x())-odom_yaw_);
        const double turn=std::abs(view_error)>.08 ? std::clamp(kp_yaw_*view_error,-max_vyaw_,max_vyaw_) : 0.;
        if(turn!=0. && brakingMotionFree(odom_pos_,odom_yaw_,0.,turn,
             measured_forward_speed_,measured_yaw_rate_,spatial_acc,
             [this](const Eigen::Vector3d& p,double yaw){return p.z()<=safety_.maxBaseHeight(p,yaw);})) {
          v=0.;w=turn;frozen=true;state="OBSERVING_UNKNOWN";
        }
      }
      EscapeResult escape;
      if(!stale && spatial_active_ && state!="LOWERING" && state!="GOAL_REACHED") {
        escape=active_escape_.step(current.seconds(),dt,odom_pos_.head<2>(),odom_yaw_,
            measured_forward_speed_,measured_yaw_rate_,endpoint,tracks,dynamic_mode_,
            progress_scale<.999 || shield,!shield && decision.feasible && progress_scale>=.999,
            [this](const Eigen::Vector2d& xy,double yaw){
              Eigen::Vector3d p=odom_pos_;p.head<2>()=xy;
              return p.z()<=(height_safety_enabled_?safety_:static_safety_).maxBaseHeight(p,yaw);
            });
        if(escape.active) {
          dynamic_escape_active=true;
          v=escape.v;w=escape.w;frozen=true;progress_scale=0.;state="ESCAPING_DYNAMIC";
          if(current.seconds()-last_replan_request_>.5) {
            std_msgs::msg::Bool request;request.data=true;replan_request_pub_->publish(request);
            last_replan_request_=current.seconds();
          }
        }
      } else active_escape_.reset();
      const double elapsed=std::chrono::duration<double,std::milli>(
          std::chrono::steady_clock::now()-clock_start).count();
      if(current.seconds()-last_dynamic_log_>=0.099) {
        last_dynamic_log_=current.seconds();
        std::ostringstream out; out.precision(17);
        out<<"{\"stamp\":"<<current.seconds()<<",\"mode\":\""<<dynamic_mode_
           <<"\",\"scale\":"<<progress_scale<<",\"stale\":"<<stale
           <<",\"feasible\":"<<decision.feasible<<",\"shield\":"<<shield
           <<",\"nominal_clearance\":"<<decision.nominal_clearance
           <<",\"chosen_clearance\":"<<decision.chosen_clearance
           <<",\"decision_ms\":"<<elapsed<<",\"before_v\":"<<before_v
           <<",\"v\":"<<v<<",\"x\":"<<odom_pos_.x()<<",\"y\":"<<odom_pos_.y()
           <<",\"soft_constraint\":"<<dynamic_soft_<<",\"frs_weight\":"<<dynamic_weight_<<",\"horizon\":"<<dynamic_horizon_<<",\"track_count\":"<<tracks.size()<<",\"nominal_obstacle\":\""<<decision.nominal_obstacle<<"\"";
        out<<",\"escape_enabled\":"<<active_escape_.config.enabled
           <<",\"escape_active\":"<<escape.active<<",\"escape_triggered\":"<<escape.triggered
           <<",\"escape_feasible\":"<<escape.feasible<<",\"escape_reason\":\""<<escape.reason<<"\""
           <<",\"escape_candidates\":"<<escape.checked<<",\"escape_parked_clearance\":"<<escape.parked_clearance
           <<",\"escape_chosen_clearance\":"<<escape.chosen_clearance<<",\"w\":"<<w;
        out<<",\"escape_path\":[";
        for(size_t i=0;i<escape.path.size();++i) {if(i)out<<",";out<<"["<<escape.path[i].x()<<","<<escape.path[i].y()<<"]";}
        out<<"]";
        out<<",\"planned_speed_required\":"<<local_speed_required_<<",\"planned_speed_limit\":"<<spatialCruise();
        out<<",\"spatial_tracking\":"<<spatial_active_;
        std::vector<TrackView> moving_tracks,unknown_regions;
        for(const auto& view:tracks) (view.track->unknown ? unknown_regions : moving_tracks).push_back(view);
        out<<",\"moving_track_count\":"<<moving_tracks.size()<<",\"unknown_region_count\":"<<unknown_regions.size();
        auto boxes=[&](const TrackView &view) {
          out<<"[";
          for(int k=1;k<=30;++k) {
            const auto box=view.track->predict(std::max(0.0,view.age)+k*.1,dynamic_mode_);
            if(k>1) out<<",";
            out<<"["<<k*.1<<","<<box.center.x()<<","<<box.center.y()<<","<<box.half.x()<<","<<box.half.y()<<"]";
          }
          out<<"]";
        };
        // Legacy first-track field retained for single-pedestrian result readers.
        out<<",\"boxes\":"; if(moving_tracks.empty())out<<"[]";else boxes(moving_tracks.front());
        out<<",\"tracks\":[";
        for(size_t i=0;i<moving_tracks.size();++i) {
          if(i)out<<",";
          out<<"{\"id\":\""<<moving_tracks[i].id<<"\",\"age\":"<<moving_tracks[i].age<<",\"boxes\":";
          boxes(moving_tracks[i]);out<<"}";
        }
        out<<"]";
        out<<",\"unknown_regions\":[";
        for(size_t i=0;i<unknown_regions.size();++i) {
          const auto& u=unknown_regions[i];if(i)out<<",";
          out<<"{\"id\":\""<<u.id<<"\",\"x\":"<<u.track->position.x()<<",\"y\":"<<u.track->position.y()
             <<",\"radius\":"<<u.track->collision_radius<<"}";
        }
        out<<"]";
        for(const auto &name : {std::string("nominal_path"),std::string("chosen_path")}) {
          out<<",\""<<name<<"\":[";
          for(int k=0;k<=30;++k) {
            const double scale=name=="nominal_path" ? 1.0 : progress_scale;
            Eigen::Vector2d point=candidate(scale,k*.1);
            if(name=="chosen_path" && escape.active && !escape.path.empty())
              point=escape.path[std::min(static_cast<size_t>(k*2),escape.path.size()-1)];
            if(k)out<<",";
            out<<"["<<point.x()<<","<<point.y()<<"]";
          }
          out<<"]";
        }
        out<<"}"; std_msgs::msg::String msg;msg.data=out.str();dynamic_log_->publish(msg);
      }
    }
    if(spatial_active_) {
      const auto safe=[&](double speed,double turn) {
        return brakingMotionFree(odom_pos_,odom_yaw_,speed,turn,measured_forward_speed_,measured_yaw_rate_,spatial_acc,
          [this](const Eigen::Vector3d &p,double yaw){return p.z()<=(height_safety_enabled_?safety_:static_safety_).maxBaseHeight(p,yaw);});
      };
      if(!safe(v,w)) {v=0.;w=0.;frozen=true;state="STATIC_BLOCKED";}
      spatial_tracker_.v=v;spatial_tracker_.w=w;
      if((odom_pos_.head<2>()-progress_anchor_).norm()>.08 || frozen) {
        progress_anchor_=odom_pos_.head<2>();last_progress_time_=current.seconds();
      }
      if((spatial.error>.2 || state=="STATIC_BLOCKED" ||
          current.seconds()-last_progress_time_>get_parameter("static_progress_timeout").as_double()) &&
          spatial.remaining>.3 && current.seconds()-last_replan_request_>.5) {
        std_msgs::msg::Bool request;request.data=true;replan_request_pub_->publish(request);
        last_replan_request_=current.seconds();
      }
      std_msgs::msg::Float64MultiArray phase;
      phase.data={static_cast<double>(traj_id_),exec_time_,std::max(v,measured_forward_speed_),spatial_acc};
      if(!(terminal_active && terminal.braking))execution_phase_pub_->publish(phase);
    }
    if(terminal_active && terminal.braking && !dynamic_escape_active) {
      terminal.reached=terminal.reached && dynamic_completion_allowed;
      v=w=0.;spatial_tracker_.v=spatial_tracker_.w=0.;
      state=terminal.reached ? "GOAL_REACHED" : "GOAL_BRAKING";
      frozen=!terminal.reached;
      if(terminal.reached) {
        exec_time_=traj_duration_;
        if(!task_completed_sent_) {
          geometry_msgs::msg::PoseStamped done;done.header.frame_id="world";done.header.stamp=rclcpp::Time(task_id_);
          done.pose.position.x=odom_pos_.x();done.pose.position.y=odom_pos_.y();done.pose.position.z=odom_pos_.z();done.pose.orientation.w=1.;
          task_completed_pub_->publish(done);task_completed_sent_=true;
        }
      }
      else exec_time_=std::min(exec_time_,std::max(0.,traj_duration_-.001));
      std_msgs::msg::Float64MultiArray phase;
      phase.data={double(traj_id_),exec_time_,std::max(0.,measured_forward_speed_),spatial_acc};
      execution_phase_pub_->publish(phase);
    }
    if(current.seconds()-last_tracking_report_>=.099) {
      std::ostringstream log;log.precision(12);
      log<<"{\"stamp\":"<<current.seconds()<<",\"traj_id\":"<<traj_id_<<",\"task_id\":"<<task_id_
         <<",\"yaw_error\":"<<yaw_error<<",\"raw_w\":"<<spatial.raw_w<<",\"cmd_w\":"<<w<<",\"measured_w\":"<<measured_yaw_rate_
         <<",\"cmd_v\":"<<v<<",\"measured_v\":"<<measured_forward_speed_<<",\"path_error\":"<<spatial.error
         <<",\"goal_distance\":"<<(have_task_goal_?(task_goal_-odom_pos_.head<2>()).norm():-1.)
         <<",\"odom_x\":"<<odom_pos_.x()<<",\"odom_y\":"<<odom_pos_.y()<<",\"odom_yaw\":"<<odom_yaw_
         <<",\"carrot_x\":"<<spatial.carrot.x()<<",\"carrot_y\":"<<spatial.carrot.y()
         <<",\"carrot_extrapolated\":"<<spatial.extrapolated_carrot
         <<",\"spatial_index\":"<<spatial_tracker_.index<<",\"remaining\":"<<spatial.remaining
         <<",\"aligning\":"<<spatial_tracker_.aligning<<",\"phase\":"<<spatial.phase
         <<",\"current_ground\":"<<current_ground<<",\"trajectory_ground\":"<<traj_ground_z_<<",\"state\":\""<<state<<"\"}";
      std_msgs::msg::String m;m.data=log.str();tracking_metrics_pub_->publish(m);last_tracking_report_=current.seconds();
    }
    geometry_msgs::msg::Twist command;
    command.linear.x=v; command.angular.z=w;
    cmd_vel_pub_->publish(command);
    publishExecutionFrozen(frozen); reportState(state);
    if(!frozen && !spatial_active_) exec_time_=std::min(traj_duration_,exec_time_+dt*progress_scale);
  }

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr execution_frozen_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr leg_height_pub_;
  rclcpp::Subscription<haven_planner_msgs::msg::Bspline>::SharedPtr bspline_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr cmd_timer_;
  bool local_speed_required_{false};
  bool joint_rollout_required_{false},joint_executing_{false};
  double joint_v_{0},joint_w_{0};
  std::map<std::int64_t,JointRolloutPacket> joint_packets_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr joint_rollout_sub_;
  std::map<std::int64_t,double> local_speed_limits_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr local_speed_sub_;
  ActiveEscape active_escape_;
  HeightSafety safety_;
  FrsTracks pedestrians_;
  SnapshotTracks obstacle_tracks_;
  std::string dynamic_input_;
  rclcpp::Subscription<haven_planner_msgs::msg::DynamicObstacleArray>::SharedPtr obstacle_sub_;
  int dynamic_min_tracks_{1};
  std::string dynamic_mode_{"off"};
  double last_dynamic_log_{0};
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr pedestrian_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr dynamic_log_;
  bool no_path_{false},stable_heading_{true},lowering_{false};
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr planner_status_sub_;
  bool height_command_enabled_{true};
  bool height_safety_enabled_{false}, have_map_{false}, have_cloud_{false};
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr stamped_leg_height_sub_;
  bool require_leg_feedback_{false};
  std::string expected_odom_frame_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr observation_sub_;
  bool prior_required_{false};
  double prior_applied_stamp_{-1};
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr prior_applied_sub_;
  bool dynamic_soft_{false};
  double dynamic_weight_{2.0};
  double dynamic_safety_margin_{.20};
  double dynamic_horizon_{3.0};
  double height_rate_{0.08},height_tolerance_{0.008},data_timeout_{0.8},last_height_cmd_{0.25};
  rclcpp::Time odom_time_{0,0,RCL_ROS_TIME},map_time_{0,0,RCL_ROS_TIME},cloud_time_{0,0,RCL_ROS_TIME};
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr map_sub_,cloud_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr frs_marker_pub_;
  bool receive_traj_{false};
  bool have_odom_{false};
  std::vector<UniformBspline> traj_;
  double traj_duration_{0.0};
  std::int64_t traj_id_{0};
  Eigen::Vector3d odom_pos_{Eigen::Vector3d::Zero()};
  double odom_yaw_{0.0};
  double exec_time_{0.0};
  rclcpp::Time last_update_time_{0, 0, RCL_ROS_TIME};
  double time_forward_, heading_error_threshold_, kp_pos_, kp_yaw_;
  double max_vx_, max_vy_, max_vyaw_, finish_dist_;
  double dynamic_braking_{.3};
  double leg_height_min_, leg_height_max_, leg_height_default_;
  double base_z_offset_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr leg_height_sub_;
  bool height_reference_initialized_{false},height_goal_settled_{false};
  double latest_leg_height_{-1.0}, latest_leg_height_time_{-1.0}, traj_ground_z_{0.0};
};
}  // namespace haven_planner

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<haven_planner::ClosedLoopController>());
  rclcpp::shutdown();
  return 0;
}
