
#include <plan_manage/scan_replan_fsm.h>
#include <plan_manage/spatial_tracker.hpp>
#include <cmath>
#include <stdexcept>

namespace
{
  template <typename T>
  T load_parameter(rclcpp::Node *node, const std::string &name, const T &default_value)
  {
    if (!node->has_parameter(name)) node->declare_parameter<T>(name, default_value);
    return node->get_parameter(name).get_value<T>();
  }
} // namespace

namespace haven_planner
{

  void SCANReplanFSM::init(rclcpp::Node *node)
  {
    node_ = node;
    load_parameter<bool>(node_, "fsm.static_corridor_reuse", false);
    current_wp_ = 0;
    exec_state_ = FSM_EXEC_STATE::INIT;
    trigger_ = false;
    have_target_ = false;
    have_odom_ = false;
    have_new_target_ = false;
    rviz_height_ready_ = false;
    go2_execution_frozen_ = false;
    flag_escape_emergency_ = true;
    need_hover_stop_ = false;
    replan_fail_count_ = 0;
    last_freeze_update_time_ = node_->now();

    load_parameter<bool>(node_, "fsm.odom_twist_in_world",true);
    /*  fsm param  */
    navi_mode_ = load_parameter<int>(node_, "fsm.navi_mode", -1);
    replan_thresh_ = load_parameter<double>(node_, "fsm.thresh_replan", -1.0);
    no_replan_thresh_ = load_parameter<double>(node_, "fsm.thresh_no_replan", -1.0);
    planning_horizon_ = load_parameter<double>(node_, "fsm.planning_horizon", -1.0);
    emergency_time_ = load_parameter<double>(node_, "fsm.emergency_time", 1.0);
    enable_fail_safe_ = load_parameter<bool>(node_, "fsm.fail_safe", true);
    max_replan_fail_count_ = load_parameter<int>(node_, "fsm.max_replan_fail_count", 1000);
    collision_horizon_ = load_parameter<double>(node_, "fsm.collision_horizon", 0.0);
    collision_step_ = load_parameter<double>(node_, "fsm.collision_step", 0.01);
    replan_interval_ = load_parameter<double>(node_, "fsm.replan_interval", 0.0);
    if(collision_horizon_<0 || collision_step_<=0 || replan_interval_<0)
      throw std::invalid_argument("invalid collision/replanning budget");
    self_inflation_z_up_ = load_parameter<double>(node_, "grid_map.obstacles_inflation_z_up", 0.0);
    self_inflation_z_down_ = load_parameter<double>(node_, "grid_map.obstacles_inflation_z_down", 0.0);
    self_double_cylinder_radius_ = load_parameter<double>(node_, "grid_map.double_cylinder_radius", 0.0);
    self_double_cylinder_offset_ = load_parameter<double>(node_, "grid_map.double_cylinder_offset", 0.0);
    body_height_ = load_parameter<double>(node_, "grid_map.body_height", 0.4);
    self_inflation_frame_id_ = load_parameter<std::string>(node_, "grid_map.frame_id", "world");

    if (navi_mode_ == NAVI_MODE::PRESET_TARGET)
    {
      const auto flat_waypoints = load_parameter<std::vector<double>>(node_, "fsm.waypoints", {});
      if (flat_waypoints.empty() || flat_waypoints.size() % 3 != 0)
        throw std::runtime_error("navi_mode=2 requires non-empty fsm.waypoints with x,y,z triples");
      waypoint_num_ = static_cast<int>(flat_waypoints.size() / 3);
      preset_waypoints_.resize(waypoint_num_);
      for (int i = 0; i < waypoint_num_; i++)
      {
        preset_waypoints_[i] = Eigen::Vector3d(flat_waypoints[3 * i], flat_waypoints[3 * i + 1],
                                               flat_waypoints[3 * i + 2]);
      }
    }

    /* initialize main modules */
    visualization_.reset(new PlanningVisualization(node_));
    planner_manager_.reset(new SCANPlannerManager);
    planner_manager_->initPlanModules(node_, visualization_);

    // Only the spatial static controller publishes this feedback. Reject an
    // old trajectory ID after replanning so stale feedback cannot move the clock.
    execution_phase_sub_=node_->create_subscription<std_msgs::msg::Float64MultiArray>(
        "planning/execution_phase",10,[this](std_msgs::msg::Float64MultiArray::ConstSharedPtr msg) {
          auto &info=planner_manager_->local_data_;
          if((msg->data.size()!=2 && msg->data.size()!=4) || msg->data[0]!=info.traj_id_ ||
             !std::isfinite(msg->data[1]) || msg->data[1]<0. || msg->data[1]>info.duration_) return;
          info.start_time_=node_->now()-rclcpp::Duration::from_seconds(msg->data[1]);
          if(msg->data.size()==4 && std::isfinite(msg->data[2]) && msg->data[2]>=0. &&
             std::isfinite(msg->data[3]) && msg->data[3]>0.) {
            spatial_feedback_stamp_=node_->now().seconds();spatial_feedback_speed_=msg->data[2];
            spatial_feedback_acceleration_=msg->data[3];spatial_feedback_id_=info.traj_id_;
          }
        });
    replan_request_sub_=node_->create_subscription<std_msgs::msg::Bool>("planning/request_replan",10,
      [this](std_msgs::msg::Bool::ConstSharedPtr msg){
        const double now=node_->now().seconds();
        if(msg->data && exec_state_==EXEC_TRAJ && now-last_controller_replan_>.5){
          last_controller_replan_=now;changeFSMExecState(REPLAN_TRAJ,"CONTROLLER");
        }
      });
    /* callback */
    exec_timer_ = node_->create_wall_timer(std::chrono::milliseconds(10),
                                           std::bind(&SCANReplanFSM::execFSMCallback, this));
    safety_timer_ = node_->create_wall_timer(std::chrono::milliseconds(50),
                                             std::bind(&SCANReplanFSM::checkCollisionCallback, this));
    odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
        "body_pose", rclcpp::SensorDataQoS(),
        std::bind(&SCANReplanFSM::odometryCallback, this, std::placeholders::_1));
    go2_execution_frozen_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
        "planning/go2_execution_frozen", 10,
        std::bind(&SCANReplanFSM::go2ExecutionFrozenCallback, this, std::placeholders::_1));
    if (!node_->has_parameter("base_z_offset"))
      node_->declare_parameter<double>("base_z_offset", 0.0322);
    base_z_offset_ = node_->get_parameter("base_z_offset").as_double();
    if(load_parameter<bool>(node_,"fsm.require_stamped_leg_height",false)) {
      stamped_leg_height_sub_=node_->create_subscription<sensor_msgs::msg::JointState>("/robot/leg_height_stamped",1,
        [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) {
          const double stamp=rclcpp::Time(msg->header.stamp).seconds();const double age=node_->now().seconds()-stamp;
          if(msg->header.frame_id!="base_link" || msg->name!=std::vector<std::string>{"leg_height"} ||
             msg->position.size()!=1 || age<-.05 || age>.3 || stamp<=latest_leg_height_time_)return;
          const double h=msg->position[0];
          if(std::isfinite(h) && h>=.08 && h<=.45){latest_leg_height_=h;latest_leg_height_time_=stamp;}
        });
    } else leg_height_sub_=node_->create_subscription<std_msgs::msg::Float32>("/robot/leg_height",10,
        [this](std_msgs::msg::Float32::ConstSharedPtr msg) {
          const double h=msg->data;
          if(std::isfinite(h) && h>=.08 && h<=.45){latest_leg_height_=h;latest_leg_height_time_=node_->now().seconds();}
        });

    status_pub_ = node_->create_publisher<std_msgs::msg::String>("planning/status", rclcpp::QoS(1).reliable().transient_local());
    task_goal_pub_=node_->create_publisher<geometry_msgs::msg::PoseStamped>("planning/task_goal",rclcpp::QoS(1).reliable().transient_local());
    controller_terminal_confirmation_=node_->declare_parameter<bool>("fsm.controller_terminal_confirmation",false);
    const auto task_qos=rclcpp::QoS(1).reliable().transient_local();
    task_reference_sub_=node_->create_subscription<geometry_msgs::msg::PoseStamped>("planning/task_goal_reference",task_qos,
      [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr m){
        if(m->header.frame_id=="world" && std::isfinite(m->pose.position.x)&&std::isfinite(m->pose.position.y)) {
          canonical_task_stamp_=rclcpp::Time(m->header.stamp).nanoseconds();canonical_goal_world_={m->pose.position.x,m->pose.position.y};
          if(controller_terminal_confirmation_ && have_target_ && canonical_task_stamp_==task_stamp_)
            end_pt_.head<2>()=canonical_goal_world_;
        }
      });
    task_completed_sub_=node_->create_subscription<geometry_msgs::msg::PoseStamped>("planning/task_completed",task_qos,
      [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr m){
        const int64_t id=rclcpp::Time(m->header.stamp).nanoseconds();
        if(!controller_terminal_confirmation_ || navi_mode_!=NAVI_MODE::MANUAL_TARGET || id!=task_stamp_ || m->header.frame_id!="world")return;
        const Eigen::Vector2d goal=canonical_task_stamp_==id?canonical_goal_world_:end_pt_.head<2>().eval();
        const Eigen::Vector2d position(m->pose.position.x,m->pose.position.y);
        if(!position.allFinite() || (position-goal).norm()>.25)return;
        completed_task_stamp_=id;have_target_=false;have_new_target_=false;
        changeFSMExecState(WAIT_TARGET,"CONTROLLER_TERMINAL_CONFIRMED");
      });
    terminal_state_sub_=node_->create_subscription<std_msgs::msg::String>("height_control/state",10,
      [this](std_msgs::msg::String::ConstSharedPtr m){terminal_controller_state_=m->data;terminal_controller_stamp_=node_->now().seconds();});
    bspline_pub_ = node_->create_publisher<haven_planner_msgs::msg::Bspline>("planning/bspline", 10);
    data_disp_pub_ = node_->create_publisher<haven_planner_msgs::msg::DataDisp>("planning/data_display", 100);
    self_inflation_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>(
        "self_inflation", rclcpp::QoS(1).reliable().transient_local());

    if (navi_mode_ == NAVI_MODE::MANUAL_TARGET)
      goal_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
          "move_base_simple/goal", 1,
          std::bind(&SCANReplanFSM::rvizGoalCallback, this, std::placeholders::_1));
    else if (navi_mode_ == NAVI_MODE::REFERENCE_PATH)
      path_sub_ = node_->create_subscription<nav_msgs::msg::Path>(
          "initial_path", 1, std::bind(&SCANReplanFSM::pathCallback, this, std::placeholders::_1));
    else if (navi_mode_ == NAVI_MODE::PRESET_TARGET)
      RCLCPP_INFO(node_->get_logger(), "Preset waypoint mode will start after the first odometry message");
    else
      throw std::runtime_error("fsm.navi_mode must be 1, 2, or 3");
  }

  void SCANReplanFSM::planGlobalTrajbyGivenWps()
  {
    std::vector<Eigen::Vector3d> wps = preset_waypoints_;

    for (size_t i = 0; i < wps.size(); i++)
    {
      visualization_->displayGoalPoint(wps[i], Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, i);
    }

    active_waypoints_ = wps;
    current_wp_ = 0;
    trigger_ = true;
    init_pt_ = odom_pos_;

    if (planNextWaypoint())
    {
      changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
    }
    else
    {
      RCLCPP_ERROR(node_->get_logger(), "Unable to generate global trajectory to first preset waypoint");
    }
  }

  void SCANReplanFSM::rvizGoalCallback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr &msg)
  {
    if (!msg)
      return;

    if (!rviz_height_ready_)
    {
      RCLCPP_WARN(node_->get_logger(), "Ignore RViz goal before receiving initial body pose");
      return;
    }

    auto path = std::make_shared<nav_msgs::msg::Path>();
    path->header = msg->header;
    path->poses.push_back(*msg);
    waypointCallback(path);
  }

  void SCANReplanFSM::waypointCallback(const nav_msgs::msg::Path::ConstSharedPtr &msg)
  {
    if (!msg || msg->poses.empty())
    {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                           "Empty waypoint message; ignoring");
      return;
    }

    if (msg->poses[0].pose.position.z < -0.1)
      return;

    const int64_t incoming_task=rclcpp::Time(msg->header.stamp).nanoseconds();
    if(controller_terminal_confirmation_ && incoming_task==completed_task_stamp_)return;
    task_stamp_=incoming_task;
    cout << "Triggered!" << endl;
    trigger_ = true;
    init_pt_ = odom_pos_;

    bool success = false;
    end_pt_ << msg->poses[0].pose.position.x, msg->poses[0].pose.position.y, rviz_goal_height_;
    if(controller_terminal_confirmation_ && canonical_task_stamp_==task_stamp_)end_pt_.head<2>()=canonical_goal_world_;
    global_ground_z_=current_ground_z_;
    success = planner_manager_->planGlobalTraj(odom_pos_, odom_vel_, Eigen::Vector3d::Zero(), end_pt_, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());

    if (success)
      success = adjustGlobalTargetIfOccupied();

    visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, 0);

    if (success)
    {

      /*** display ***/
      constexpr double step_size_t = 0.1;
      int i_end = floor(planner_manager_->global_data_.global_duration_ / step_size_t);
      vector<Eigen::Vector3d> gloabl_traj(i_end);
      for (int i = 0; i < i_end; i++)
      {
        gloabl_traj[i] = planner_manager_->global_data_.global_traj_.evaluate(i * step_size_t);
      }

      end_vel_.setZero();
      have_target_ = true;
      have_new_target_ = true;
      geometry_msgs::msg::PoseStamped task;
      task.header.frame_id="world";
      if(controller_terminal_confirmation_)task.header.stamp=msg->header.stamp;
      else task.header.stamp=node_->now(); // Legacy goal publishers need not supply task IDs.
      task.pose.position.x=end_pt_.x();task.pose.position.y=end_pt_.y();task.pose.position.z=end_pt_.z();task.pose.orientation.w=1.;
      task_goal_pub_->publish(task);

      /*** FSM ***/
      if (exec_state_ == WAIT_TARGET)
        changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
      else if (exec_state_ == EXEC_TRAJ)
        changeFSMExecState(REPLAN_TRAJ, "TRIG");

      // visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(1, 0, 0, 1), 0.3, 0);
      visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
    }
    else
    {
      RCLCPP_ERROR(node_->get_logger(), "Unable to generate global trajectory");
    }
  }

  bool SCANReplanFSM::planGlobalTrajByWaypoints(const std::vector<Eigen::Vector3d> &waypoints)
  {
    if (waypoints.empty())
    {
      RCLCPP_WARN(node_->get_logger(), "No waypoint supplied for global trajectory");
      return false;
    }

    end_pt_ = waypoints.back();

    for (size_t i = 0; i < waypoints.size(); i++)
    {
      visualization_->displayGoalPoint(waypoints[i], Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, i);
    }

    bool success = planner_manager_->planGlobalTrajWaypoints(
        odom_pos_,
        odom_vel_,
        Eigen::Vector3d::Zero(),
        waypoints,
        Eigen::Vector3d::Zero(),
        Eigen::Vector3d::Zero());

    if (!success)
    {
      RCLCPP_ERROR(node_->get_logger(), "Unable to generate global trajectory from waypoints");
      return false;
    }

    if (!adjustGlobalTargetIfOccupied())
      return false;

    constexpr double step_size_t = 0.1;
    int i_end = floor(planner_manager_->global_data_.global_duration_ / step_size_t);
    std::vector<Eigen::Vector3d> gloabl_traj(i_end);
    for (int i = 0; i < i_end; i++)
    {
      gloabl_traj[i] = planner_manager_->global_data_.global_traj_.evaluate(i * step_size_t);
    }

    end_vel_.setZero();
    have_target_ = true;
    have_new_target_ = true;
    visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
    visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, static_cast<int>(waypoints.size()) - 1);

    return true;
  }

  bool SCANReplanFSM::planNextWaypoint()
  {
    if (current_wp_ < 0 || current_wp_ >= (int)active_waypoints_.size())
    {
      RCLCPP_WARN(node_->get_logger(), "[navi_mode=%d] No active waypoint to plan", navi_mode_);
      return false;
    }

    end_pt_ = active_waypoints_[current_wp_];
    setStartStateFromOdomOrCurrentTraj();

    bool success = planner_manager_->planGlobalTraj(
        start_pt_,
        start_vel_,
        start_acc_,
        end_pt_,
        Eigen::Vector3d::Zero(),
        Eigen::Vector3d::Zero());

    if (!success)
    {
      RCLCPP_ERROR(node_->get_logger(), "[navi_mode=%d] Unable to generate trajectory to waypoint %d",
                   navi_mode_, current_wp_ + 1);
      return false;
    }

    if (!adjustGlobalTargetIfOccupied())
      return false;

    constexpr double step_size_t = 0.1;
    int i_end = floor(planner_manager_->global_data_.global_duration_ / step_size_t);
    std::vector<Eigen::Vector3d> gloabl_traj(i_end);
    for (int i = 0; i < i_end; i++)
    {
      gloabl_traj[i] = planner_manager_->global_data_.global_traj_.evaluate(i * step_size_t);
    }

    end_vel_.setZero();
    have_target_ = true;
    have_new_target_ = true;
    visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
    visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, current_wp_);
    RCLCPP_INFO(node_->get_logger(), "[navi_mode=%d] Planning to waypoint %d/%zu: [%.2f, %.2f, %.2f]",
                navi_mode_, current_wp_ + 1, active_waypoints_.size(), end_pt_(0), end_pt_(1), end_pt_(2));

    return true;
  }

  bool SCANReplanFSM::isWaypointSequenceMode() const
  {
    return navi_mode_ == NAVI_MODE::PRESET_TARGET;
  }

  bool SCANReplanFSM::adjustGlobalTargetIfOccupied()
  {
    auto map = planner_manager_->grid_map_;
    auto &global_data = planner_manager_->global_data_;
    const double duration = global_data.global_duration_;
    if (!map || duration < 1e-3)
      return true;

    constexpr double sample_dt = 0.05;
    const int sample_num = std::max(1, static_cast<int>(std::ceil(duration / sample_dt)));
    const Eigen::Vector3d final_pt = global_data.global_traj_.evaluate(duration);
    const Eigen::Vector3d final_prev = global_data.global_traj_.evaluate(duration * (sample_num - 1) / sample_num);
    const int final_occ = map->getInflateOccupancyAdaptive(
        final_pt, estimateYawFromSegment(final_prev, final_pt));
    if (final_occ <= 0)
      return true;
    if (node_->get_parameter("manager.wheel_grid_trajectory").as_bool()) {
      // A temporarily occupied nominal-height endpoint is not a replacement task
      // goal. The local target and height-aware search select a checked staging
      // point, and segment completion must continue toward the requested goal.
      RCLCPP_WARN_THROTTLE(node_->get_logger(),*node_->get_clock(),5000,
          "Nominal-height goal currently occupied; retain requested wheel-navigation goal");
      return true;
    }


    for (int i = sample_num; i >= 0; --i)
    {
      const double t = duration * i / sample_num;
      const double prev_t = duration * std::max(0, i - 1) / sample_num;
      const Eigen::Vector3d pt = global_data.global_traj_.evaluate(t);
      const Eigen::Vector3d prev_pt = global_data.global_traj_.evaluate(prev_t);

      if (map->getInflateOccupancyAdaptive(pt, estimateYawFromSegment(prev_pt, pt)) == 0)
      {
        const Eigen::Vector3d raw_end = end_pt_;
        end_pt_ = pt;
        global_data.global_duration_ = t;
        global_data.last_progress_time_ = std::min(global_data.last_progress_time_, t);
        RCLCPP_WARN(node_->get_logger(),
                    "Target [%.2f, %.2f, %.2f] is occupied; using [%.2f, %.2f, %.2f]",
                    raw_end(0), raw_end(1), raw_end(2), end_pt_(0), end_pt_(1), end_pt_(2));
        return true;
      }
    }

    RCLCPP_ERROR(node_->get_logger(),
                 "Target is occupied and no collision-free point was found on the global trajectory");
    return false;
  }

  void SCANReplanFSM::pathCallback(const nav_msgs::msg::Path::ConstSharedPtr &msg)
  {
    if (!msg || msg->poses.empty())
    {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                           "Received empty initial_path; ignoring");
      return;
    }

    trigger_ = true;

    std::vector<Eigen::Vector3d> waypoints;
    waypoints.reserve(msg->poses.size());

    for (const auto& pose_stamped : msg->poses)
    {
      Eigen::Vector3d wp;
      wp(0) = pose_stamped.pose.position.x;
      wp(1) = pose_stamped.pose.position.y;
      wp(2) = pose_stamped.pose.position.z + body_height_; // Adjust for body height
      waypoints.push_back(wp);
    }
    bool success = planGlobalTrajByWaypoints(waypoints);

    if (success)
    {
      /*** FSM ***/
      if (exec_state_ == WAIT_TARGET)
      {
        changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
      }
      else if (exec_state_ == EXEC_TRAJ)
      {
        changeFSMExecState(REPLAN_TRAJ, "TRIG");
      }

      RCLCPP_INFO(node_->get_logger(), "Reference path accepted");
    }
    else
    {
      RCLCPP_ERROR(node_->get_logger(), "Unable to generate global trajectory from reference path");
    }
  }

  void SCANReplanFSM::odometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr &msg)
  {
    const double source_age=(node_->now()-rclcpp::Time(msg->header.stamp)).seconds();
    if(source_age<-.05 || source_age>.8 || rclcpp::Time(msg->header.stamp).nanoseconds()<=0)return;
    const auto& p=msg->pose.pose.position;const auto& v=msg->twist.twist.linear;
    const auto& q=msg->pose.pose.orientation;
    if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z)||
       !std::isfinite(v.x)||!std::isfinite(v.y)||!std::isfinite(v.z)||
       !std::isfinite(q.x)||!std::isfinite(q.y)||!std::isfinite(q.z)||!std::isfinite(q.w))return;
    odom_pos_(0) = msg->pose.pose.position.x;
    odom_pos_(1) = msg->pose.pose.position.y;
    odom_pos_(2) = msg->pose.pose.position.z;

    if (latest_leg_height_ > 0.0 && (node_->now().seconds() - latest_leg_height_time_) < 0.5)
    {
      const double z_ground = odom_pos_(2) - (latest_leg_height_ + base_z_offset_);
      current_ground_z_=z_ground;
      planner_manager_->setGroundOffset(z_ground);
      if(navi_mode_==NAVI_MODE::MANUAL_TARGET && node_->get_parameter("manager.wheel_grid_trajectory").as_bool()) {
        const double minimum=node_->get_parameter("manager.execution_height_min").as_double();
        const double maximum=node_->get_parameter("manager.execution_height_max").as_double();
        const double nominal=node_->get_parameter("optimization.height_nominal").as_double();
        rviz_goal_height_=z_ground+std::clamp(nominal,minimum,maximum);
        if(have_target_)end_pt_.z()=rviz_goal_height_;
      }
    }

    if (navi_mode_ == NAVI_MODE::MANUAL_TARGET && !rviz_height_ready_)
    {
      // Planar platforms have no leg sensor. Until fresh FK feedback exists,
      // initialize from measured base height instead of leaving the goal unset.
      if(!node_->get_parameter("manager.wheel_grid_trajectory").as_bool() ||
         latest_leg_height_<=0. || node_->now().seconds()-latest_leg_height_time_>=.5)
        rviz_goal_height_ = odom_pos_(2);
      rviz_height_ready_ = true;
      RCLCPP_INFO(node_->get_logger(), "Set RViz goal height from initial body_pose z: %.3f", rviz_goal_height_);
    }

    odom_vel_(0) = msg->twist.twist.linear.x;
    odom_vel_(1) = msg->twist.twist.linear.y;
    odom_vel_(2) = msg->twist.twist.linear.z;

    //odom_acc_ = estimateAcc( msg );

    odom_orient_.w() = msg->pose.pose.orientation.w;
    odom_orient_.x() = msg->pose.pose.orientation.x;
    odom_orient_.y() = msg->pose.pose.orientation.y;
    odom_orient_.z() = msg->pose.pose.orientation.z;
    if(!node_->get_parameter("fsm.odom_twist_in_world").as_bool())
      odom_vel_=odom_orient_.toRotationMatrix()*odom_vel_;

    const double forward_speed=node_->get_parameter("fsm.odom_twist_in_world").as_bool()?
        std::cos(getOdomYaw())*msg->twist.twist.linear.x+std::sin(getOdomYaw())*msg->twist.twist.linear.y:
        msg->twist.twist.linear.x;
    planner_manager_->setExecutionState(odom_pos_,getOdomYaw(),forward_speed,
        msg->twist.twist.angular.z,rclcpp::Time(msg->header.stamp).seconds());
    have_odom_ = true;
    publishSelfInflationMarker();
    if (navi_mode_ == NAVI_MODE::PRESET_TARGET && !preset_started_)
    {
      preset_started_ = true;
      planGlobalTrajbyGivenWps();
    }
  }

  void SCANReplanFSM::go2ExecutionFrozenCallback(const std_msgs::msg::Bool::ConstSharedPtr &msg)
  {
    go2_execution_frozen_ = msg->data;
  }

  void SCANReplanFSM::updateLocalTrajTimeFreeze()
  {
    const rclcpp::Time now = node_->now();
    double dt = (now - last_freeze_update_time_).seconds();
    last_freeze_update_time_ = now;

    if (dt <= 0.0 || dt > 0.2)
      return;

    LocalTrajData *info = &planner_manager_->local_data_;
    if (go2_execution_frozen_ && info->start_time_.seconds() > 1e-5)
      info->start_time_ += rclcpp::Duration::from_seconds(dt);
  }

  double SCANReplanFSM::getOdomYaw() const
  {
    Eigen::Vector3d heading = odom_orient_.toRotationMatrix().col(0);
    if (heading.head<2>().squaredNorm() < 1e-8)
      return 0.0;
    return std::atan2(heading(1), heading(0));
  }

  double SCANReplanFSM::estimateYawFromSegment(const Eigen::Vector3d &from, const Eigen::Vector3d &to) const
  {
    Eigen::Vector2d diff(to(0) - from(0), to(1) - from(1));
    if (diff.squaredNorm() < 1e-8)
      return getOdomYaw();
    return std::atan2(diff(1), diff(0));
  }

  void SCANReplanFSM::publishSelfInflationMarker()
  {
    const double radius = std::max(0.0, self_double_cylinder_radius_);
    const double z_up = std::max(0.0, self_inflation_z_up_);
    const double z_down = std::max(0.0, self_inflation_z_down_);
    const double height = std::max(1e-3, z_up + z_down);

    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = self_inflation_frame_id_.empty() ? "world" : self_inflation_frame_id_;
    marker.header.stamp = node_->now();
    marker.ns = "self_inflation";
    marker.type = visualization_msgs::msg::Marker::CYLINDER;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 2.0 * radius;
    marker.scale.y = 2.0 * radius;
    marker.scale.z = height;
    marker.color.r = 0.1;
    marker.color.g = 0.6;
    marker.color.b = 1.0;
    marker.color.a = 0.4;
    marker.lifetime = rclcpp::Duration::from_seconds(0.2);

    Eigen::Vector3d center = odom_pos_;
    center(2) += 0.5 * (z_up - z_down);

    Eigen::Vector3d heading(std::cos(getOdomYaw()), std::sin(getOdomYaw()), 0.0);
    Eigen::Vector3d front = center + self_double_cylinder_offset_ * heading;
    Eigen::Vector3d rear = center - self_double_cylinder_offset_ * heading;

    marker.id = 0;
    marker.pose.position.x = front(0);
    marker.pose.position.y = front(1);
    marker.pose.position.z = front(2);
    self_inflation_pub_->publish(marker);

    marker.id = 1;
    marker.pose.position.x = rear(0);
    marker.pose.position.y = rear(1);
    marker.pose.position.z = rear(2);
    self_inflation_pub_->publish(marker);
  }

  void SCANReplanFSM::changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call)
  {

    if (new_state == exec_state_)
      continuously_called_times_++;
    else
      continuously_called_times_ = 1;

    static string state_str[7] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP"};
    int pre_s = int(exec_state_);
    exec_state_ = new_state;
    std_msgs::msg::String status;
    status.data = pos_call == "finishProcess" ? "NO_PATH" : state_str[int(new_state)];
    status_pub_->publish(status);
    cout << "[" + pos_call + "]: from " + state_str[pre_s] + " to " + state_str[int(new_state)] << endl;
  }

  std::pair<int, SCANReplanFSM::FSM_EXEC_STATE> SCANReplanFSM::timesOfConsecutiveStateCalls()
  {
    return std::pair<int, FSM_EXEC_STATE>(continuously_called_times_, exec_state_);
  }

  void SCANReplanFSM::printFSMExecState()
  {
    static string state_str[7] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP"};

    cout << "[FSM]: state: " + state_str[int(exec_state_)] << endl;
  }

  void SCANReplanFSM::execFSMCallback()
  {
    updateLocalTrajTimeFreeze();

    static int fsm_num = 0;
    fsm_num++;
    if (fsm_num == 100)
    {
      printFSMExecState();
      if (!have_odom_)
        cout << "no odom." << endl;
      if (!trigger_)
        cout << "wait for goal." << endl;
      fsm_num = 0;
    }

    // Leave time for depth, odometry and map callbacks between planning attempts.
    if (exec_state_ == GEN_NEW_TRAJ || exec_state_ == REPLAN_TRAJ) {
      if(node_->now().seconds()<next_plan_time_) return;
      next_plan_time_=node_->now().seconds()+replan_interval_;
    }
    switch (exec_state_)
    {
    case INIT:
    {
      if (!have_odom_)
      {
        return;
      }
      if (!trigger_)
      {
        return;
      }
      changeFSMExecState(WAIT_TARGET, "FSM");
      break;
    }

    case WAIT_TARGET:
    {
      if (!have_target_)
        return;
      else
      {
        changeFSMExecState(GEN_NEW_TRAJ, "FSM");
      }
      break;
    }

    case GEN_NEW_TRAJ:
    {
      setStartStateFromOdomOrCurrentTraj();

      // Eigen::Vector3d rot_x = odom_orient_.toRotationMatrix().block(0, 0, 3, 1);
      // start_yaw_(0)         = atan2(rot_x(1), rot_x(0));
      // start_yaw_(1) = start_yaw_(2) = 0.0;

      bool flag_random_poly_init;
      if (timesOfConsecutiveStateCalls().first == 1)
        flag_random_poly_init = false;
      else
        flag_random_poly_init = true;

      bool success = callReboundReplan(true, flag_random_poly_init);
      if (success)
      {

        replan_fail_count_ = 0;
        changeFSMExecState(EXEC_TRAJ, "FSM");
        flag_escape_emergency_ = true;
      }
      else
      {
        replan_fail_count_++;
        changeFSMExecState(GEN_NEW_TRAJ, "FSM");
      }
      break;
    }

    case REPLAN_TRAJ:
    {
      // 轨迹已把机器人带到目标附近时，不应再把 reboundReplan 的
      // “Close to goal” 当作失败反复重试。
      if(controller_terminal_confirmation_ && navi_mode_==NAVI_MODE::MANUAL_TARGET &&
         (end_pt_.head<2>()-odom_pos_.head<2>()).norm()<.18) {
        changeFSMExecState(EXEC_TRAJ,"AWAIT_TERMINAL_CONFIRMATION");break;
      }
      if (!controller_terminal_confirmation_ && (end_pt_ - odom_pos_).norm() < no_replan_thresh_)
      {
        have_target_ = false;
        changeFSMExecState(WAIT_TARGET, "GOAL_REACHED");
        break;
      }

      if (planFromCurrentTraj())
      {
        replan_fail_count_ = 0;
        changeFSMExecState(EXEC_TRAJ, "FSM");
      }
      else
      {
        replan_fail_count_++;
        changeFSMExecState(REPLAN_TRAJ, "FSM");
      }

      break;
    }

    case EXEC_TRAJ:
    {
      /* determine if need to replan */
      LocalTrajData *info = &planner_manager_->local_data_;
      rclcpp::Time time_now = node_->now();
      double t_cur = (time_now - info->start_time_).seconds();
      t_cur = min(info->duration_, t_cur);

      Eigen::Vector3d pos = info->position_traj_.evaluateDeBoorT(t_cur);

      if (isWaypointSequenceMode() &&
          current_wp_ + 1 < (int)active_waypoints_.size() &&
          (end_pt_ - odom_pos_).norm() < 0.5)
      {
        current_wp_++;
        if (planNextWaypoint())
        {
          changeFSMExecState(GEN_NEW_TRAJ, "FSM");
          return;
        }
        replan_fail_count_++;
        changeFSMExecState(GEN_NEW_TRAJ, "FSM");
        return;
      }

      // A checked wait must still be replanned as targets move. Spatial-clock
      // freezing and the near-start early return must not lock a zero speed plan.
      if(planner_manager_->dynamicLocalPlanDue(replan_interval_) &&
          (end_pt_-odom_pos_).norm()>no_replan_thresh_) {
        changeFSMExecState(REPLAN_TRAJ,"DYNAMIC_LOCAL_REFRESH");return;
      }
      /* && (end_pt_ - pos).norm() < 0.5 */
      if (t_cur > info->duration_ - 1e-2)
      {
        if(controller_terminal_confirmation_ && navi_mode_==NAVI_MODE::MANUAL_TARGET) {
          const bool braking=node_->now().seconds()-terminal_controller_stamp_<.3 &&
            (terminal_controller_state_=="GOAL_BRAKING" || terminal_controller_state_=="GOAL_REACHED");
          if(!braking && (end_pt_.head<2>()-odom_pos_.head<2>()).norm()>.095)
            changeFSMExecState(GEN_NEW_TRAJ,"AWAIT_TASK_STOP");
          return;
        }
        // A local segment ending is not proof that the robot reached its task
        // goal. Holds, truncated emergency segments and tracking lag must retain
        // the global target and request a new measured-state trajectory.
        if (node_->get_parameter("manager.wheel_grid_trajectory").as_bool() &&
            (end_pt_ - odom_pos_).norm() > no_replan_thresh_)
        {
          have_target_ = true;
          changeFSMExecState(GEN_NEW_TRAJ, "LOCAL_SEGMENT_FINISHED");
          return;
        }
        if (isWaypointSequenceMode() && current_wp_ + 1 < (int)active_waypoints_.size())
        {
          current_wp_++;
          if (planNextWaypoint())
          {
            changeFSMExecState(GEN_NEW_TRAJ, "FSM");
            return;
          }
          replan_fail_count_++;
          changeFSMExecState(GEN_NEW_TRAJ, "FSM");
          return;
        }

        if (isWaypointSequenceMode())
        {
          active_waypoints_.clear();
          current_wp_ = 0;
        }

        have_target_ = false;

        changeFSMExecState(WAIT_TARGET, "FSM");
        return;
      }
      else if ((end_pt_ - pos).norm() < no_replan_thresh_)
      {
        // cout << "near end" << endl;
        return;
      }
      else if (node_->get_parameter("fsm.static_corridor_reuse").as_bool() &&
               node_->has_parameter("manager.dynamic_frs_weight") &&
               planner_manager_->canReuseStaticCorridor() &&
               (local_target_pt_-odom_pos_).norm()>1.5 &&
               info->duration_-t_cur>2.0 && !go2_execution_frozen_)
      {
        // Keep a safe static corridor until its endpoint approaches. New goals
        // and the independent collision timer still trigger immediate replans.
        return;
      }
      else if ((info->start_pos_ - pos).norm() < replan_thresh_)
      {
        // cout << "near start" << endl;
        return;
      }
      else
      {
        changeFSMExecState(REPLAN_TRAJ, "FSM");
      }
      break;
    }

    case EMERGENCY_STOP:
    {

      if (flag_escape_emergency_) // Avoiding repeated calls
      {
        callEmergencyStop(odom_pos_);
      }
      else
      {
        if (enable_fail_safe_ && !need_hover_stop_ && odom_vel_.norm() < 0.1)
          changeFSMExecState(GEN_NEW_TRAJ, "FSM");
        else if (enable_fail_safe_ && need_hover_stop_ && odom_vel_.norm() < 0.1)
        {
          RCLCPP_INFO(node_->get_logger(),
                      "Exiting EMERGENCY_STOP; switching to WAIT_TARGET for a new target");
          need_hover_stop_ = false;
          if (node_->get_parameter("manager.wheel_grid_trajectory").as_bool() && have_target_) {
            // This hover flag is raised by the retry budget, not an operator stop.
            // Retain the task while parked; any resumed trajectory is checked again.
            replan_fail_count_=0;next_plan_time_=node_->now().seconds()+.5;
            changeFSMExecState(GEN_NEW_TRAJ,"PARKED_RETRY");
          } else {
            have_target_ = false;trigger_ = false;
            changeFSMExecState(WAIT_TARGET,"EMERGENCY_EXIT");
          }
        }
      }

      flag_escape_emergency_ = false;
      break;
    }
    }

    finishProcess();

    data_disp_.header.stamp = node_->now();
    data_disp_pub_->publish(data_disp_);
  }

  void SCANReplanFSM::finishProcess()
  {
    if (replan_fail_count_ >= max_replan_fail_count_)
    {
      RCLCPP_WARN(node_->get_logger(),
                  "Replan failed %d times; emergency stop and wait for a new target", replan_fail_count_);
      replan_fail_count_ = 0;
      need_hover_stop_ = true;
      flag_escape_emergency_ = true;
      changeFSMExecState(EMERGENCY_STOP, "finishProcess");
    }
  }

  bool SCANReplanFSM::planFromCurrentTraj()
  {
    LocalTrajData *info = &planner_manager_->local_data_;
    rclcpp::Time time_now = node_->now();
    double t_cur = (time_now - info->start_time_).seconds();
    t_cur = std::min(std::max(t_cur, 0.0), info->duration_);

    //cout << "info->velocity_traj_=" << info->velocity_traj_.get_control_points() << endl;

    start_pt_ = odom_pos_;
    start_vel_ = info->velocity_traj_.evaluateDeBoorT(t_cur);
    start_acc_ = info->acceleration_traj_.evaluateDeBoorT(t_cur);

    const Eigen::Vector2d to_goal = end_pt_.head<2>() - odom_pos_.head<2>();
    if (to_goal.norm() > 1e-3 && start_vel_.head<2>().dot(to_goal) < 0.0)
    {
      start_vel_.setZero();
      start_acc_.setZero();
    }

    global_ground_z_=current_ground_z_;
    if (!planner_manager_->planGlobalTraj(
            start_pt_,
            start_vel_,
            start_acc_,
            end_pt_,
            Eigen::Vector3d::Zero(),
            Eigen::Vector3d::Zero()))
    {
      RCLCPP_ERROR(node_->get_logger(),
                   "[navi_mode=%d] Unable to refresh global trajectory from odom to current target", navi_mode_);
      return false;
    }

    if (!adjustGlobalTargetIfOccupied())
      return false;

    bool success = callReboundReplan(true, false);
    if (!success)
    {
      success = callReboundReplan(true, true);
      if (!success)
        return false;
    }

    return true;
  }

  void SCANReplanFSM::setStartStateFromOdomOrCurrentTraj()
  {
    start_pt_ = odom_pos_;
    start_vel_ = odom_vel_;
    start_acc_.setZero();

    LocalTrajData *info = &planner_manager_->local_data_;
    if (info->start_time_.seconds() < 1e-5 || info->duration_ <= 1e-5)
      return;

    const double raw_t_cur = (node_->now() - info->start_time_).seconds();
    if (raw_t_cur < -1e-3 || raw_t_cur > info->duration_ + 0.2)
      return;

    const double t_cur = std::min(std::max(raw_t_cur, 0.0), info->duration_);
    start_vel_ = info->velocity_traj_.evaluateDeBoorT(t_cur);
    start_acc_ = info->acceleration_traj_.evaluateDeBoorT(t_cur);

    const Eigen::Vector2d to_goal = end_pt_.head<2>() - odom_pos_.head<2>();
    if (to_goal.norm() > 1e-3 && start_vel_.head<2>().dot(to_goal) < 0.0)
    {
      start_vel_.setZero();
      start_acc_.setZero();
    }
  }

  void SCANReplanFSM::checkCollisionCallback()
  {
    updateLocalTrajTimeFreeze();

    LocalTrajData *info = &planner_manager_->local_data_;
    auto map = planner_manager_->grid_map_;
    map->beginClearanceBatch();
    struct BatchEnd { GridMap* map;~BatchEnd(){map->endClearanceBatch();} } batch_end{map.get()};

    if (exec_state_ == WAIT_TARGET || (collision_horizon_>0 && exec_state_!=EXEC_TRAJ) || info->start_time_.seconds() < 1e-5)
      return;

    /* ---------- check trajectory ---------- */
    const double time_step = collision_step_;
    double t_cur = (node_->now() - info->start_time_).seconds();
    double t_2_3 = info->duration_ * 2 / 3;
    const double check_end=collision_horizon_>0 ? std::min(info->duration_,t_cur+collision_horizon_) : info->duration_;
    const bool spatial_execution=spatial_feedback_id_==info->traj_id_ &&
        node_->now().seconds()-spatial_feedback_stamp_<.3;
    const Eigen::Vector3d body_heading=odom_orient_*Eigen::Vector3d::UnitX();
    const bool joint_execution=planner_manager_->jointRolloutActive();
    if((spatial_execution || joint_execution) && planner_manager_->trajectoryCollision(odom_pos_,std::atan2(body_heading.y(),body_heading.x()))) {
      flag_escape_emergency_=true;
      changeFSMExecState(EMERGENCY_STOP,"SPATIAL_BODY_SAFETY");
      return;
    }
    if(joint_execution){
      // The spline is guidance while the selected control sequence owns motion.
      // Check that sequence, rather than emergency-stopping for an unexecuted
      // guidance segment. Missing/expired sequences remain a controller hold.
      const auto& path=planner_manager_->jointSafetyPath();
      const double age=node_->now().seconds()-planner_manager_->jointInputStamp();
      if(age<0 || age>.75 || path.empty())return;
      for(size_t i=size_t(age/.05);i<path.size() && i*.05<=age+.8;i++){
        const auto& p=path[i];const auto& next=path[std::min(i+1,path.size()-1)];
        if(planner_manager_->trajectoryCollision(p,estimateYawFromSegment(p,next))){
          if(i*.05-age<emergency_time_){flag_escape_emergency_=true;changeFSMExecState(EMERGENCY_STOP,"JOINT_STATIC_SAFETY");}
          else changeFSMExecState(REPLAN_TRAJ,"JOINT_STATIC_SAFETY");
          return;
        }
      }
      return;
    }
    double travelled=0.;
    Eigen::Vector3d previous=info->position_traj_.evaluateDeBoorT(t_cur);
    for (double t = t_cur; t < check_end; t += time_step)
    {
      if (t_cur < t_2_3 && t >= t_2_3) // If t_cur < t_2_3, only the first 2/3 partition of the trajectory is considered valid and will get checked.
        break;

      Eigen::Vector3d pos = info->position_traj_.evaluateDeBoorT(t);
      Eigen::Vector3d pos_next = info->position_traj_.evaluateDeBoorT(std::min(t + time_step, info->duration_));
      travelled+=(pos-previous).head<2>().norm();previous=pos;
      const double arrival=spatial_execution?
          spatialCollisionArrival(std::min(travelled,(pos-odom_pos_).head<2>().norm()),
              spatial_feedback_speed_,spatial_feedback_acceleration_):t-t_cur;
      if (planner_manager_->trajectoryCollision(pos, estimateYawFromSegment(pos, pos_next)))
      {
        bool ceiling_verified=false;
        const double heading=estimateYawFromSegment(pos,pos_next);
        const double ceiling=map->queryCeilingHeight(pos,heading,&ceiling_verified,
            node_->get_parameter("manager.execution_radius").as_double(),
            node_->get_parameter("manager.execution_offset").as_double());
        RCLCPP_INFO_THROTTLE(node_->get_logger(),*node_->get_clock(),2000,
            "SAFETY_REJECT xyz=%.6f %.6f %.6f body=%.6f %.6f %.6f phase=%.3f arrival=%.3f spatial=%d verified=%d ceiling=%.6f inflated=%d",
            pos.x(),pos.y(),pos.z(),odom_pos_.x(),odom_pos_.y(),odom_pos_.z(),
            t_cur,arrival,spatial_execution,ceiling_verified,ceiling,map->getInflateOccupancy(pos,heading));
        // In bounded mode, planning runs only in the FSM, never inside this timer.
        if (collision_horizon_>0) {
          if (arrival<emergency_time_) {
            flag_escape_emergency_=true;
            changeFSMExecState(EMERGENCY_STOP, "SAFETY");
          } else changeFSMExecState(REPLAN_TRAJ, "SAFETY");
          return;
        }
        if (planFromCurrentTraj()) // Make a chance
        {
          changeFSMExecState(EXEC_TRAJ, "SAFETY");
          return;
        }
        else
        {
          if (arrival < emergency_time_)
          {
            RCLCPP_WARN(node_->get_logger(), "Obstacle discovered; emergency stop in %.3fs", arrival);
            changeFSMExecState(EMERGENCY_STOP, "SAFETY");
          }
          else
          {
            //ROS_WARN("current traj in collision, replan.");
            changeFSMExecState(REPLAN_TRAJ, "SAFETY");
          }
          return;
        }
        break;
      }
    }
  }

  bool SCANReplanFSM::callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj)
  {

    getLocalTarget();

    bool plan_success =
        planner_manager_->reboundReplan(start_pt_, start_vel_, start_acc_, local_target_pt_, local_target_vel_, (have_new_target_ || flag_use_poly_init), flag_randomPolyTraj);
    have_new_target_ = false;

    cout << "final_plan_success=" << plan_success << endl;

    if (plan_success)
    {

      auto info = &planner_manager_->local_data_;

      /* publish traj */
      haven_planner_msgs::msg::Bspline bspline;
      bspline.order = 3;
      bspline.start_time = info->start_time_;
      bspline.traj_id = info->traj_id_;

      Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
      bspline.pos_pts.reserve(pos_pts.cols());
      for (int i = 0; i < pos_pts.cols(); ++i)
      {
        geometry_msgs::msg::Point pt;
        pt.x = pos_pts(0, i);
        pt.y = pos_pts(1, i);
        pt.z = pos_pts(2, i);
        bspline.pos_pts.push_back(pt);
      }

      Eigen::VectorXd knots = info->position_traj_.getKnot();
      bspline.knots.reserve(knots.rows());
      for (int i = 0; i < knots.rows(); ++i)
      {
        bspline.knots.push_back(knots(i));
      }

      bspline_pub_->publish(bspline);

      visualization_->displayOptimalTraj(info->position_traj_, 0);
    }

    return plan_success;
  }

  bool SCANReplanFSM::callEmergencyStop(Eigen::Vector3d stop_pos)
  {

    planner_manager_->EmergencyStop(stop_pos);

    auto info = &planner_manager_->local_data_;

    /* publish traj */
    haven_planner_msgs::msg::Bspline bspline;
    bspline.order = 3;
    bspline.start_time = info->start_time_;
    bspline.traj_id = info->traj_id_;

    Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
    bspline.pos_pts.reserve(pos_pts.cols());
    for (int i = 0; i < pos_pts.cols(); ++i)
    {
      geometry_msgs::msg::Point pt;
      pt.x = pos_pts(0, i);
      pt.y = pos_pts(1, i);
      pt.z = pos_pts(2, i);
      bspline.pos_pts.push_back(pt);
    }

    Eigen::VectorXd knots = info->position_traj_.getKnot();
    bspline.knots.reserve(knots.rows());
    for (int i = 0; i < knots.rows(); ++i)
    {
      bspline.knots.push_back(knots(i));
    }

    bspline_pub_->publish(bspline);

    return true;
  }

  void SCANReplanFSM::getLocalTarget()
  {
    double t;

    const bool wheel=node_->get_parameter("manager.wheel_grid_trajectory").as_bool();
    const auto normalizeTarget=[&](Eigen::Vector3d p){
      if(wheel) p.z()=current_ground_z_+std::clamp(p.z()-global_ground_z_,
        node_->get_parameter("manager.execution_height_min").as_double(),
        node_->get_parameter("manager.execution_height_max").as_double());
      return p;
    };
    double t_step = planning_horizon_ / 20 / planner_manager_->pp_.max_vel_;
    double dist_min = 9999, dist_min_t = 0.0;
    double target_t = planner_manager_->global_data_.global_duration_;
    local_target_pt_ = end_pt_; // Also valid when the sampling loop ends exactly at duration.
    for (t = planner_manager_->global_data_.last_progress_time_; t < planner_manager_->global_data_.global_duration_; t += t_step)
    {
      Eigen::Vector3d pos_t = normalizeTarget(planner_manager_->global_data_.getPosition(t));
      double dist = wheel?(pos_t.head<2>()-start_pt_.head<2>()).norm():(pos_t-start_pt_).norm();

      if (t < planner_manager_->global_data_.last_progress_time_ + 1e-5 && dist > planning_horizon_)
      {
        RCLCPP_ERROR(node_->get_logger(),
                     "Local target progress mismatch: distance=%.3f horizon=%.3f progress_time=%.3f",
                     dist, planning_horizon_, planner_manager_->global_data_.last_progress_time_);
        local_target_pt_ = pos_t;
        target_t = t;
        planner_manager_->global_data_.last_progress_time_ = t;
        break;
      }
      if (dist < dist_min)
      {
        dist_min = dist;
        dist_min_t = t;
      }
      if (dist >= planning_horizon_)
      {
        local_target_pt_ = pos_t;
        target_t = t;
        planner_manager_->global_data_.last_progress_time_ = dist_min_t;
        break;
      }
    }
    if (t >= planner_manager_->global_data_.global_duration_) // Last global point
    {
      local_target_pt_ = end_pt_;
      target_t = planner_manager_->global_data_.global_duration_;
    }

    if(wheel) local_target_pt_.z()=std::clamp(local_target_pt_.z(),
      current_ground_z_+node_->get_parameter("manager.execution_height_min").as_double(),
      current_ground_z_+node_->get_parameter("manager.execution_height_max").as_double());
    auto targetOccupancy = [&](const Eigen::Vector3d &pt) {
      return planner_manager_->grid_map_->getInflateOccupancyAdaptive(
          pt, estimateYawFromSegment(odom_pos_, pt));
    };

    if (targetOccupancy(local_target_pt_) != 0)
    {
      bool found_free_target = false;
      double adjusted_t = target_t;

      for (double dt = 0.0; dt <= planner_manager_->global_data_.global_duration_; dt += t_step)
      {
        double t_forward = target_t + dt;
        if (t_forward <= planner_manager_->global_data_.global_duration_)
        {
          Eigen::Vector3d pt = normalizeTarget(planner_manager_->global_data_.getPosition(t_forward));
          if (targetOccupancy(pt) == 0)
          {
            local_target_pt_ = pt;
            adjusted_t = t_forward;
            found_free_target = true;
            break;
          }
        }

        double t_backward = target_t - dt;
        if (t_backward >= std::max(0.0, dist_min_t))
        {
          Eigen::Vector3d pt = normalizeTarget(planner_manager_->global_data_.getPosition(t_backward));
          if (targetOccupancy(pt) == 0)
          {
            local_target_pt_ = pt;
            adjusted_t = t_backward;
            found_free_target = true;
            break;
          }
        }
      }

      if (found_free_target)
      {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                             "Local target was adjusted to a nearby collision-free point");
        target_t = adjusted_t;
      }
      else
      {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                             "Local target is in collision and no nearby free target was found");
      }
    }

    if ((end_pt_ - local_target_pt_).norm() < (planner_manager_->pp_.max_vel_ * planner_manager_->pp_.max_vel_) / (2 * planner_manager_->pp_.max_acc_))
    {
      // local_target_vel_ = (end_pt_ - init_pt_).normalized() * planner_manager_->pp_.max_vel_ * (( end_pt_ - local_target_pt_ ).norm() / ((planner_manager_->pp_.max_vel_*planner_manager_->pp_.max_vel_)/(2*planner_manager_->pp_.max_acc_)));
      // cout << "A" << endl;
      local_target_vel_ = Eigen::Vector3d::Zero();
    }
    else
    {
      local_target_vel_ = planner_manager_->global_data_.getVelocity(target_t);
      if(wheel)local_target_vel_.z()=0.;
      // cout << "AA" << endl;
    }
  }

} // namespace haven_planner
