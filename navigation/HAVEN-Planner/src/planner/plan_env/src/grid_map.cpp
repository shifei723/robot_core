#include "plan_env/grid_map.h"
#include <cmath>
#include <limits>
#include <string>
#include <vector>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

namespace
{
template <typename T>
void load_parameter(rclcpp::Node *node, const std::string &name, T &value, const T &default_value)
{
  if (!node->has_parameter(name))
    node->declare_parameter<T>(name, default_value);
  node->get_parameter(name, value);
}
}  // namespace

void GridMap::initMap(rclcpp::Node *node)
{
  node_ = node;
  load_parameter(node_, "grid_map.subvoxel_ceiling_enabled",subvoxel_ceiling_,true);
  load_parameter(node_, "grid_map.ceiling_surface_margin",ceiling_surface_margin_,.01);
  if(!std::isfinite(ceiling_surface_margin_) || ceiling_surface_margin_<0.)
    throw std::invalid_argument("ceiling_surface_margin must be finite and nonnegative");
  load_parameter(node_, "grid_map.height_reference_tolerance", height_reference_tolerance_, .003);
  if (!std::isfinite(height_reference_tolerance_) || height_reference_tolerance_<0. || height_reference_tolerance_>.005)
    throw std::invalid_argument("height_reference_tolerance must be in [0, 0.005] m");
  load_parameter(node_, "grid_map.observed_free_enabled", observed_free_enabled_, false);
  load_parameter(node_, "grid_map.observed_free_timeout", observed_free_timeout_, .8);
  if (!std::isfinite(observed_free_timeout_) || observed_free_timeout_ <= 0.)
    throw std::invalid_argument("observed_free_timeout must be finite and positive");
  if (observed_free_enabled_) observed_free_sub_=node_->create_subscription<sensor_msgs::msg::PointCloud2>(
      "grid_map/observed_free",rclcpp::QoS(1).reliable().transient_local(),
      std::bind(&GridMap::observedFreeCallback,this,std::placeholders::_1));
  load_parameter(node_, "grid_map.ground_filter_enabled", ground_filter_enabled_, false);
  load_parameter(node_, "grid_map.ground_filter.voxel_size", ground_config_.voxel_size, .10);
  load_parameter(node_, "grid_map.ground_filter.seed_band", ground_config_.seed_band, .15);
  load_parameter(node_, "grid_map.ground_filter.distance", ground_config_.distance, .02);
  load_parameter(node_, "grid_map.ground_filter.max_tilt_deg", ground_config_.max_tilt_deg, 12.);
  load_parameter(node_, "grid_map.ground_filter.max_height_error", ground_config_.max_height_error, .04);
  load_parameter(node_, "grid_map.ground_filter.max_radius", ground_config_.max_radius, 3.);
  load_parameter(node_, "grid_map.ground_filter.min_span", ground_config_.min_span, .4);
  load_parameter(node_, "grid_map.ground_filter.support_margin", ground_config_.support_margin, .15);
  load_parameter(node_, "grid_map.ground_filter.min_inlier_ratio", ground_config_.min_inlier_ratio, .35);
  load_parameter(node_, "grid_map.ground_filter.max_below_ratio", ground_config_.max_below_ratio, .03);
  load_parameter(node_, "grid_map.ground_filter.min_points", ground_config_.min_points, 25);
  load_parameter(node_, "grid_map.ground_filter.max_samples", ground_config_.max_samples, 600);
  load_parameter(node_, "grid_map.ground_filter.iterations", ground_config_.iterations, 64);
  if (!ground_config_.valid()) throw std::invalid_argument("Invalid grid_map.ground_filter configuration");
  ground_debug_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("grid_map/ground_points", rclcpp::SensorDataQoS());
  obstacle_debug_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("grid_map/obstacle_points", rclcpp::SensorDataQoS());

  load_parameter(node_, "grid_map.dynamic_mask_sentinel", dynamic_mask_sentinel_, -1);
  load_parameter(node_, "grid_map.skip_invalid_depth", skip_invalid_depth_, true);
  load_parameter(node_, "grid_map.require_camera_info", require_camera_info_, false);
  load_parameter(node_, "grid_map.input_max_age",input_max_age_,.3);
  load_parameter(node_, "grid_map.pose_match_tolerance",pose_match_tolerance_,.02);
  if(!std::isfinite(input_max_age_) || input_max_age_<=0 || input_max_age_>.8 ||
     !std::isfinite(pose_match_tolerance_) || pose_match_tolerance_<=0 || pose_match_tolerance_>.1)
    throw std::invalid_argument("Invalid depth source-age or pose-match bound");
  std::string camera_info_topic;
  load_parameter(node_, "grid_map.camera_info_topic",camera_info_topic,std::string("/dynamic_obstacles/camera_info"));
  if(require_camera_info_) camera_info_sub_=node_->create_subscription<sensor_msgs::msg::CameraInfo>(
    camera_info_topic,10,[this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {camera_info_=msg;});

  /* get parameter */
  double x_size, y_size, z_size;
  load_parameter(node_, "grid_map.resolution", mp_.resolution_, -1.0);
  load_parameter(node_, "grid_map.sliding_map_size_x", x_size, -1.0);
  load_parameter(node_, "grid_map.sliding_map_size_y", y_size, -1.0);
  load_parameter(node_, "grid_map.sliding_map_size_z", z_size, -1.0);
  load_parameter(node_, "grid_map.local_update_range_x", mp_.local_update_range_(0), x_size / 2.0);
  load_parameter(node_, "grid_map.local_update_range_y", mp_.local_update_range_(1), y_size / 2.0);
  load_parameter(node_, "grid_map.local_update_range_z", mp_.local_update_range_(2), z_size / 2.0);
  
  load_parameter(node_, "grid_map.obstacles_inflation_z_up", mp_.obstacles_inflation_z_up, -1.0);
  load_parameter(node_, "grid_map.obstacles_inflation_z_down", mp_.obstacles_inflation_z_down, -1.0);
  load_parameter(node_, "grid_map.double_cylinder_radius", mp_.double_cylinder_radius_, -1.0);
  load_parameter(node_, "grid_map.double_cylinder_offset", mp_.double_cylinder_offset_, 0.0);
  load_parameter(node_, "grid_map.map_sliding_en", mp_.map_sliding_en_, true);
  load_parameter(node_, "grid_map.map_sliding_thresh", mp_.map_sliding_thresh_, mp_.resolution_);

  load_parameter(node_, "grid_map.fx", mp_.fx_, -1.0);
  load_parameter(node_, "grid_map.fy", mp_.fy_, -1.0);
  load_parameter(node_, "grid_map.cx", mp_.cx_, -1.0);
  load_parameter(node_, "grid_map.cy", mp_.cy_, -1.0);

  load_parameter(node_, "grid_map.depth_filter_maxdist", mp_.depth_filter_maxdist_, -1.0);
  load_parameter(node_, "grid_map.depth_filter_mindist", mp_.depth_filter_mindist_, -1.0);
  load_parameter(node_, "grid_map.depth_filter_margin", mp_.depth_filter_margin_, -1);
  load_parameter(node_, "grid_map.k_depth_scaling_factor", mp_.k_depth_scaling_factor_, -1.0);
  load_parameter(node_, "grid_map.skip_pixel", mp_.skip_pixel_, -1);

  load_parameter(node_, "grid_map.p_hit", mp_.p_hit_, -1.0);
  load_parameter(node_, "grid_map.p_miss", mp_.p_miss_, -1.0);
  load_parameter(node_, "grid_map.p_min", mp_.p_min_, -1.0);
  load_parameter(node_, "grid_map.p_max", mp_.p_max_, -1.0);
  load_parameter(node_, "grid_map.p_occ", mp_.p_occ_, -1.0);
  load_parameter(node_, "grid_map.max_ray_length", mp_.max_ray_length_, -0.1);
  load_parameter(node_, "grid_map.decay_log", mp_.decay_log_, 0.5);

  load_parameter(node_, "grid_map.height_min", mp_.height_min_pass_, 0.1722);
  load_parameter(node_, "grid_map.height_max", mp_.height_max_, 0.40);
  load_parameter(node_, "grid_map.ceiling_margin", mp_.ceiling_margin_, 0.03);
  load_parameter(node_, "grid_map.body_top_offset", mp_.body_top_offset_, 0.328);
  load_parameter(node_, "grid_map.allow_unverified_ceiling_clearance",
                 mp_.allow_unverified_ceiling_clearance_, false);

  double world_size_x = 0.0, world_size_y = 0.0;
  load_parameter(node_, "grid_map.world_bound_enable", mp_.world_bound_en_, true);
  load_parameter(node_, "grid_map.world_size_x", world_size_x, 0.0);
  load_parameter(node_, "grid_map.world_size_y", world_size_y, 0.0);

  load_parameter(node_, "grid_map.vis_height", mp_.vis_height_, 0.3);
  load_parameter(node_, "grid_map.show_occ_time", mp_.show_occ_time_, false);

  load_parameter(node_, "grid_map.frame_id", mp_.frame_id_, string("world"));
  load_parameter(node_, "grid_map.sliding_map_frame_id", mp_.sliding_map_frame_id_, string("sliding_map"));
  load_parameter(node_, "grid_map.ground_height", mp_.ground_height_, 0.0);
  mp_.base_ground_height_ = mp_.ground_height_;
  mp_.base_height_min_pass_ = mp_.height_min_pass_ - mp_.base_ground_height_;
  mp_.base_height_max_ = mp_.height_max_ - mp_.base_ground_height_;

  load_parameter(node_, "grid_map.sensor_type", mp_.sensor_type_, string("lidar"));
  load_parameter(node_, "grid_map.cloud_is_world", mp_.cloud_is_world_, true);
  load_parameter(node_, "grid_map.need_extrinsic", mp_.need_extrinsic_, true);

  /* 传感器外参 (base_link -> sensor): 由 xyz(米) + rpy(度) 装配。
     用 rpy 而非 16 元素矩阵, 是为了现场对着点云微调安装角。
     depth 的 rpy 叠加在"光学系(z前 x右 y下) -> 机体系(x前 y左 z上)"之上,
     rpy 全零即水平前视; 原先硬编码的 45 度上仰等价于 rpy = [0, -45, 0]。
     lidar 的点云已在机体朝向下, base_rot 取单位阵。 */
  const Eigen::Matrix3d optical_to_body = (Eigen::Matrix3d() <<
      0.0,  0.0, 1.0,
     -1.0,  0.0, 0.0,
      0.0, -1.0, 0.0).finished();

  auto load_extrinsic = [this](const std::string &prefix, const Eigen::Matrix3d &base_rot,
                               const std::vector<double> &xyz_default,
                               const std::vector<double> &rpy_default) {
    std::vector<double> xyz, rpy;
    load_parameter(node_, prefix + "_xyz", xyz, xyz_default);
    load_parameter(node_, prefix + "_rpy", rpy, rpy_default);
    if (xyz.size() != 3 || rpy.size() != 3)
    {
      RCLCPP_ERROR(node_->get_logger(),
                   "[GridMap] %s_xyz/_rpy must have 3 elements; falling back to defaults",
                   prefix.c_str());
      xyz = xyz_default;
      rpy = rpy_default;
    }
    constexpr double kDeg2Rad = M_PI / 180.0;
    const Eigen::Matrix3d rot =
        (Eigen::AngleAxisd(rpy[2] * kDeg2Rad, Eigen::Vector3d::UnitZ()) *
         Eigen::AngleAxisd(rpy[1] * kDeg2Rad, Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(rpy[0] * kDeg2Rad, Eigen::Vector3d::UnitX())).toRotationMatrix();
    Eigen::Matrix4d extrinsic = Eigen::Matrix4d::Identity();
    extrinsic.block<3, 3>(0, 0) = rot * base_rot;
    extrinsic.block<3, 1>(0, 3) = Eigen::Vector3d(xyz[0], xyz[1], xyz[2]);
    return extrinsic;
  };

  mp_.lidar_extrinsic_ = load_extrinsic("grid_map.lidar_extrinsic", Eigen::Matrix3d::Identity(),
                                        {-0.011, -0.02329, 0.04412}, {0.0, 0.0, 0.0});
  mp_.depth_extrinsic_ = load_extrinsic("grid_map.depth_extrinsic", optical_to_body,
                                        {-0.1517, 0.0, 0.0751}, {0.0, 0.0, 0.0});

  if (mp_.sensor_type_ != "lidar" && mp_.sensor_type_ != "depth")
  {
    RCLCPP_ERROR(node_->get_logger(), "[GridMap] invalid grid_map.sensor_type: %s; falling back to lidar",
                 mp_.sensor_type_.c_str());
    mp_.sensor_type_ = "lidar";
  }

  mp_.resolution_inv_ = 1 / mp_.resolution_;
  mp_.map_origin_ = Eigen::Vector3d(-x_size / 2.0, -y_size / 2.0, mp_.ground_height_);
  mp_.map_size_ = Eigen::Vector3d(x_size, y_size, z_size);

  // 世界边界: 向内收缩一个机体半径, 保证整车不会越界
  if (world_size_x > 0.0 && world_size_y > 0.0)
  {
    const double margin = std::max(0.0, mp_.double_cylinder_radius_);
    mp_.world_bound_min_ = Eigen::Vector2d(-world_size_x / 2.0 + margin, -world_size_y / 2.0 + margin);
    mp_.world_bound_max_ = Eigen::Vector2d(world_size_x / 2.0 - margin, world_size_y / 2.0 - margin);
  }
  else
  {
    mp_.world_bound_en_ = false;
    mp_.world_bound_min_.setZero();
    mp_.world_bound_max_.setZero();
  }
  if (mp_.world_bound_en_)
    RCLCPP_INFO(node_->get_logger(), "[GridMap] world bound x[%.2f, %.2f] y[%.2f, %.2f]",
                mp_.world_bound_min_(0), mp_.world_bound_max_(0),
                mp_.world_bound_min_(1), mp_.world_bound_max_(1));

  mp_.prob_hit_log_ = logit(mp_.p_hit_);
  mp_.prob_miss_log_ = logit(mp_.p_miss_);
  mp_.clamp_min_log_ = logit(mp_.p_min_);
  mp_.clamp_max_log_ = logit(mp_.p_max_);
  mp_.min_occupancy_log_ = logit(mp_.p_occ_);
  mp_.unknown_flag_ = 0.01;
  mp_.map_sliding_thresh_vox_ = std::max(1, static_cast<int>(std::ceil(mp_.map_sliding_thresh_ * mp_.resolution_inv_)));

  cout << "hit: " << mp_.prob_hit_log_ << endl;
  cout << "miss: " << mp_.prob_miss_log_ << endl;
  cout << "min log: " << mp_.clamp_min_log_ << endl;
  cout << "max: " << mp_.clamp_max_log_ << endl;
  cout << "thresh log: " << mp_.min_occupancy_log_ << endl;

  for (int i = 0; i < 3; ++i)
    mp_.map_voxel_num_(i) = ceil(mp_.map_size_(i) / mp_.resolution_);

  mp_.map_min_boundary_ = mp_.map_origin_;
  mp_.map_max_boundary_ = mp_.map_origin_ + mp_.map_size_;
  posToIndex(mp_.map_origin_, mp_.map_bound_min_idx_);
  mp_.map_bound_max_idx_ = mp_.map_bound_min_idx_ + mp_.map_voxel_num_ - Eigen::Vector3i::Ones();
  mp_.map_origin_idx_ = mp_.map_bound_min_idx_ + mp_.map_voxel_num_ / 2;
  updateMapBoundaryFromIndex();

  // initialize data buffers

  int buffer_size = mp_.map_voxel_num_(0) * mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2);

  surface_min_z_.assign(buffer_size,std::numeric_limits<float>::infinity());
  md_.occupancy_buffer_ = vector<double>(buffer_size, mp_.clamp_min_log_ - mp_.unknown_flag_);
  md_.occupancy_buffer_inflate_ = vector<char>(buffer_size, 0);
  md_.occupancy_buffer_inflate_cnt_ = vector<int>(buffer_size, 0);
  md_.in_occ_list_ = vector<char>(buffer_size, 0);
  md_.occ_cells_.clear();
  md_.occ_cells_.reserve(buffer_size / 32);
  rebuildInflationOffsets();

  md_.count_hit_and_miss_ = vector<short>(buffer_size, 0);
  md_.count_hit_ = vector<short>(buffer_size, 0);
  md_.flag_rayend_ = vector<char>(buffer_size, -1);
  md_.flag_traverse_ = vector<char>(buffer_size, -1);
  md_.flag_hit_ = vector<char>(buffer_size, -1);

  md_.raycast_num_ = 0;

  md_.proj_points_.resize(640 * 480 / mp_.skip_pixel_ / mp_.skip_pixel_);
  md_.proj_points_cnt = 0;

  /* init callback */
  tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(*node_);

  prior_applied_pub_=node_->create_publisher<sensor_msgs::msg::PointCloud2>("grid_map/static_prior_applied",1);
  if(node_->declare_parameter<bool>("grid_map.static_prior_enabled",false))
    prior_sub_=node_->create_subscription<sensor_msgs::msg::PointCloud2>("/dynamic_obstacles/static_prior",
      rclcpp::QoS(1).reliable().transient_local(),std::bind(&GridMap::priorCallback,this,std::placeholders::_1));
  if (mp_.sensor_type_ == "depth")
  {
    depth_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::Image>>();
    depth_pose_sub_ = std::make_shared<message_filters::Subscriber<nav_msgs::msg::Odometry>>();
    depth_sub_->subscribe(node_, "depth", rmw_qos_profile_sensor_data);
    depth_pose_sub_->subscribe(node_, "sensor_pose", rmw_qos_profile_sensor_data);

    sync_image_pose_.reset(new message_filters::Synchronizer<SyncPolicyImagePose>(
        SyncPolicyImagePose(100), *depth_sub_, *depth_pose_sub_));
    sync_image_pose_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(pose_match_tolerance_));
    sync_image_pose_->registerCallback(
        std::bind(&GridMap::depthPoseCallback, this, std::placeholders::_1, std::placeholders::_2));
  }
  else if (mp_.sensor_type_ == "lidar")
  {
    lidar_pose_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
        "sensor_pose", rclcpp::SensorDataQoS(),
        std::bind(&GridMap::sensorPoseCallback, this, std::placeholders::_1));
    cloud_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
        "cloud", rclcpp::SensorDataQoS(),
        std::bind(&GridMap::cloudCallback, this, std::placeholders::_1));
  }

  sliding_map_frame_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
      "body_pose", rclcpp::SensorDataQoS(),
      std::bind(&GridMap::slidingMapFrameCallback, this, std::placeholders::_1));

  occ_timer_ = node_->create_wall_timer(std::chrono::milliseconds(50),
                                        std::bind(&GridMap::updateOccupancyCallback, this));
  vis_timer_ = node_->create_wall_timer(std::chrono::milliseconds(50),
                                        std::bind(&GridMap::visCallback, this));

  map_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("grid_map/occupancy", rclcpp::SensorDataQoS());
  map_inf_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("grid_map/occupancy_inflate", rclcpp::SensorDataQoS());
  sliding_map_bbox_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>("grid_map/sliding_map_bbox", 10);

  unknown_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("grid_map/unknown", rclcpp::SensorDataQoS());
  depth_cloud_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("grid_map/depth_cloud", rclcpp::SensorDataQoS());
  extrinsic_pose_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>("grid_map/sensor_pose_extrinsic", 10);

  md_.occ_need_update_ = false;
  md_.use_cloud_update_ = false;
  md_.has_first_depth_ = false;
  md_.has_ray_pose_ = false;
  md_.has_cloud_ = false;
  md_.image_cnt_ = 0;
  md_.ray_pos_.setZero();
  md_.sliding_map_frame_pos_.setZero();
  md_.ray_q_ = Eigen::Quaterniond::Identity();

  md_.fuse_time_ = 0.0;
  md_.update_num_ = 0;
  md_.max_fuse_time_ = 0.0;
  md_.local_bound_min_ = mp_.map_bound_min_idx_;
  md_.local_bound_max_ = mp_.map_bound_max_idx_;

  // rand_noise_ = uniform_real_distribution<double>(-0.2, 0.2);
  // rand_noise2_ = normal_distribution<double>(0, 0.2);
  // random_device rd;
  // eng_ = default_random_engine(rd());
}

void GridMap::updateMapBoundaryFromIndex()
{
  mp_.map_bound_min_idx_ = mp_.map_origin_idx_ - mp_.map_voxel_num_ / 2;
  mp_.map_bound_max_idx_ = mp_.map_bound_min_idx_ + mp_.map_voxel_num_ - Eigen::Vector3i::Ones();

  mp_.map_min_boundary_ = mp_.map_bound_min_idx_.cast<double>() * mp_.resolution_;
  mp_.map_max_boundary_ = (mp_.map_bound_max_idx_.cast<double>() + Eigen::Vector3d::Ones()) * mp_.resolution_;
  mp_.map_origin_ = mp_.map_min_boundary_;
}

void GridMap::rebuildInflationOffsets()
{
  const double double_radius = std::max(0.0, mp_.double_cylinder_radius_);
  const int inf_step_xy = ceil(double_radius / mp_.resolution_);
  const int inf_step_z_up = ceil(mp_.obstacles_inflation_z_up / mp_.resolution_);
  const int inf_step_z_down = ceil(mp_.obstacles_inflation_z_down / mp_.resolution_);

  md_.inflate_offsets_.clear();
  for (int x = -inf_step_xy; x <= inf_step_xy; ++x)
    for (int y = -inf_step_xy; y <= inf_step_xy; ++y)
    {
      Eigen::Vector2d offset_xy(x * mp_.resolution_, y * mp_.resolution_);
      if (offset_xy.norm() > double_radius + 1e-12)
        continue;

      for (int z = -inf_step_z_down; z <= inf_step_z_up; ++z)
        md_.inflate_offsets_.push_back(Eigen::Vector3i(x, y, z));
    }

  // Circular ceiling stencils stay world-aligned; yaw rotates cylinder centers only.
  circular_stencils_.clear();
  md_.ceiling_offsets_.clear();
  for (int x = -inf_step_xy; x <= inf_step_xy; ++x)
    for (int y = -inf_step_xy; y <= inf_step_xy; ++y)
    {
      Eigen::Vector2d offset_xy(x * mp_.resolution_, y * mp_.resolution_);
      if (offset_xy.norm() > double_radius + 1e-12)
        continue;
      md_.ceiling_offsets_.push_back(offset_xy);
    }
}

/**
 * 天花板高度查询 (HAVEN)
 *
 * 在双圆柱足迹覆盖的所有 xy 列上, 对原始占据缓冲自地面向上扫描,
 * 返回首个占据体素底面的最小 z (即足迹内最低天花板)。
 * 高于 height_max_ + body_top_offset_ + ceiling_margin_ 的天花板对通行性
 * 和惩罚项都无影响, 扫描到该高度即止; 无占据返回 +inf。
 * 地面层 (体心 z <= ground_height_ + resolution_) 被忽略。
 *
 * 关键: 天花板下方必须是**已观测到的自由空间**。激光雷达装在车体
 * 高度, 墙体下半部分被墙面自身遮挡而从未被射线穿过, 处于未知状态;
 * 若把未知当作空间, 整堵墙都会被误判为“天花板很高, 可以通过”。
 * 因此遇到未知体素时把 clearance_verified 置 false。
 *
 * 注意: 未知时**不能**把返回值拉到 0 当哨兵。代价函数会把返回值
 * 当成真实天花板高度, 0 会被理解为“天花板就在地面”, 导致机器人
 * 在未知区域(启动时整张地图)全程被压到最低高度。
 */
void GridMap::setGroundZ(double z_ground)
{
  if (!std::isfinite(z_ground)) return;
  if (std::abs(mp_.ground_height_ - z_ground) > 1e-9) {
    prior_last_data_.clear(); prior_last_point_step_ = 0;
  }
  mp_.ground_height_ = z_ground;
  mp_.height_min_pass_ = mp_.base_height_min_pass_ + z_ground;
  mp_.height_max_ = mp_.base_height_max_ + z_ground;
}

int GridMap::refinedInflateOccupancy(const Eigen::Vector3i& id,double base_z) {
  const int address=toAddress(id);
  // Separate key range from the two freshness variants of XY column scans.
  const int key=2*mp_.map_voxel_num_.x()*mp_.map_voxel_num_.y()+address;
  auto cached=clearance_columns_.find(key);
  double lower=std::numeric_limits<double>::infinity();bool accounted=false;
  if(clearance_batch_ && cached!=clearance_columns_.end()) {
    lower=cached->second.first;accounted=cached->second.second>0.;
  } else {
    const int expected=md_.occupancy_buffer_inflate_cnt_[address];
    int sources=0;
    for(const auto& offset:md_.inflate_offsets_) {
      const Eigen::Vector3i source=id-offset;
      if(!isInMap(source))continue;
      if(md_.occupancy_buffer_[toAddress(source)]<=mp_.min_occupancy_log_)continue;
      ++sources;lower=std::min(lower,voxelCeilingLower(source));
    }
    accounted=expected>0 && sources==expected;
    if(clearance_batch_)clearance_columns_.emplace(key,std::make_pair(lower,accounted?1.:0.));
  }
  // Do not erase unexplained inflation or any low/side obstacle. Only an
  // entirely accounted set of overhead sources can authorize passage below.
  if(!accounted || !std::isfinite(lower))return 1;
  return base_z+mp_.body_top_offset_+mp_.ceiling_margin_<=lower ? 0 : 1;
}

double GridMap::voxelCeilingLower(const Eigen::Vector3i& id) {
  const double bottom=id.z()*mp_.resolution_;
  double lower=std::numeric_limits<double>::infinity();
  const int address=toAddress(id);
  if(md_.occupancy_buffer_[address]>mp_.min_occupancy_log_) {
    const double surface=surface_min_z_[address];
    lower=subvoxel_ceiling_ && std::isfinite(surface)?surface-ceiling_surface_margin_:bottom;
  }
  if(prior_voxels_.count(id)) {
    const auto surface=prior_surface_min_z_.find(id);
    const double bound=subvoxel_ceiling_ && surface!=prior_surface_min_z_.end()?
        surface->second-ceiling_surface_margin_:bottom;
    lower=std::min(lower,bound);
  }
  return std::isfinite(lower)?lower:bottom;
}

int GridMap::getExecutionInflateOccupancy(const Eigen::Vector3d& pos,double yaw,
                                           double radius,double offset) {
  if(!pos.allFinite() || !std::isfinite(yaw) || !std::isfinite(radius) || radius<0. ||
     !std::isfinite(offset) || offset<0. || !isInMap(pos))return -1;
  // A free wider search cylinder is also a free execution footprint. Include
  // both half-cell centre errors before using this sufficient certificate.
  if(std::abs(offset-mp_.double_cylinder_offset_)<1e-12 &&
     radius+std::sqrt(2.)*mp_.resolution_<=mp_.double_cylinder_radius_ &&
     getInflateOccupancy(pos,yaw)==0)return 0;
  const double extent=radius+mp_.resolution_*std::sqrt(.5);
  Eigen::Vector3i base;posToIndex(pos,base);
  const int down=int(std::ceil(mp_.obstacles_inflation_z_down/mp_.resolution_));
  const int up=int(std::ceil(mp_.obstacles_inflation_z_up/mp_.resolution_));
  for(double side:{-1.,1.}) {
    const Eigen::Vector2d centre=pos.head<2>()+side*offset*Eigen::Vector2d(std::cos(yaw),std::sin(yaw));
    const int x0=int(std::floor((centre.x()-extent)*mp_.resolution_inv_));
    const int x1=int(std::floor((centre.x()+extent)*mp_.resolution_inv_));
    const int y0=int(std::floor((centre.y()-extent)*mp_.resolution_inv_));
    const int y1=int(std::floor((centre.y()+extent)*mp_.resolution_inv_));
    for(int x=x0;x<=x1;++x)for(int y=y0;y<=y1;++y) {
      const Eigen::Vector2d voxel((x+.5)*mp_.resolution_,(y+.5)*mp_.resolution_);
      if((voxel-centre).squaredNorm()>extent*extent)continue;
      // Separate cache namespace from ceiling scans and refined inflation.
      // The map is immutable within a clearance batch; include the base Z
      // cell because the vertical inflation range translates with it.
      const Eigen::Vector3i column(x,y,base.z());
      if(!isInMap(column))continue; // same clipped-map contract as inflation
      const int key=2*mp_.map_voxel_num_.x()*mp_.map_voxel_num_.y()+
          int(md_.occupancy_buffer_.size())+toAddress(column);
      auto cached=clearance_columns_.find(key);
      double lower=std::numeric_limits<double>::infinity();bool occupied=false;
      if(clearance_batch_ && cached!=clearance_columns_.end()) {
        lower=cached->second.first;occupied=cached->second.second>0.;
      } else {
        for(int z=base.z()-up;z<=base.z()+down;++z) {
          const Eigen::Vector3i source(x,y,z);
          if(!isInMap(source))continue;
          if(md_.occupancy_buffer_[toAddress(source)]<=mp_.min_occupancy_log_ && !prior_voxels_.count(source))continue;
          occupied=true;lower=std::min(lower,voxelCeilingLower(source));
        }
        if(clearance_batch_)clearance_columns_.emplace(key,std::make_pair(lower,occupied?1.:0.));
      }
      if(occupied && (!subvoxel_ceiling_ || pos.z()+mp_.body_top_offset_+mp_.ceiling_margin_>lower))return 1;
    }
  }
  return 0;
}

double GridMap::queryCeilingHeight(const Eigen::Vector3d& pos, double yaw,
                                   bool* clearance_verified, double radius, double offset)
{
  bool verified = true;
  double lowest_unknown = std::numeric_limits<double>::infinity();
  const std::vector<Eigen::Vector2d>* footprint=&md_.ceiling_offsets_;
  if(radius>=0.) {
    auto found=circular_stencils_.find(radius);
    if(found==circular_stencils_.end()) {
      std::vector<Eigen::Vector2d> points;
      const int cells=int(std::ceil(radius/mp_.resolution_));
      for(int x=-cells;x<=cells;++x)for(int y=-cells;y<=cells;++y)
        if(std::hypot(x*mp_.resolution_,y*mp_.resolution_)<=radius)
          points.emplace_back(x*mp_.resolution_,y*mp_.resolution_);
      found=circular_stencils_.emplace(radius,std::move(points)).first;
    }
    footprint=&found->second;
  }
  if (offset < 0.0) offset=mp_.double_cylinder_offset_;
  const double z_limit = mp_.height_max_ + mp_.body_top_offset_ + mp_.ceiling_margin_;
  const double z_start = mp_.ground_height_ + mp_.resolution_;
  if (z_limit <= z_start)
  {
    if (clearance_verified) *clearance_verified = false;
    return std::numeric_limits<double>::infinity();
  }

  const double unknown_thresh = mp_.clamp_min_log_ - 1e-3;
  const double free_age = node_->now().seconds()-observed_free_stamp_;
  const bool free_ready = observed_free_enabled_ && observed_free_stamp_>=0. && free_age>=-.05 && free_age<=observed_free_timeout_;
  const double cos_yaw = std::cos(yaw);
  const double sin_yaw = std::sin(yaw);

  Eigen::Vector3i id_start, id_limit;
  posToIndex(Eigen::Vector3d(pos(0), pos(1), z_start), id_start);
  // This query excludes voxel CENTRES at/below ground + resolution (see
  // contract above), not voxel bottom faces. Bottom-face indexing includes
  // the ground cell whenever FK/odometry leave a small negative ground offset.
  // Keep the exclusion criterion stable under Float32 transport roundoff.
  const double ground_roundoff=4.*std::numeric_limits<float>::epsilon()*std::max(1.,std::abs(z_start));
  id_start.z()=static_cast<int>(std::floor((z_start+.5*mp_.resolution_+ground_roundoff)*mp_.resolution_inv_));
  posToIndex(Eigen::Vector3d(pos(0), pos(1), z_limit+(subvoxel_ceiling_?ceiling_surface_margin_:0.)), id_limit);

  double z_ceil = std::numeric_limits<double>::infinity();

  for (int side = -1; side <= 1; side += 2)
  {
    // 双圆柱前后圆心 (机体坐标系偏移按 yaw 旋转)
    const double cx = pos(0) + side * offset * cos_yaw;
    const double cy = pos(1) + side * offset * sin_yaw;

    for (const auto& off : *footprint)
    {
      // A circle is yaw invariant. Rotating its discrete sampling lattice
      // changes which map columns are visited and creates spurious changes
      // in clearance when the robot merely turns at the same position.
      const double px = cx + off(0);
      const double py = cy + off(1);

      Eigen::Vector3i id_xy;
      posToIndex(Eigen::Vector3d(px, py, 0.0), id_xy);
      if (id_xy(0) < mp_.map_bound_min_idx_(0) || id_xy(0) > mp_.map_bound_max_idx_(0) ||
          id_xy(1) < mp_.map_bound_min_idx_(1) || id_xy(1) > mp_.map_bound_max_idx_(1))
      {
        verified = false;  // 足迹超出地图, 无法确认安全
        continue;
      }

      const int column_key=(free_ready ? mp_.map_voxel_num_.x()*mp_.map_voxel_num_.y() : 0)+
          getLocalIndex(id_xy.x(),0)*mp_.map_voxel_num_.y()+getLocalIndex(id_xy.y(),1);
      auto cached=clearance_columns_.find(column_key);
      double column_ceiling=std::numeric_limits<double>::infinity();
      double column_unknown=std::numeric_limits<double>::infinity();
      if(clearance_batch_ && cached!=clearance_columns_.end()) {
        column_ceiling=cached->second.first;column_unknown=cached->second.second;
      } else {
        const auto prior=prior_columns_.find(id_xy.head<2>());
        if(prior!=prior_columns_.end())column_ceiling=prior->second;
        const int iz_begin=std::max(id_start(2),mp_.map_bound_min_idx_(2));
        int iz_end=std::min(id_limit(2),mp_.map_bound_max_idx_(2));
        if(prior!=prior_columns_.end())
          iz_end=std::min(iz_end,static_cast<int>(std::ceil((prior->second+(subvoxel_ceiling_?ceiling_surface_margin_:0.))*mp_.resolution_inv_))-1);
        for(int iz=iz_begin;iz<=iz_end;++iz) {
          const double log_odds=md_.occupancy_buffer_[toAddress(id_xy(0),id_xy(1),iz)];
          if(log_odds>mp_.min_occupancy_log_) {
            column_ceiling=std::min(column_ceiling,voxelCeilingLower(Eigen::Vector3i(id_xy.x(),id_xy.y(),iz)));
            // A higher measured cell can have a lower confidence bound than
            // a voxel-only hit when uncertainty exceeds one cell. Stop only
            // once no higher cell can improve the current lower bound.
            if((iz+1)*mp_.resolution_-(subvoxel_ceiling_?ceiling_surface_margin_:0.)>=column_ceiling)break;
            continue;
          }
          if(log_odds<unknown_thresh && !(free_ready && observed_free_voxels_.count(Eigen::Vector3i(id_xy.x(),id_xy.y(),iz))))
            column_unknown=std::min(column_unknown,iz*mp_.resolution_);
        }
        if(clearance_batch_)clearance_columns_.emplace(column_key,std::make_pair(column_ceiling,column_unknown));
      }
      z_ceil=std::min(z_ceil,column_ceiling);
      lowest_unknown=std::min(lowest_unknown,column_unknown);
    }
  }

  // Only unknown volume BELOW the lowest footprint ceiling can obstruct the fitted body.
  // Measured surfaces originate in FLOAT32 PointCloud2 fields. Only absorb
  // their representational roundoff, never an unknown voxel or sensor error.
  const double roundoff=2.*std::numeric_limits<float>::epsilon()*std::max(1.,std::abs(z_limit));
  verified = verified && lowest_unknown >= std::min(z_ceil,z_limit)-roundoff;
  if (clearance_verified) *clearance_verified = verified;
  return z_ceil;
}

void GridMap::resetAllMapData()
{
  std::fill(surface_min_z_.begin(),surface_min_z_.end(),std::numeric_limits<float>::infinity());
  std::fill(md_.occupancy_buffer_.begin(), md_.occupancy_buffer_.end(), mp_.clamp_min_log_ - mp_.unknown_flag_);
  std::fill(md_.occupancy_buffer_inflate_.begin(), md_.occupancy_buffer_inflate_.end(), 0);
  std::fill(md_.occupancy_buffer_inflate_cnt_.begin(), md_.occupancy_buffer_inflate_cnt_.end(), 0);
  std::fill(md_.count_hit_and_miss_.begin(), md_.count_hit_and_miss_.end(), 0);
  std::fill(md_.count_hit_.begin(), md_.count_hit_.end(), 0);
  std::fill(md_.flag_rayend_.begin(), md_.flag_rayend_.end(), -1);
  std::fill(md_.flag_traverse_.begin(), md_.flag_traverse_.end(), -1);
  std::fill(md_.flag_hit_.begin(), md_.flag_hit_.end(), -1);
  std::queue<Eigen::Vector3i> empty;
  std::swap(md_.cache_voxel_, empty);
  std::fill(md_.in_occ_list_.begin(), md_.in_occ_list_.end(), 0);
  md_.occ_cells_.clear();
}

void GridMap::hashIdToGlobalIndex(int addr, Eigen::Vector3i& id_g) const
{
  Eigen::Vector3i id_l;
  id_l(0) = addr / (mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2));
  id_l(1) = (addr - id_l(0) * mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2)) / mp_.map_voxel_num_(2);
  id_l(2) = addr - id_l(0) * mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2) -
            id_l(1) * mp_.map_voxel_num_(2);

  for (int i = 0; i < 3; ++i)
  {
    const int min_l = getLocalIndex(mp_.map_bound_min_idx_(i), i);
    int dist = id_l(i) - min_l;
    if (dist < 0)
      dist += mp_.map_voxel_num_(i);
    id_g(i) = mp_.map_bound_min_idx_(i) + dist;
  }
}

void GridMap::updateInflationLayer(const Eigen::Vector3i& id, int delta,
                                   const vector<Eigen::Vector3i>& offsets,
                                   std::vector<int>& cnt_buffer,
                                   std::vector<char>& flag_buffer,
                                   const std::vector<char>* ignore_mask)
{
  for (const auto& offset : offsets)
  {
    const Eigen::Vector3i inf_id = id + offset;
    if (!isInMap(inf_id))
      continue;

    const int addr = toAddress(inf_id);
    if (ignore_mask && (*ignore_mask)[addr])
      continue;

    cnt_buffer[addr] += delta;
    if (cnt_buffer[addr] < 0)
      cnt_buffer[addr] = 0;
    flag_buffer[addr] = cnt_buffer[addr] > 0 ? 1 : 0;
  }
}

void GridMap::updateInflation(const Eigen::Vector3i& id, int delta, const std::vector<char>* ignore_mask)
{
  updateInflationLayer(id, delta, md_.inflate_offsets_, md_.occupancy_buffer_inflate_cnt_,
                       md_.occupancy_buffer_inflate_, ignore_mask);
}

void GridMap::applyOccupancyUpdate(const Eigen::Vector3i& id, double new_log_odds)
{
  if (!isInMap(id))
    return;

  const int addr = toAddress(id);
  const bool was_occ = md_.occupancy_buffer_[addr] > mp_.min_occupancy_log_;
  const bool now_occ = new_log_odds > mp_.min_occupancy_log_;

  // Retain early positive hit evidence until it becomes occupied. Clear it
  // when negative/free evidence removes occupancy; sliding/reset clears too.
  if(!now_occ && new_log_odds<=md_.occupancy_buffer_[addr])
    surface_min_z_[addr]=std::numeric_limits<float>::infinity();
  md_.occupancy_buffer_[addr] = new_log_odds;
  if (was_occ != now_occ)
    updateInflation(id, now_occ ? 1 : -1);

  // 新增占位的 cell 登记到地址表, 供自由空间证据衰减遍历 (移除采用惰性删除)
  if (now_occ && !md_.in_occ_list_[addr])
  {
    md_.in_occ_list_[addr] = 1;
    md_.occ_cells_.push_back(addr);
  }
}

void GridMap::resetCellByAddress(int addr)
{
  Eigen::Vector3i id_g;
  hashIdToGlobalIndex(addr, id_g);
  if (md_.occupancy_buffer_[addr] > mp_.min_occupancy_log_)
    updateInflation(id_g, -1);

  surface_min_z_[addr]=std::numeric_limits<float>::infinity();
  md_.occupancy_buffer_[addr] = mp_.clamp_min_log_ - mp_.unknown_flag_;
  md_.count_hit_[addr] = 0;
  md_.count_hit_and_miss_[addr] = 0;
  md_.flag_rayend_[addr] = -1;
  md_.flag_traverse_[addr] = -1;
  md_.flag_hit_[addr] = -1;
}

void GridMap::resetCellByAddressForSliding(int addr, const std::vector<char>& clear_mask)
{
  Eigen::Vector3i id_g;
  hashIdToGlobalIndex(addr, id_g);
  if (md_.occupancy_buffer_[addr] > mp_.min_occupancy_log_)
    updateInflation(id_g, -1, &clear_mask);
}

void GridMap::updateSlidingMap(const Eigen::Vector3d& center)
{
  if (!mp_.map_sliding_en_)
    return;

  Eigen::Vector3i new_origin_idx;
  posToIndex(center, new_origin_idx);
  const Eigen::Vector3i shift_num = new_origin_idx - mp_.map_origin_idx_;
  if (shift_num.cwiseAbs().maxCoeff() < mp_.map_sliding_thresh_vox_)
    return;

  if ((shift_num.cwiseAbs().array() >= mp_.map_voxel_num_.array()).any())
  {
    resetAllMapData();
    mp_.map_origin_idx_ = new_origin_idx;
    updateMapBoundaryFromIndex();
    md_.local_bound_min_ = mp_.map_bound_min_idx_;
    md_.local_bound_max_ = mp_.map_bound_max_idx_;
    return;
  }

  const int buffer_size = mp_.map_voxel_num_(0) * mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2);
  std::vector<char> clear_mask(buffer_size, 0);
  std::vector<int> clear_addrs;
  clear_addrs.reserve(buffer_size / 8);

  auto add_clear_addr = [&](const Eigen::Vector3i& id_l) {
    const int addr = toAddressLocal(id_l);
    if (!clear_mask[addr])
    {
      clear_mask[addr] = 1;
      clear_addrs.push_back(addr);
    }
  };

  for (int dim = 0; dim < 3; ++dim)
  {
    const int shift = shift_num(dim);
    if (shift == 0)
      continue;

    if (shift > 0)
    {
      for (int k = 0; k < shift; ++k)
      {
        const int clear_g = mp_.map_bound_min_idx_(dim) + k;
        const int clear_l = getLocalIndex(clear_g, dim);

        for (int a = 0; a < mp_.map_voxel_num_((dim + 1) % 3); ++a)
          for (int b = 0; b < mp_.map_voxel_num_((dim + 2) % 3); ++b)
          {
            Eigen::Vector3i id_l;
            id_l(dim) = clear_l;
            id_l((dim + 1) % 3) = a;
            id_l((dim + 2) % 3) = b;
            add_clear_addr(id_l);
          }
      }
    }
    else
    {
      for (int k = 0; k < -shift; ++k)
      {
        const int clear_g = mp_.map_bound_max_idx_(dim) - k;
        const int clear_l = getLocalIndex(clear_g, dim);

        for (int a = 0; a < mp_.map_voxel_num_((dim + 1) % 3); ++a)
          for (int b = 0; b < mp_.map_voxel_num_((dim + 2) % 3); ++b)
          {
            Eigen::Vector3i id_l;
            id_l(dim) = clear_l;
            id_l((dim + 1) % 3) = a;
            id_l((dim + 2) % 3) = b;
            add_clear_addr(id_l);
          }
      }
    }
  }

  for (int addr : clear_addrs)
    resetCellByAddressForSliding(addr, clear_mask);

  for (int addr : clear_addrs)
  {
    surface_min_z_[addr]=std::numeric_limits<float>::infinity();
    md_.occupancy_buffer_[addr] = mp_.clamp_min_log_ - mp_.unknown_flag_;
    md_.occupancy_buffer_inflate_cnt_[addr] = 0;
    md_.occupancy_buffer_inflate_[addr] = 0;
    md_.count_hit_[addr] = 0;
    md_.count_hit_and_miss_[addr] = 0;
    md_.flag_rayend_[addr] = -1;
    md_.flag_traverse_[addr] = -1;
    md_.flag_hit_[addr] = -1;
  }

  mp_.map_origin_idx_ = new_origin_idx;
  updateMapBoundaryFromIndex();
  boundIndex(md_.local_bound_min_);
  boundIndex(md_.local_bound_max_);
}

void GridMap::resetBuffer()
{
  resetAllMapData();
  md_.local_bound_min_ = mp_.map_bound_min_idx_;
  md_.local_bound_max_ = mp_.map_bound_max_idx_;
}

void GridMap::resetBuffer(Eigen::Vector3d min_pos, Eigen::Vector3d max_pos)
{
  Eigen::Vector3i min_id, max_id;
  posToIndex(min_pos, min_id);
  posToIndex(max_pos, max_id);

  boundIndex(min_id);
  boundIndex(max_id);

  for (int x = min_id(0); x <= max_id(0); ++x)
    for (int y = min_id(1); y <= max_id(1); ++y)
    {
      for (int z = min_id(2); z <= max_id(2); ++z)
      {
        resetCellByAddress(toAddress(x, y, z));
      }
    }
}

int GridMap::setCacheOccupancy(Eigen::Vector3d pos, int occ)
{
  if (occ != 1 && occ != 0)
    return INVALID_IDX;

  Eigen::Vector3i id;
  posToIndex(pos, id);
  if (!isInMap(id))
    return INVALID_IDX;

  int idx_ctns = toAddress(id);

  md_.count_hit_and_miss_[idx_ctns] += 1;

  if (md_.count_hit_and_miss_[idx_ctns] == 1)
  {
    md_.cache_voxel_.push(id);
  }

  if (occ == 1)
  {
    const float measured=std::nextafter(static_cast<float>(pos.z()),-std::numeric_limits<float>::infinity());
    surface_min_z_[idx_ctns]=std::min(surface_min_z_[idx_ctns],measured);
    md_.count_hit_[idx_ctns] += 1;
    md_.flag_hit_[idx_ctns] = md_.raycast_num_;
  }

  return idx_ctns;
}

void GridMap::projectDepthImage()
{
  // md_.proj_points_.clear();
  md_.proj_points_cnt = 0;

  uint16_t *row_ptr;
  // int cols = current_img_.cols, rows = current_img_.rows;
  int cols = md_.depth_image_.cols;
  int rows = md_.depth_image_.rows;
  // Runtime CameraInfo permits resolutions other than the legacy 640x480.
  if(mp_.skip_pixel_<=0) return;
  md_.proj_points_.resize(((rows+mp_.skip_pixel_-1)/mp_.skip_pixel_)*
                          ((cols+mp_.skip_pixel_-1)/mp_.skip_pixel_));

  double depth;

  Eigen::Matrix3d sensor_r = md_.ray_q_.toRotationMatrix();

  // cout << "rotate: " << md_.ray_q_.toRotationMatrix() << endl;
  // std::cout << "pos in proj: " << md_.ray_pos_ << std::endl;

  if (!md_.has_first_depth_)
  {
    md_.has_first_depth_ = true;
    return;
  }

  Eigen::Vector3d pt_cur, pt_world;
  const double inv_factor = 1.0 / mp_.k_depth_scaling_factor_;

  for (int v = mp_.depth_filter_margin_; v < rows - mp_.depth_filter_margin_; v += mp_.skip_pixel_)
  {
    row_ptr = md_.depth_image_.ptr<uint16_t>(v) + mp_.depth_filter_margin_;

    for (int u = mp_.depth_filter_margin_; u < cols - mp_.depth_filter_margin_; u += mp_.skip_pixel_)
    {
      const uint16_t raw_depth = *row_ptr;
      depth = raw_depth * inv_factor;
      row_ptr = row_ptr + mp_.skip_pixel_;
      if (raw_depth == dynamic_mask_sentinel_ || (skip_invalid_depth_ && raw_depth == 0)) continue;

      // filter depth
      // depth += rand_noise_(eng_);
      // if (depth > 0.01) depth += rand_noise2_(eng_);

      if (raw_depth == 0)
      {
        depth = mp_.max_ray_length_ + 0.1;
      }
      else if (depth < mp_.depth_filter_mindist_)
      {
        continue;
      }
      else if (depth > mp_.depth_filter_maxdist_)
      {
        depth = std::min(depth,mp_.max_ray_length_ + 0.1);
      }

      // project to world frame
      pt_cur(0) = (u - mp_.cx_) * depth / mp_.fx_;
      pt_cur(1) = (v - mp_.cy_) * depth / mp_.fy_;
      pt_cur(2) = depth;

      pt_world = sensor_r * pt_cur + md_.ray_pos_;
      // if (!isInMap(pt_world)) {
      //   pt_world = closetPointInMap(pt_world, md_.ray_pos_);
      // }

      md_.proj_points_[md_.proj_points_cnt++] = pt_world;
    }
  }
}

void GridMap::raycastProcess()
{
  // if (md_.proj_points_.size() == 0)
  if (md_.proj_points_cnt == 0)
    return;

  if (!md_.ray_pos_.allFinite()) return;
  updateSlidingMap(md_.ray_pos_);
  if (ground_filter_enabled_) {
    const auto start = std::chrono::steady_clock::now();
    ground_result_ = haven_planner::ground::classify(md_.proj_points_, md_.proj_points_cnt,
        md_.ray_pos_, mp_.ground_height_, mp_.max_ray_length_, ground_config_);
    const double ms = std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
    RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
        "[GroundFilter] %s seeds=%zu inliers=%zu ground=%zu/%d rms=%.4f height_error=%.4f fit_ms=%.2f",
        ground_result_.reason.c_str(), ground_result_.samples, ground_result_.inliers,
        ground_result_.ground_count, md_.proj_points_cnt, ground_result_.rms, ground_result_.height_error, ms);
    publishGroundDebug();
  }

  md_.raycast_num_ += 1;

  int vox_idx;
  double length;

  // bounding box of updated region
  double min_x = mp_.map_max_boundary_(0);
  double min_y = mp_.map_max_boundary_(1);
  double min_z = mp_.map_max_boundary_(2);

  double max_x = mp_.map_min_boundary_(0);
  double max_y = mp_.map_min_boundary_(1);
  double max_z = mp_.map_min_boundary_(2);

  RayCaster raycaster;
  Eigen::Vector3d half = Eigen::Vector3d(0.5, 0.5, 0.5);
  Eigen::Vector3d ray_pt, pt_w;

  for (int i = 0; i < md_.proj_points_cnt; ++i)
  {
    pt_w = md_.proj_points_[i];
    if (!pt_w.allFinite()) continue;

    // set flag for projected point

    if (!isInMap(pt_w))
    {
      pt_w = closetPointInMap(pt_w, md_.ray_pos_);

      length = (pt_w - md_.ray_pos_).norm();
      if (length > mp_.max_ray_length_)
      {
        pt_w = (pt_w - md_.ray_pos_) / length * mp_.max_ray_length_ + md_.ray_pos_;
      }
      vox_idx = setCacheOccupancy(pt_w, 0);
    }
    else
    {
      length = (pt_w - md_.ray_pos_).norm();

      if (length > mp_.max_ray_length_)
      {
        pt_w = (pt_w - md_.ray_pos_) / length * mp_.max_ray_length_ + md_.ray_pos_;
        vox_idx = setCacheOccupancy(pt_w, 0);
      }
      else
      {
        // Ground contributes free-space evidence only, including the endpoint.
        const bool ground = ground_filter_enabled_ && ground_result_.ground[i];
        vox_idx = setCacheOccupancy(pt_w, ground ? 0 : 1);
      }
    }

    max_x = max(max_x, pt_w(0));
    max_y = max(max_y, pt_w(1));
    max_z = max(max_z, pt_w(2));

    min_x = min(min_x, pt_w(0));
    min_y = min(min_y, pt_w(1));
    min_z = min(min_z, pt_w(2));

    // raycasting between ray origin and point

    if (vox_idx != INVALID_IDX)
    {
      if (md_.flag_rayend_[vox_idx] == md_.raycast_num_)
      {
        continue;
      }
      else
      {
        md_.flag_rayend_[vox_idx] = md_.raycast_num_;
      }
    }

    raycaster.setInput(pt_w / mp_.resolution_, md_.ray_pos_ / mp_.resolution_);

    while (raycaster.step(ray_pt))
    {
      Eigen::Vector3d tmp = (ray_pt + half) * mp_.resolution_;
      length = (tmp - md_.ray_pos_).norm();

      vox_idx = setCacheOccupancy(tmp, 0);

      if (vox_idx != INVALID_IDX)
      {
        if (md_.flag_traverse_[vox_idx] == md_.raycast_num_)
        {
          break;
        }
        else
        {
          md_.flag_traverse_[vox_idx] = md_.raycast_num_;
        }
      }
    }
  }

  min_x = min(min_x, md_.ray_pos_(0));
  min_y = min(min_y, md_.ray_pos_(1));
  min_z = min(min_z, md_.ray_pos_(2));

  max_x = max(max_x, md_.ray_pos_(0));
  max_y = max(max_y, md_.ray_pos_(1));
  max_z = max(max_z, md_.ray_pos_(2));
  max_z = max(max_z, mp_.ground_height_);

  posToIndex(Eigen::Vector3d(max_x, max_y, max_z), md_.local_bound_max_);
  posToIndex(Eigen::Vector3d(min_x, min_y, min_z), md_.local_bound_min_);
  boundIndex(md_.local_bound_min_);
  boundIndex(md_.local_bound_max_);

  // update occupancy cached in queue
  Eigen::Vector3d local_range_min = md_.ray_pos_ - mp_.local_update_range_;
  Eigen::Vector3d local_range_max = md_.ray_pos_ + mp_.local_update_range_;

  Eigen::Vector3i min_id, max_id;
  posToIndex(local_range_min, min_id);
  posToIndex(local_range_max, max_id);
  boundIndex(min_id);
  boundIndex(max_id);

  // std::cout << "cache all: " << md_.cache_voxel_.size() << std::endl;

  while (!md_.cache_voxel_.empty())
  {

    Eigen::Vector3i idx = md_.cache_voxel_.front();
    int idx_ctns = toAddress(idx);
    md_.cache_voxel_.pop();

    double log_odds_update =
        haven_planner::ground::occupiedVote(md_.count_hit_[idx_ctns], md_.count_hit_and_miss_[idx_ctns], ground_filter_enabled_) ? mp_.prob_hit_log_ : mp_.prob_miss_log_;

    md_.count_hit_[idx_ctns] = md_.count_hit_and_miss_[idx_ctns] = 0;

    if (log_odds_update >= 0 && md_.occupancy_buffer_[idx_ctns] >= mp_.clamp_max_log_)
    {
      continue;
    }
    else if (log_odds_update <= 0 && md_.occupancy_buffer_[idx_ctns] <= mp_.clamp_min_log_)
    {
      applyOccupancyUpdate(idx, mp_.clamp_min_log_);
      continue;
    }

    bool in_local = idx(0) >= min_id(0) && idx(0) <= max_id(0) && idx(1) >= min_id(1) &&
                    idx(1) <= max_id(1) && idx(2) >= min_id(2) && idx(2) <= max_id(2);
    if (!in_local)
    {
      applyOccupancyUpdate(idx, mp_.clamp_min_log_);
    }

    const double new_log_odds =
        std::min(std::max(md_.occupancy_buffer_[idx_ctns] + log_odds_update, mp_.clamp_min_log_),
                 mp_.clamp_max_log_);
    applyOccupancyUpdate(idx, new_log_odds);
  }

  decayUnobservedOccupied();
}

/**
 * Accelerate clearing only where a current ray supplies free-space evidence.
 * Unseen, occluded cells retain occupancy; otherwise static walls disappear
 * behind nearer surfaces and the planner can drive through them.
 */
void GridMap::decayUnobservedOccupied()
{
  if (mp_.decay_log_ <= 0.0)
    return;

  const double max_range_sq = mp_.max_ray_length_ * mp_.max_ray_length_;

  size_t write = 0;
  for (size_t read = 0; read < md_.occ_cells_.size(); ++read)
  {
    const int addr = md_.occ_cells_[read];

    // 惰性删除: 已不再占位 (被清除或随地图滑动重置)
    if (md_.occupancy_buffer_[addr] <= mp_.min_occupancy_log_)
    {
      md_.in_occ_list_[addr] = 0;
      continue;
    }

    md_.occ_cells_[write++] = addr;

    // 只保护真实命中点。射线穿过的旧占位已经获得 miss，仍叠加衰减，
    // 避免饱和 log-odds 需要多帧才能跌破占位阈值。
    if (md_.flag_hit_[addr] == md_.raycast_num_ ||
        md_.flag_traverse_[addr] != md_.raycast_num_)
      continue;  // Occlusion is not evidence of free space.

    Eigen::Vector3i id_g;
    hashIdToGlobalIndex(addr, id_g);
    Eigen::Vector3d pos;
    indexToPos(id_g, pos);

    // 超出传感器量程 → 本来就观测不到, 不应该凭空衰减它
    if ((pos - md_.ray_pos_).squaredNorm() > max_range_sq)
      continue;

    const double new_log_odds =
        std::max(md_.occupancy_buffer_[addr] - mp_.decay_log_, mp_.clamp_min_log_);
    applyOccupancyUpdate(id_g, new_log_odds);
  }

  md_.occ_cells_.resize(write);
}

Eigen::Vector3d GridMap::closetPointInMap(const Eigen::Vector3d &pt, const Eigen::Vector3d &ray_pos)
{
  Eigen::Vector3d diff = pt - ray_pos;
  Eigen::Vector3d max_tc = mp_.map_max_boundary_ - ray_pos;
  Eigen::Vector3d min_tc = mp_.map_min_boundary_ - ray_pos;

  double min_t = 1000000;

  for (int i = 0; i < 3; ++i)
  {
    if (fabs(diff[i]) > 0)
    {

      double t1 = max_tc[i] / diff[i];
      if (t1 > 0 && t1 < min_t)
        min_t = t1;

      double t2 = min_tc[i] / diff[i];
      if (t2 > 0 && t2 < min_t)
        min_t = t2;
    }
  }

  return ray_pos + (min_t - 1e-3) * diff;
}

void GridMap::visCallback()
{

  publishMap();
  publishMapInflate(true);
  publishSlidingMapFrame();
  publishSlidingMapBBox();
  publishDepthCloud();
}

void GridMap::updateOccupancyCallback()
{
  if (!md_.occ_need_update_)
    return;

  /* update occupancy */
  // ros::Time t1, t2, t3, t4;
  // t1 = ros::Time::now();

  if (!md_.use_cloud_update_)
    projectDepthImage();
  // t2 = ros::Time::now();
  raycastProcess();
  // t3 = ros::Time::now();

  // t4 = ros::Time::now();

  // cout << setprecision(7);
  // cout << "t2=" << (t2-t1).toSec() << " t3=" << (t3-t2).toSec() << " t4=" << (t4-t3).toSec() << endl;;

  // md_.fuse_time_ += (t2 - t1).toSec();
  // md_.max_fuse_time_ = max(md_.max_fuse_time_, (t2 - t1).toSec());

  // if (mp_.show_occ_time_)
  //   ROS_WARN("Fusion: cur t = %lf, avg t = %lf, max t = %lf", (t2 - t1).toSec(),
  //            md_.fuse_time_ / md_.update_num_, md_.max_fuse_time_);

  md_.occ_need_update_ = false;
  md_.use_cloud_update_ = false;
}

void GridMap::depthPoseCallback(const sensor_msgs::msg::Image::ConstSharedPtr &img,
                                const nav_msgs::msg::Odometry::ConstSharedPtr &pose)
{
  if (mp_.sensor_type_ != "depth")
    return;

  const double depth_age=(node_->now()-rclcpp::Time(img->header.stamp)).seconds();
  const double pose_age=(node_->now()-rclcpp::Time(pose->header.stamp)).seconds();
  if(depth_age<-.05 || depth_age>input_max_age_ || pose_age<-.05 || pose_age>input_max_age_ ||
     pose->header.frame_id!=mp_.frame_id_ ||
     std::abs((rclcpp::Time(img->header.stamp)-rclcpp::Time(pose->header.stamp)).seconds())>pose_match_tolerance_)return;
  if(require_camera_info_) {
    if(!camera_info_ || camera_info_->width!=img->width || camera_info_->height!=img->height ||
       camera_info_->header.frame_id!=img->header.frame_id ||
       std::abs((rclcpp::Time(camera_info_->header.stamp)-rclcpp::Time(img->header.stamp)).seconds())>0.1 ||
       !std::isfinite(camera_info_->k[0]) || !std::isfinite(camera_info_->k[4]) ||
       !std::isfinite(camera_info_->k[2]) || !std::isfinite(camera_info_->k[5]) ||
       camera_info_->k[0]<=0 || camera_info_->k[4]<=0) return;
    mp_.fx_=camera_info_->k[0]; mp_.fy_=camera_info_->k[4];
    mp_.cx_=camera_info_->k[2]; mp_.cy_=camera_info_->k[5];
  }
  if(img->encoding != "16UC1" && img->encoding != "32FC1") return;
  /* get depth image */
  cv_bridge::CvImagePtr cv_ptr;
  cv_ptr = cv_bridge::toCvCopy(img, img->encoding);

  if (img->encoding == sensor_msgs::image_encodings::TYPE_32FC1)
  {
    (cv_ptr->image).convertTo(cv_ptr->image, CV_16UC1, mp_.k_depth_scaling_factor_);
  }
  cv_ptr->image.copyTo(md_.depth_image_);

  // std::cout << "depth: " << md_.depth_image_.cols << ", " << md_.depth_image_.rows << std::endl;

  /* get pose */
  const geometry_msgs::msg::Pose &sensor_pose = pose->pose.pose;
  Eigen::Quaterniond ray_q(sensor_pose.orientation.w, sensor_pose.orientation.x,
                           sensor_pose.orientation.y, sensor_pose.orientation.z);
  if (!ray_q.coeffs().allFinite() || ray_q.norm() < 1e-6)
    return;
  ray_q.normalize();

  Eigen::Vector3d ray_pos(sensor_pose.position.x, sensor_pose.position.y, sensor_pose.position.z);
  if (!ray_pos.allFinite()) return;
  if (mp_.need_extrinsic_)
  {
    const Eigen::Matrix3d pose_r = ray_q.toRotationMatrix();
    ray_pos += pose_r * mp_.depth_extrinsic_.block<3, 1>(0, 3);
    ray_q = Eigen::Quaterniond(pose_r * mp_.depth_extrinsic_.block<3, 3>(0, 0));
    ray_q.normalize();
  }

  nav_msgs::msg::Odometry extrinsic_pose = *pose;
  extrinsic_pose.pose.pose.position.x = ray_pos.x();
  extrinsic_pose.pose.pose.position.y = ray_pos.y();
  extrinsic_pose.pose.pose.position.z = ray_pos.z();
  extrinsic_pose.pose.pose.orientation.x = ray_q.x();
  extrinsic_pose.pose.pose.orientation.y = ray_q.y();
  extrinsic_pose.pose.pose.orientation.z = ray_q.z();
  extrinsic_pose.pose.pose.orientation.w = ray_q.w();
  extrinsic_pose.child_frame_id =
      pose->child_frame_id.empty() ? "sensor_extrinsic" : pose->child_frame_id + "_extrinsic";
  extrinsic_pose_pub_->publish(extrinsic_pose);

  md_.ray_pos_ = ray_pos;
  md_.ray_q_ = ray_q;
  md_.use_cloud_update_ = false;
  updateSlidingMap(md_.ray_pos_);
  if (isInMap(md_.ray_pos_))
  {
    md_.has_ray_pose_ = true;
    md_.update_num_ += 1;
    md_.occ_need_update_ = true;
  }
  else
  {
    md_.occ_need_update_ = false;
  }
}

void GridMap::sensorPoseCallback(const nav_msgs::msg::Odometry::ConstSharedPtr &pose_msg)
{
  if (mp_.sensor_type_ != "lidar")
    return;

  const geometry_msgs::msg::Pose &sensor_pose = pose_msg->pose.pose;
  Eigen::Quaterniond ray_q(sensor_pose.orientation.w, sensor_pose.orientation.x,
                           sensor_pose.orientation.y, sensor_pose.orientation.z);
  if (!ray_q.coeffs().allFinite() || ray_q.norm() < 1e-6)
    return;
  ray_q.normalize();

  Eigen::Vector3d ray_pos(sensor_pose.position.x, sensor_pose.position.y, sensor_pose.position.z);
  if (mp_.need_extrinsic_)
  {
    const Eigen::Matrix3d pose_r = ray_q.toRotationMatrix();
    ray_pos += pose_r * mp_.lidar_extrinsic_.block<3, 1>(0, 3);
    ray_q = Eigen::Quaterniond(pose_r * mp_.lidar_extrinsic_.block<3, 3>(0, 0));
    ray_q.normalize();
  }
  if (!std::isfinite(ray_pos.x()) || !std::isfinite(ray_pos.y()) || !std::isfinite(ray_pos.z()))
    return;

  md_.ray_pos_ = ray_pos;
  md_.ray_q_ = ray_q;
  md_.has_ray_pose_ = true;
  updateSlidingMap(md_.ray_pos_);
}

void GridMap::slidingMapFrameCallback(const nav_msgs::msg::Odometry::ConstSharedPtr &pose)
{
  const geometry_msgs::msg::Point &pos = pose->pose.pose.position;
  md_.sliding_map_frame_pos_ = Eigen::Vector3d(pos.x, pos.y, pos.z);
}

void GridMap::cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &img)
{
  if (mp_.sensor_type_ != "lidar")
    return;

  if (!md_.has_ray_pose_)
  {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                         "[GridMap] no sensor_pose received for lidar cloud update");
    return;
  }

  pcl::PointCloud<pcl::PointXYZ> latest_cloud;
  pcl::fromROSMsg(*img, latest_cloud);

  md_.has_cloud_ = true;

  if (latest_cloud.points.size() == 0)
    return;

  const Eigen::Matrix3d sensor_r = md_.ray_q_.toRotationMatrix();
  const Eigen::Vector3d ray_pos = md_.ray_pos_;
  if (!std::isfinite(ray_pos.x()) || !std::isfinite(ray_pos.y()) || !std::isfinite(ray_pos.z()))
    return;

  updateSlidingMap(ray_pos);

  md_.proj_points_cnt = 0;

  for (size_t i = 0; i < latest_cloud.points.size(); ++i)
  {
    const pcl::PointXYZ &pt = latest_cloud.points[i];
    if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z))
      continue;

    Eigen::Vector3d pt_world;
    if (mp_.cloud_is_world_)
    {
      pt_world = Eigen::Vector3d(pt.x, pt.y, pt.z);
    }
    else
    {
      const Eigen::Vector3d pt_sensor(pt.x, pt.y, pt.z);
      pt_world = sensor_r * pt_sensor + ray_pos;
    }
    const Eigen::Vector3d devi = pt_world - ray_pos;
    const double ray_length = devi.norm();
    const bool in_local_range =
        fabs(devi(0)) <= mp_.local_update_range_(0) && fabs(devi(1)) <= mp_.local_update_range_(1) &&
        fabs(devi(2)) <= mp_.local_update_range_(2);
    if (!in_local_range && ray_length <= mp_.max_ray_length_)
      continue;

    if (md_.proj_points_cnt >= static_cast<int>(md_.proj_points_.size()))
      md_.proj_points_.push_back(pt_world);
    else
      md_.proj_points_[md_.proj_points_cnt] = pt_world;

    md_.proj_points_cnt++;
  }

  if (md_.proj_points_cnt == 0)
    return;

  md_.use_cloud_update_ = true;
  md_.occ_need_update_ = true;
}

void GridMap::priorCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
  if(msg->header.frame_id!=mp_.frame_id_) return;
  const double age=(node_->now()-rclcpp::Time(msg->header.stamp)).seconds();
  if(age<-.05 || age>.8) return;
  if(msg->point_step==prior_last_point_step_ && msg->data==prior_last_data_) {
    sensor_msgs::msg::PointCloud2 applied;applied.header=msg->header;prior_applied_pub_->publish(applied);return;
  }
  pcl::PointCloud<pcl::PointXYZ> cloud;pcl::fromROSMsg(*msg,cloud);
  decltype(prior_voxels_) voxels;decltype(prior_columns_) columns;decltype(prior_surface_min_z_) surfaces;
  for(const auto& p:cloud) {
    if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z)||p.z<=mp_.ground_height_+mp_.resolution_)continue;
    Eigen::Vector3i id;posToIndex(Eigen::Vector3d(p.x,p.y,p.z),id);
    voxels.insert(id);
    const auto sample=surfaces.find(id);
    if(sample==surfaces.end())surfaces.emplace(id,p.z);else sample->second=std::min(sample->second,double(p.z));
    Eigen::Vector2i xy=id.head<2>();
    const double z=subvoxel_ceiling_?double(p.z)-ceiling_surface_margin_:id.z()*mp_.resolution_;
    const auto found=columns.find(xy);
    if(found==columns.end()) columns.emplace(xy,z);else found->second=std::min(found->second,z);
  }
  prior_voxels_.swap(voxels);prior_columns_.swap(columns);prior_surface_min_z_.swap(surfaces);
  prior_last_data_=msg->data;prior_last_point_step_=msg->point_step;
  // A header-only acknowledgement is sent only after the planner layer is replaced.
  sensor_msgs::msg::PointCloud2 applied;applied.header=msg->header;prior_applied_pub_->publish(applied);
}

double GridMap::priorCeiling(const Eigen::Vector3d& pos,double radius) {
  double ceiling=std::numeric_limits<double>::infinity();
  if(prior_columns_.empty())return ceiling;
  Eigen::Vector3i id;posToIndex(pos,id);int cells=std::ceil(radius/mp_.resolution_);
  for(int x=-cells;x<=cells;++x)for(int y=-cells;y<=cells;++y) {
    if(std::hypot(x,y)*mp_.resolution_>radius)continue;
    const auto found=prior_columns_.find(Eigen::Vector2i(id.x()+x,id.y()+y));
    if(found!=prior_columns_.end())ceiling=std::min(ceiling,found->second);
  }
  return ceiling;
}

void GridMap::publishMap()
{

  if (map_pub_->get_subscription_count() == 0)
    return;

  pcl::PointXYZ pt;
  pcl::PointCloud<pcl::PointXYZ> cloud;

  Eigen::Vector3i min_cut = mp_.map_bound_min_idx_;
  Eigen::Vector3i max_cut = mp_.map_bound_max_idx_;

  for (int x = min_cut(0); x <= max_cut(0); ++x)
    for (int y = min_cut(1); y <= max_cut(1); ++y)
      for (int z = min_cut(2); z <= max_cut(2); ++z)
      {
        if (md_.occupancy_buffer_[toAddress(x, y, z)] <= mp_.min_occupancy_log_)
          continue;

        Eigen::Vector3d pos;
        indexToPos(Eigen::Vector3i(x, y, z), pos);
        if (md_.has_ray_pose_ && pos(2) > md_.ray_pos_(2) + mp_.vis_height_)
          continue;
        pt.x = pos(0);
        pt.y = pos(1);
        pt.z = pos(2);
        cloud.push_back(pt);
      }

  // The prebuilt layer cannot be erased by online free-space ray updates.
  for(const auto& id:prior_voxels_) {
    if(!isInMap(id))continue;
    Eigen::Vector3d pos;indexToPos(id,pos);
    if(md_.occupancy_buffer_[toAddress(id)]>mp_.min_occupancy_log_)continue;
    cloud.push_back(pcl::PointXYZ(pos.x(),pos.y(),pos.z()));
  }
  cloud.width = cloud.points.size();
  cloud.height = 1;
  cloud.is_dense = true;
  cloud.header.frame_id = mp_.frame_id_;
  sensor_msgs::msg::PointCloud2 cloud_msg;

  // Preserve XYZ voxel centers for existing consumers. The extra field carries
  // the SAME lower-bound certificate used by search and final certification.
  sensor_msgs::PointCloud2Modifier modifier(cloud_msg);
  modifier.setPointCloud2Fields(4,"x",1,sensor_msgs::msg::PointField::FLOAT32,
    "y",1,sensor_msgs::msg::PointField::FLOAT32,"z",1,sensor_msgs::msg::PointField::FLOAT32,
    "ceiling_lower_z",1,sensor_msgs::msg::PointField::FLOAT32);
  modifier.resize(cloud.size());
  sensor_msgs::PointCloud2Iterator<float> x(cloud_msg,"x"),y(cloud_msg,"y"),z(cloud_msg,"z"),lower(cloud_msg,"ceiling_lower_z");
  for(const auto& p:cloud) {
    *x=p.x;*y=p.y;*z=p.z;
    Eigen::Vector3i id;posToIndex(Eigen::Vector3d(p.x,p.y,p.z),id);
    *lower=std::nextafter(static_cast<float>(voxelCeilingLower(id)),-std::numeric_limits<float>::infinity());
    ++x;++y;++z;++lower;
  }
  cloud_msg.header.frame_id=mp_.frame_id_;
  cloud_msg.is_dense=true;
  cloud_msg.header.stamp = node_->now();
  map_pub_->publish(cloud_msg);
}

void GridMap::publishMapInflate(bool all_info)
{

  if (map_inf_pub_->get_subscription_count() == 0)
    return;

  pcl::PointXYZ pt;
  pcl::PointCloud<pcl::PointXYZ> cloud;

  Eigen::Vector3i min_cut = mp_.map_bound_min_idx_;
  Eigen::Vector3i max_cut = mp_.map_bound_max_idx_;

  const std::vector<char> &inflate_buffer = md_.occupancy_buffer_inflate_;
  for (int x = min_cut(0); x <= max_cut(0); ++x)
    for (int y = min_cut(1); y <= max_cut(1); ++y)
      for (int z = min_cut(2); z <= max_cut(2); ++z)
      {
        if (inflate_buffer[toAddress(x, y, z)] == 0)
          continue;

        Eigen::Vector3d pos;
        indexToPos(Eigen::Vector3i(x, y, z), pos);
        if (md_.has_ray_pose_ && pos(2) > md_.ray_pos_(2) + mp_.vis_height_)
          continue;

        pt.x = pos(0);
        pt.y = pos(1);
        pt.z = pos(2);
        cloud.push_back(pt);
      }

  cloud.width = cloud.points.size();
  cloud.height = 1;
  cloud.is_dense = true;
  cloud.header.frame_id = mp_.frame_id_;
  sensor_msgs::msg::PointCloud2 cloud_msg;

  pcl::toROSMsg(cloud, cloud_msg);
  cloud_msg.header.stamp = node_->now();
  map_inf_pub_->publish(cloud_msg);

  // ROS_INFO("pub map");
}

void GridMap::publishSlidingMapFrame()
{
  if (mp_.sliding_map_frame_id_.empty())
    return;

  geometry_msgs::msg::TransformStamped transform;
  transform.header.stamp = node_->now();
  transform.header.frame_id = mp_.frame_id_;
  transform.child_frame_id = mp_.sliding_map_frame_id_;
  transform.transform.translation.x = md_.sliding_map_frame_pos_.x();
  transform.transform.translation.y = md_.sliding_map_frame_pos_.y();
  transform.transform.translation.z = md_.sliding_map_frame_pos_.z();
  transform.transform.rotation.w = 1.0;
  tf_broadcaster_->sendTransform(transform);
}

void GridMap::publishSlidingMapBBox()
{
  if (sliding_map_bbox_pub_->get_subscription_count() == 0)
    return;

  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = mp_.frame_id_;
  marker.header.stamp = node_->now();
  marker.ns = "sliding_map";
  marker.id = 0;
  marker.type = visualization_msgs::msg::Marker::LINE_LIST;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.orientation.w = 1.0;
  marker.scale.x = 0.04;
  marker.color.r = 0.0;
  marker.color.g = 0.8;
  marker.color.b = 1.0;
  marker.color.a = 1.0;

  const Eigen::Vector3d& min_pt = mp_.map_min_boundary_;
  const Eigen::Vector3d& max_pt = mp_.map_max_boundary_;
  Eigen::Vector3d corners[8] = {
      {min_pt.x(), min_pt.y(), min_pt.z()},
      {max_pt.x(), min_pt.y(), min_pt.z()},
      {max_pt.x(), max_pt.y(), min_pt.z()},
      {min_pt.x(), max_pt.y(), min_pt.z()},
      {min_pt.x(), min_pt.y(), max_pt.z()},
      {max_pt.x(), min_pt.y(), max_pt.z()},
      {max_pt.x(), max_pt.y(), max_pt.z()},
      {min_pt.x(), max_pt.y(), max_pt.z()},
  };

  auto pushPoint = [&](const Eigen::Vector3d& p) {
    geometry_msgs::msg::Point point;
    point.x = p.x();
    point.y = p.y();
    point.z = p.z();
    marker.points.push_back(point);
  };

  const int edges[12][2] = {
      {0, 1}, {1, 2}, {2, 3}, {3, 0},
      {4, 5}, {5, 6}, {6, 7}, {7, 4},
      {0, 4}, {1, 5}, {2, 6}, {3, 7},
  };

  for (const auto& edge : edges)
  {
    pushPoint(corners[edge[0]]);
    pushPoint(corners[edge[1]]);
  }

  sliding_map_bbox_pub_->publish(marker);
}

void GridMap::publishUnknown()
{
  pcl::PointXYZ pt;
  pcl::PointCloud<pcl::PointXYZ> cloud;

  Eigen::Vector3i min_cut = md_.local_bound_min_;
  Eigen::Vector3i max_cut = md_.local_bound_max_;

  boundIndex(max_cut);
  boundIndex(min_cut);

  for (int x = min_cut(0); x <= max_cut(0); ++x)
    for (int y = min_cut(1); y <= max_cut(1); ++y)
      for (int z = min_cut(2); z <= max_cut(2); ++z)
      {

        if (md_.occupancy_buffer_[toAddress(x, y, z)] < mp_.clamp_min_log_ - 1e-3)
        {
          Eigen::Vector3d pos;
          indexToPos(Eigen::Vector3i(x, y, z), pos);
          if (md_.has_ray_pose_ && pos(2) > md_.ray_pos_(2) + mp_.vis_height_)
            continue;

          pt.x = pos(0);
          pt.y = pos(1);
          pt.z = pos(2);
          cloud.push_back(pt);
        }
      }

  cloud.width = cloud.points.size();
  cloud.height = 1;
  cloud.is_dense = true;
  cloud.header.frame_id = mp_.frame_id_;

  sensor_msgs::msg::PointCloud2 cloud_msg;
  pcl::toROSMsg(cloud, cloud_msg);
  cloud_msg.header.stamp = node_->now();
  unknown_pub_->publish(cloud_msg);
}

bool GridMap::odomValid() { return md_.has_ray_pose_; }

bool GridMap::hasDepthObservation() { return md_.has_first_depth_; }

Eigen::Vector3d GridMap::getOrigin() { return mp_.map_origin_; }

// int GridMap::getVoxelNum() {
//   return mp_.map_voxel_num_[0] * mp_.map_voxel_num_[1] * mp_.map_voxel_num_[2];
// }

void GridMap::getRegion(Eigen::Vector3d &ori, Eigen::Vector3d &size)
{
  ori = mp_.map_origin_, size = mp_.map_size_;
}

// GridMap

void GridMap::publishDepthCloud()
{
  if (depth_cloud_pub_->get_subscription_count() == 0)
    return;

  if (md_.proj_points_cnt == 0)
    return;

  pcl::PointCloud<pcl::PointXYZ> cloud;
  pcl::PointXYZ pt;

  for (int i = 0; i < md_.proj_points_cnt; ++i)
  {
    pt.x = md_.proj_points_[i](0);
    pt.y = md_.proj_points_[i](1);
    pt.z = md_.proj_points_[i](2);
    cloud.push_back(pt);
  }

  cloud.width = cloud.points.size();
  cloud.height = 1;
  cloud.is_dense = true;
  cloud.header.frame_id = mp_.frame_id_;

  sensor_msgs::msg::PointCloud2 cloud_msg;
  pcl::toROSMsg(cloud, cloud_msg);
  cloud_msg.header.stamp = node_->now();
  depth_cloud_pub_->publish(cloud_msg);
}

void GridMap::publishGroundDebug() {
  const double now = node_->now().seconds();
  if (ground_debug_last_ >= 0 && now >= ground_debug_last_ && now-ground_debug_last_ < .2) return;
  if (!ground_debug_pub_->get_subscription_count() && !obstacle_debug_pub_->get_subscription_count()) return;
  ground_debug_last_ = now;
  const int stride = std::max(1, (md_.proj_points_cnt+1999)/2000);
  pcl::PointCloud<pcl::PointXYZ> ground, obstacles;
  for (int i=0; i<md_.proj_points_cnt; i+=stride) {
    const auto& p=md_.proj_points_[i];
    if (!p.allFinite() || (p-md_.ray_pos_).norm()>mp_.max_ray_length_) continue;
    pcl::PointXYZ point; point.x=p.x(); point.y=p.y(); point.z=p.z();
    (ground_result_.ground[i] ? ground : obstacles).push_back(point);
  }
  auto publish=[&](const auto& pub,const auto& cloud) {
    if (!pub->get_subscription_count()) return;
    sensor_msgs::msg::PointCloud2 msg; pcl::toROSMsg(cloud,msg);
    msg.header.frame_id=mp_.frame_id_; msg.header.stamp=node_->now(); pub->publish(msg);
  };
  publish(ground_debug_pub_,ground); publish(obstacle_debug_pub_,obstacles);
}

// External evidence must be observed-free voxels from a mapper, never a filled bounding box.
void GridMap::observedFreeCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
  if(msg->header.frame_id!=mp_.frame_id_ || msg->width*static_cast<uint64_t>(msg->height)>2000000) return;
  const double stamp=rclcpp::Time(msg->header.stamp).seconds(), age=node_->now().seconds()-stamp;
  if(age<-.05 || age>observed_free_timeout_) return;
  pcl::PointCloud<pcl::PointXYZ> cloud; pcl::fromROSMsg(*msg,cloud);
  decltype(observed_free_voxels_) next;
  for(const auto& p:cloud) {
    const Eigen::Vector3d point(p.x,p.y,p.z);
    if(!point.allFinite() || !isInMap(point)) continue;
    Eigen::Vector3i id;posToIndex(point,id);next.insert(id);
  }
  observed_free_voxels_.swap(next);observed_free_stamp_=stamp;
}
bool GridMap::observedFree(const Eigen::Vector3i& id) const {
  if(!observed_free_enabled_ || observed_free_stamp_<0.) return false;
  const double age=node_->now().seconds()-observed_free_stamp_;
  return age>=-.05 && age<=observed_free_timeout_ && observed_free_voxels_.count(id);
}
