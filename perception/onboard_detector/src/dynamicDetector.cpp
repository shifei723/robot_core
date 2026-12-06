#include <sstream>
#include <rclcpp/rclcpp.hpp>
#include <Eigen/Dense>
#include <vector>
#include <string>
#include <memory>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include "onboard_detector/dynamicDetector.h"
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <chrono>
#include "onboard_detector/coreMotion.h"


namespace onboardDetector {


DynamicDetector::DynamicDetector() : Node("dynamic_detector"), ns_("onboard_detector"), hint_("[onboardDetector]")
{
}

DynamicDetector::DynamicDetector(const rclcpp::NodeOptions & options) : Node("dynamic_detector", options), ns_("onboard_detector"), hint_("[onboardDetector]")
{
}

void DynamicDetector::initDetector(){
    RCLCPP_INFO(this->get_logger(), "%s: Init of dynamic_detector", hint_.c_str());
    this->initParam();
    this->registerPub();
    this->registerCallback();
}



void DynamicDetector::initParam()
{
    

    this->declare_parameter<int>(ns_ + ".localization_mode", 0);
    if (!this->get_parameter(ns_ + ".localization_mode", localizationMode_)) {
        localizationMode_ = 0;
        RCLCPP_INFO(this->get_logger(), "%s:localization_mode not provided, using default: 0 (pose)", hint_.c_str());
    } else {
        RCLCPP_INFO(this->get_logger(), "%s: Localization mode: %d", hint_.c_str(), localizationMode_);
    }

    this->declare_parameter<std::string>(ns_ + ".depth_image_topic", "/camera/depth/image_raw");
    this->get_parameter(ns_ + ".depth_image_topic", depthTopicName_);
    RCLCPP_INFO(this->get_logger(), "%s: Depth topic: %s", hint_.c_str(), depthTopicName_.c_str());

    this->declare_parameter<std::string>(ns_ + ".aligned_depth_image_topic", "/camera/aligned_depth_to_color/image_raw");
    this->get_parameter(ns_ + ".aligned_depth_image_topic", alignedDepthTopicName_);
    RCLCPP_INFO(this->get_logger(), "%s: Aligned depth topic: %s", hint_.c_str(), alignedDepthTopicName_.c_str());

    if (localizationMode_ == 0) {
        this->declare_parameter<std::string>(ns_ + ".pose_topic", "/CERLAB/quadcopter/pose");
        this->get_parameter(ns_ + ".pose_topic", poseTopicName_);
        RCLCPP_INFO(this->get_logger(), "%s: Pose topic: %s", hint_.c_str(), poseTopicName_.c_str());
    } else if (localizationMode_ == 1) {
        this->declare_parameter<std::string>(ns_ + ".odom_topic", "/CERLAB/quadcopter/odom");
        this->get_parameter(ns_ + ".odom_topic", odomTopicName_);
        RCLCPP_INFO(this->get_logger(), "%s: Odom topic: %s", hint_.c_str(), odomTopicName_.c_str());
    }

    this->declare_parameter<std::vector<double>>(ns_ + ".depth_intrinsics", std::vector<double>{0.0, 0.0, 0.0, 0.0});
    std::vector<double> depthIntrinsics;
    this->get_parameter(ns_ + ".depth_intrinsics", depthIntrinsics);
    if (depthIntrinsics.size() != 4) {
        RCLCPP_ERROR(this->get_logger(), "%s: Please verify intrinsic parameters of depth sensor", hint_.c_str());
        rclcpp::shutdown();
    } else {
        fx_ = depthIntrinsics[0];
        fy_ = depthIntrinsics[1];
        cx_ = depthIntrinsics[2];
        cy_ = depthIntrinsics[3];
        RCLCPP_INFO(this->get_logger(), "%s: fx, fy, cx, cy: [%f, %f, %f, %f]", hint_.c_str(), fx_, fy_, cx_, cy_);
    }

    this->declare_parameter<double>(ns_ + ".depth_scale_factor", 1000.0);
    this->get_parameter(ns_ + ".depth_scale_factor", depthScale_);
    RCLCPP_INFO(this->get_logger(), "%s: Depth scale factor: %f", hint_.c_str(), depthScale_);

    this->declare_parameter<double>(ns_ + ".depth_min_value", 0.2);
    this->get_parameter(ns_ + ".depth_min_value", depthMinValue_);
    RCLCPP_INFO(this->get_logger(), "%s: Depth min value: %f", hint_.c_str(), depthMinValue_);

    this->declare_parameter<double>(ns_ + ".depth_max_value", 5.0);
    this->get_parameter(ns_ + ".depth_max_value", depthMaxValue_);
    RCLCPP_INFO(this->get_logger(), "%s: Depth max value: %f", hint_.c_str(), depthMaxValue_);

    this->declare_parameter<int>(ns_ + ".depth_filter_margin", 0);
    this->get_parameter(ns_ + ".depth_filter_margin", depthFilterMargin_);
    RCLCPP_INFO(this->get_logger(), "%s: Depth filter margin: %d", hint_.c_str(), depthFilterMargin_);

    this->declare_parameter<int>(ns_ + ".depth_skip_pixel", 1);
    this->get_parameter(ns_ + ".depth_skip_pixel", skipPixel_);
    RCLCPP_INFO(this->get_logger(), "%s: Depth skip pixel: %d", hint_.c_str(), skipPixel_);

    // --- Rozmiary obrazu ---
    this->declare_parameter<int>(ns_ + ".image_cols", 640);
    this->get_parameter(ns_ + ".image_cols", imgCols_);
    RCLCPP_INFO(this->get_logger(), "%s: Depth image columns: %d", hint_.c_str(), imgCols_);

    this->declare_parameter<int>(ns_ + ".image_rows", 480);
    this->get_parameter(ns_ + ".image_rows", imgRows_);
    RCLCPP_INFO(this->get_logger(), "%s: Depth image rows: %d", hint_.c_str(), imgRows_);

    projPoints_.resize(imgCols_ * imgRows_ / (skipPixel_ * skipPixel_));
    pointsDepth_.resize(imgCols_ * imgRows_ / (skipPixel_ * skipPixel_));

    this->declare_parameter<std::vector<double>>(ns_ + ".body_to_camera", std::vector<double>(16, 0.0));
    std::vector<double> body2CamVec;
    this->get_parameter(ns_ + ".body_to_camera", body2CamVec);
    if (body2CamVec.size() != 16) {
        RCLCPP_ERROR(this->get_logger(), "Please verify body_to_camera transform");
    } else {
            body2Cam_.resize(4, 4);
            for (int i = 0; i < 4; ++i) {
                for (int j = 0; j < 4; ++j) {
                    body2Cam_(i, j) = body2CamVec[i * 4 + j];
            }
        }
        RCLCPP_INFO(this->get_logger(), "%s: Transform body_to_camera has been set", hint_.c_str());
    }
    this->declare_parameter<std::vector<double>>(ns_ + ".color_intrinsics", std::vector<double>(4, 0.0));
    std::vector<double> colorIntrinsics;
    this->get_parameter(ns_ + ".color_intrinsics", colorIntrinsics);
    if (colorIntrinsics.size() != 4) {
      RCLCPP_ERROR(this->get_logger(), "%s: Please verify intrinsic parameters of rgb camera", hint_.c_str());
      rclcpp::shutdown();
    } else {
      fxC_ = colorIntrinsics[0];
      fyC_ = colorIntrinsics[1];
      cxC_ = colorIntrinsics[2];
      cyC_ = colorIntrinsics[3];
      RCLCPP_INFO(this->get_logger(), "%s: fxC, fyC, cxC, cyC: [%f, %f, %f, %f]", hint_.c_str(), fxC_, fyC_, cxC_, cyC_);
    }

    this->declare_parameter<std::vector<double>>(ns_ + ".body_to_camera_color", std::vector<double>(16, 0.0));
    std::vector<double> body2CamColorVec;
    this->get_parameter(ns_ + ".body_to_camera_color", body2CamColorVec);
    if (body2CamColorVec.size() != 16) {
      RCLCPP_ERROR(this->get_logger(), "Please verify body_to_camera_color transform");
    } else {
      body2CamColor_.resize(4, 4);
      for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
          body2CamColor_(i, j) = body2CamColorVec[i * 4 + j];
        }
      }
    }

    this->declare_parameter<double>(ns_ + ".raycast_max_length", 5.0);
    this->get_parameter(ns_ + ".raycast_max_length", raycastMaxLength_);
    RCLCPP_INFO(this->get_logger(), "%s: Raycast max length: %f", hint_.c_str(), raycastMaxLength_);

    this->declare_parameter<int>(ns_ + ".voxel_occupied_thresh", 10);
    this->get_parameter(ns_ + ".voxel_occupied_thresh", voxelOccThresh_);
    RCLCPP_INFO(this->get_logger(), "%s: Voxel occupied threshold: %d", hint_.c_str(), voxelOccThresh_);

    this->declare_parameter<double>(ns_ + ".ground_height", 0.1);
    this->get_parameter(ns_ + ".ground_height", groundHeight_);
    RCLCPP_INFO(this->get_logger(), "%s: Ground height: %f", hint_.c_str(), groundHeight_);

    this->declare_parameter<int>(ns_ + ".dbscan_min_points_cluster", 18);
    this->get_parameter(ns_ + ".dbscan_min_points_cluster", dbMinPointsCluster_);
    RCLCPP_INFO(this->get_logger(), "%s: DBSCAN min points per cluster: %d", hint_.c_str(), dbMinPointsCluster_);

    this->declare_parameter<double>(ns_ + ".dbscan_search_range_epsilon", 0.3);
    this->get_parameter(ns_ + ".dbscan_search_range_epsilon", dbEpsilon_);
    RCLCPP_INFO(this->get_logger(), "%s: DBSCAN epsilon: %f", hint_.c_str(), dbEpsilon_);

    this->declare_parameter<double>(ns_ + ".filtering_BBox_IOU_threshold", 0.5);
    this->get_parameter(ns_ + ".filtering_BBox_IOU_threshold", boxIOUThresh_);
    RCLCPP_INFO(this->get_logger(), "%s: BBox IOU threshold: %f", hint_.c_str(), boxIOUThresh_);

    this->declare_parameter<double>(ns_ + ".yolo_overwrite_distance", 3.5);
    this->get_parameter(ns_ + ".yolo_overwrite_distance", yoloOverwriteDistance_);
    RCLCPP_INFO(this->get_logger(), "%s: YOLO overwrite distance: %f", hint_.c_str(), yoloOverwriteDistance_);

    this->declare_parameter<int>(ns_ + ".history_size", 5);
    this->get_parameter(ns_ + ".history_size", histSize_);
    RCLCPP_INFO(this->get_logger(), "%s: History size: %d", hint_.c_str(), histSize_);

    this->declare_parameter<double>(ns_ + ".time_difference", 0.033);
    this->get_parameter(ns_ + ".time_difference", dt_);
    RCLCPP_INFO(this->get_logger(), "%s: Time difference: %f", hint_.c_str(), dt_);

    this->declare_parameter<double>(ns_ + ".similarity_threshold", 0.9);
    this->get_parameter(ns_ + ".similarity_threshold", simThresh_);
    RCLCPP_INFO(this->get_logger(), "%s: Similarity threshold: %f", hint_.c_str(), simThresh_);

    this->declare_parameter<int>(ns_ + ".frame_skip", 5);
    this->get_parameter(ns_ + ".frame_skip", skipFrame_);
    RCLCPP_INFO(this->get_logger(), "%s: Frame skip: %d", hint_.c_str(), skipFrame_);

    this->declare_parameter<double>(ns_ + ".dynamic_velocity_threshold", 0.35);
    this->get_parameter(ns_ + ".dynamic_velocity_threshold", dynaVelThresh_);
    RCLCPP_INFO(this->get_logger(), "%s: Dynamic velocity threshold: %f", hint_.c_str(), dynaVelThresh_);

    this->declare_parameter<double>(ns_ + ".dynamic_voting_threshold", 0.8);
    this->get_parameter(ns_ + ".dynamic_voting_threshold", dynaVoteThresh_);
    RCLCPP_INFO(this->get_logger(), "%s: Dynamic voting threshold: %f", hint_.c_str(), dynaVoteThresh_);

    this->declare_parameter<double>(ns_ + ".maximum_skip_ratio", 0.5);
    this->get_parameter(ns_ + ".maximum_skip_ratio", maxSkipRatio_);
    RCLCPP_INFO(this->get_logger(), "%s: Maximum skip ratio: %f", hint_.c_str(), maxSkipRatio_);

    this->declare_parameter<int>(ns_ + ".fix_size_history_threshold", 10);
    this->get_parameter(ns_ + ".fix_size_history_threshold", fixSizeHistThresh_);
    RCLCPP_INFO(this->get_logger(), "%s: Fix size history threshold: %d", hint_.c_str(), fixSizeHistThresh_);

    this->declare_parameter<double>(ns_ + ".fix_size_dimension_threshold", 0.4);
    this->get_parameter(ns_ + ".fix_size_dimension_threshold", fixSizeDimThresh_);
    RCLCPP_INFO(this->get_logger(), "%s: Fix size dimension threshold: %f", hint_.c_str(), fixSizeDimThresh_);

    this->declare_parameter<double>(ns_ + ".e_p", 0.5);
    this->get_parameter(ns_ + ".e_p", eP_);
    RCLCPP_INFO(this->get_logger(), "%s: Covariance for Kalman Filter (e_p): %f", hint_.c_str(), eP_);

    this->declare_parameter<double>(ns_ + ".e_q_pos", 0.5);
    this->get_parameter(ns_ + ".e_q_pos", eQPos_);
    RCLCPP_INFO(this->get_logger(), "%s: Noise for prediction for position (e_q_pos): %f", hint_.c_str(), eQPos_);

    this->declare_parameter<double>(ns_ + ".e_q_vel", 0.5);
    this->get_parameter(ns_ + ".e_q_vel", eQVel_);
    RCLCPP_INFO(this->get_logger(), "%s: Noise for prediction for velocity (e_q_vel): %f", hint_.c_str(), eQVel_);

    this->declare_parameter<double>(ns_ + ".e_q_acc", 0.5);
    this->get_parameter(ns_ + ".e_q_acc", eQAcc_);
    RCLCPP_INFO(this->get_logger(), "%s: Noise for prediction for acceleration (e_q_acc): %f", hint_.c_str(), eQAcc_);

    this->declare_parameter<double>(ns_ + ".e_r_pos", 0.5);
    this->get_parameter(ns_ + ".e_r_pos", eRPos_);
    RCLCPP_INFO(this->get_logger(), "%s: Noise for measurement for position (e_r_pos): %f", hint_.c_str(), eRPos_);

    eRVel_ = this->declare_parameter<double>(ns_ + ".e_r_vel", 0.3);
    requireUVConfirmation_ = this->declare_parameter<bool>(ns_ + ".require_uv_confirmation", true);
    groundFilterEnabled_ = this->declare_parameter<bool>(ns_ + ".ground_filter_enabled", true);
    groundFilterMode_ = this->declare_parameter<std::string>(ns_ + ".ground_filter_mode", "legacy_height");
    groundMapTopic_ = this->declare_parameter<std::string>(ns_ + ".ground_map_topic", "/cloud_ground");
    groundTfMaxAge_ = this->declare_parameter<double>(ns_ + ".ground_tf_max_age", 3.0);
    const int maxGroundPoints = this->declare_parameter<int>(ns_ + ".ground_map_max_points", 200000);
    if (groundTfMaxAge_ <= 0 || maxGroundPoints < 24 ||
        (groundFilterMode_ != "map_prior" && groundFilterMode_ != "legacy_height"))
        throw std::invalid_argument("Invalid ground filter mode/TF age/map size");
    groundMapMaxPoints_ = size_t(maxGroundPoints);
    GroundSurfaceOptions groundOptions;
    groundOptions.distance = this->declare_parameter<double>(ns_ + ".ground_map_distance", 0.04);
    groundOptions.radius = this->declare_parameter<double>(ns_ + ".ground_fit_radius", 0.9);
    groundOptions.min_points = this->declare_parameter<int>(ns_ + ".ground_min_points", 24);
    groundOptions.max_slope_degrees = this->declare_parameter<double>(ns_ + ".ground_max_slope", 25.0);
    groundOptions.support_distance = this->declare_parameter<double>(ns_ + ".ground_support_distance", 0.18);
    groundSurface_ = std::make_unique<GroundSurface>(groundOptions);
    geometryMotionClassifier_ = this->declare_parameter<bool>(ns_ + ".geometry_motion_classifier", false);
    coreMotionEnabled_ = this->declare_parameter<bool>(ns_ + ".core_motion_enabled", true);
    semanticHoldEnabled_ = this->declare_parameter<bool>(ns_ + ".semantic_hold_enabled", true);
    semanticForegroundEnabled_ = declare_parameter<bool>(ns_ + ".semantic_foreground_enabled", true);
    semanticForegroundMaxAge_ = declare_parameter<double>(ns_ + ".semantic_foreground_max_age", .15);
    semanticForegroundSeedAge_ = declare_parameter<double>(ns_ + ".semantic_foreground_seed_age", .5);
    foregroundConfig_.depth_half = declare_parameter<double>(ns_ + ".semantic_foreground_depth_half", .25);
    foregroundConfig_.epsilon = declare_parameter<double>(ns_ + ".semantic_foreground_epsilon", .20);
    foregroundConfig_.min_cluster = declare_parameter<int>(ns_ + ".semantic_foreground_min_cluster", 12);
    if(!std::isfinite(semanticForegroundMaxAge_) || !std::isfinite(semanticForegroundSeedAge_) || !std::isfinite(foregroundConfig_.depth_half) || !std::isfinite(foregroundConfig_.epsilon) || semanticForegroundMaxAge_<0 || semanticForegroundMaxAge_>.5 || semanticForegroundSeedAge_<0 || semanticForegroundSeedAge_>1. ||
       foregroundConfig_.depth_half<=0 || foregroundConfig_.depth_half>1. || foregroundConfig_.epsilon<=0 || foregroundConfig_.epsilon>.5 || foregroundConfig_.min_cluster<5)
        throw std::invalid_argument("invalid semantic foreground configuration");
    dynamicStateConfig_.semantic_grace = declare_parameter<double>(ns_ + ".semantic_grace_seconds", .5);
    dynamicStateConfig_.stationary_confirm = declare_parameter<double>(ns_ + ".stationary_confirm_seconds", .6);
    dynamicStateConfig_.motion_hold = declare_parameter<double>(ns_ + ".motion_evidence_hold_seconds", .6);
    dynamicStateConfig_.validate();
    showAllTracksOverlay_ = this->declare_parameter<bool>(ns_ + ".show_all_tracks_overlay", false);
    semanticAssist_ = this->declare_parameter<bool>(ns_ + ".semantic_assist", false);
    requireSemanticSupport_ = this->declare_parameter<bool>(ns_ + ".require_semantic_support", false);
    semanticMaxAge_ = this->declare_parameter<double>(ns_ + ".semantic_max_age", 0.35);
    exactDepthOdomSync_ = this->declare_parameter<bool>(ns_ + ".exact_depth_odom_sync", false);
    bufferedDepthOdomSync_ = declare_parameter<bool>(ns_+".buffered_depth_odom_sync",true);
    semanticTimeCache_=declare_parameter<bool>(ns_+".semantic_time_cache",false);
    personAwareAssociation_=declare_parameter<bool>(ns_+".person_aware_association",false);
    recentMotionResume_=declare_parameter<bool>(ns_+".recent_motion_resume",false);
    poseAllowInterpolation_=declare_parameter<bool>(ns_+".pose_allow_interpolation",false);
    poseMatchTolerance_=declare_parameter<double>(ns_+".pose_match_tolerance",.01);
    if(!std::isfinite(poseMatchTolerance_)||poseMatchTolerance_<=0||poseMatchTolerance_>.02)throw std::invalid_argument("Invalid actual-pose match tolerance");
    poseMaxGap_ = declare_parameter<double>(ns_+".pose_interpolation_max_gap",.2);
    syncMaxWait_ = declare_parameter<double>(ns_+".depth_pose_max_wait",.2);
    maxObservationAge_ = declare_parameter<double>(ns_+".max_observation_age",.3);
    trackRetainSeconds_ = declare_parameter<double>(ns_+".track_retention_seconds",.8);
    if(!std::isfinite(poseMaxGap_)||!std::isfinite(syncMaxWait_)||!std::isfinite(maxObservationAge_)||!std::isfinite(trackRetainSeconds_)||
       poseMaxGap_<=0||poseMaxGap_>.3||syncMaxWait_<=0||syncMaxWait_>.3||maxObservationAge_<=0||maxObservationAge_>.5||trackRetainSeconds_<maxObservationAge_||trackRetainSeconds_>1.5)
        throw std::invalid_argument("Invalid bounded depth/pose synchronization configuration");
    poseTimeBuffer_=PoseTimeBuffer(poseMaxGap_);
    const int idCapacity=declare_parameter<int>(ns_+".track_id_capacity",256);
    const double idReuseDelay=declare_parameter<double>(ns_+".track_id_reuse_delay",2.);
    if(idCapacity<8||idCapacity>4096||!std::isfinite(idReuseDelay)||idReuseDelay<1.2||idReuseDelay>10.)throw std::invalid_argument("Invalid track ID pool settings");
    trackIdPool_=TrackIdPool(idCapacity,idReuseDelay);

    eRAcc_ = this->declare_parameter<double>(ns_ + ".e_r_acc", 0.6);
    kfAvgFrames_ = this->declare_parameter<int>(ns_ + ".kalman_filter_averaging_frames", 10);
    forceDynaFrames_ = this->declare_parameter<int>(ns_ + ".frames_force_dynamic", 10);
    forceDynaCheckRange_ = this->declare_parameter<int>(ns_ + ".frames_force_dynamic_check_range", 30);
    dynamicConsistThresh_ = this->declare_parameter<int>(ns_ + ".dynamic_consistency_threshold", 2);
    constrainSize_ = this->declare_parameter<bool>(ns_ + ".constrain_size", false);
    auto sizes = this->declare_parameter<std::vector<double>>(ns_ + ".target_object_size", {0.5, 0.5, 1.7});
    if (sizes.size() % 3 != 0 || skipPixel_ <= 0 || fx_ <= 0 || fy_ <= 0 || dt_ <= 0 ||
        histSize_ <= skipFrame_ || kfAvgFrames_ <= 0 || dynamicConsistThresh_ <= 0) {
        throw std::invalid_argument("Invalid detector calibration/history/filter parameters");
    }
    for (size_t i = 0; i < sizes.size(); i += 3) {
        targetObjectSize_.emplace_back(sizes[i], sizes[i+1], sizes[i+2]);
    }

}

void DynamicDetector::registerPub(){
    semanticForegroundPub_=create_publisher<sensor_msgs::msg::PointCloud2>(ns_+"/semantic_foreground_cloud",2);
    semanticForegroundBoxesPub_=create_publisher<visualization_msgs::msg::MarkerArray>(ns_+"/semantic_foreground_bboxes",2);

    // Create image transport
    std::shared_ptr<image_transport::ImageTransport> it =
    std::make_shared<image_transport::ImageTransport>(this->shared_from_this());
    
    // Image publishers
    this->uvDepthMapPub_ = it->advertise(this->ns_ + "/detected_depth_map", 1);
    this->uDepthMapPub_ = it->advertise(this->ns_ + "/detected_u_depth_map", 1);
    this->uvBirdViewPub_ = it->advertise(this->ns_ + "/bird_view", 1);
    this->detectedAlignedDepthImgPub_ = it->advertise(this->ns_ + "/detected_aligned_depth_map_yolo", 1);

    // MarkerArray publishers
    this->uvBBoxesPub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
        this->ns_ + "/uv_bboxes", 10);
    this->dbBBoxesPub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
        this->ns_ + "/dbscan_bboxes", 10);
    this->yoloBBoxesPub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
        this->ns_ + "/yolo_3d_bboxes", 10);
    this->filteredBBoxesPub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
        this->ns_ + "/filtered_bboxes", 10);
    this->trackedBBoxesPub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
        this->ns_ + "/tracked_bboxes", 10);
    this->dynamicBBoxesPub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
        this->ns_ + "/dynamic_bboxes", 10);
    this->historyTrajPub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
        this->ns_ + "/history_trajectories", 10);
    this->velVisPub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
        this->ns_ + "/velocity_visualization", 10);

    // PointCloud2 publishers
    groundPointsPub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(ns_ + "/ground_points", 2);
    groundStatusPub_ = this->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(ns_ + "/ground_filter/status", 2);
    this->dynamicPointsPub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        this->ns_ + "/dynamic_point_cloud", 10);
    this->filteredPointsPub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        this->ns_ + "/filtered_depth_cloud", 10);
}

void DynamicDetector::registerCallback() {
    if (groundFilterEnabled_ && groundFilterMode_ == "map_prior") {
        groundTfBuffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        // A real dedicated TF executor; zero-timeout queries never block the sensor callbacks.
        groundTfListener_ = std::make_shared<tf2_ros::TransformListener>(*groundTfBuffer_);
        // RTAB-Map's cloud_ground is a latched assembled map, not a live depth mask.
        auto groundQos = rclcpp::QoS(1).reliable().transient_local();
        groundMapSub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(groundMapTopic_, groundQos,
            std::bind(&DynamicDetector::groundMapCB, this, std::placeholders::_1));
    }
    syncEventPub_=create_publisher<diagnostic_msgs::msg::DiagnosticArray>(ns_+"/timing/events",rclcpp::QoS(200));
    timingPub_=create_publisher<diagnostic_msgs::msg::DiagnosticArray>(ns_+"/timing/status",10);
    timingTimer_=create_wall_timer(std::chrono::seconds(1),std::bind(&DynamicDetector::publishTimingStatus,this));
    if(localizationMode_==1 && bufferedDepthOdomSync_ && !exactDepthOdomSync_) {
        bufferedDepthSub_=create_subscription<sensor_msgs::msg::Image>(depthTopicName_,rclcpp::SensorDataQoS().keep_last(8),std::bind(&DynamicDetector::bufferedDepthCB,this,std::placeholders::_1));
        bufferedOdomSub_=create_subscription<nav_msgs::msg::Odometry>(odomTopicName_,rclcpp::SensorDataQoS().keep_last(64),std::bind(&DynamicDetector::bufferedOdomCB,this,std::placeholders::_1));
        syncTimer_=create_wall_timer(std::chrono::milliseconds(10),std::bind(&DynamicDetector::drainDepthBuffer,this));
        RCLCPP_INFO(get_logger(),"Buffered depth/pose sync: interpolation=%s, tolerance=%.3f, wait=%.3f, age=%.3f",poseAllowInterpolation_?"true":"false",poseMatchTolerance_,syncMaxWait_,maxObservationAge_);
    } else {
    auto latestSensorQos = rmw_qos_profile_sensor_data;
    latestSensorQos.depth = 1;
    if (exactDepthOdomSync_) latestSensorQos.reliability = RMW_QOS_POLICY_RELIABILITY_RELIABLE;
    // depth subscriber (message_filters)
    this->depthSub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::Image>>(
        shared_from_this(), this->depthTopicName_, latestSensorQos);

    if (this->localizationMode_ == 0) {
        // pose subscriber
        this->poseSub_ = std::make_shared<message_filters::Subscriber<geometry_msgs::msg::PoseStamped>>(
            shared_from_this(), this->poseTopicName_, rmw_qos_profile_sensor_data);

        // synchronizer
        this->depthPoseSync_ = std::make_shared<message_filters::Synchronizer<depthPoseSync>>(
            depthPoseSync(100), *this->depthSub_, *this->poseSub_);

        this->depthPoseSync_->registerCallback(
            std::bind(&DynamicDetector::depthPoseCB, this, std::placeholders::_1, std::placeholders::_2));
    }
    else if (this->localizationMode_ == 1) {
        // odometry subscriber
        this->odomSub_ = std::make_shared<message_filters::Subscriber<nav_msgs::msg::Odometry>>(
            shared_from_this(), this->odomTopicName_, latestSensorQos);

        // synchronizer
        if (exactDepthOdomSync_) {
            exactDepthOdomSyncHandle_ = std::make_shared<message_filters::Synchronizer<exactDepthOdomSync>>(
                exactDepthOdomSync(5), *depthSub_, *odomSub_);
            exactDepthOdomSyncHandle_->registerCallback(
                std::bind(&DynamicDetector::depthOdomCB, this, std::placeholders::_1, std::placeholders::_2));
        } else {
        this->depthOdomSync_ = std::make_shared<message_filters::Synchronizer<depthOdomSync>>(
            depthOdomSync(100), *this->depthSub_, *this->odomSub_);
        this->depthOdomSync_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(0.01));

        this->depthOdomSync_->registerCallback(
            std::bind(&DynamicDetector::depthOdomCB, this, std::placeholders::_1, std::placeholders::_2));
        }
    }
    else {
        RCLCPP_ERROR(this->get_logger(), "[DynamicDetector]: Invalid localization mode!");
        rclcpp::shutdown();
        return;
    }

    } // explicit exact/legacy synchronizer

    // aligned depth subscription
    this->alignedDepthSub_ = this->create_subscription<sensor_msgs::msg::Image>(
        this->alignedDepthTopicName_, 10,
        std::bind(&DynamicDetector::alignedDepthCB, this, std::placeholders::_1));

    //YOLO detection results subscription
    this->yoloDetectionSub_ = this->create_subscription<vision_msgs::msg::Detection2DArray>(
        semanticAssist_ ? "/detection/semantic_boxes" : "yolo_detector/detected_bounding_boxes",
        rclcpp::QoS(10),
        std::bind(&DynamicDetector::yoloDetectionCB, this, std::placeholders::_1)
    );

    // detection timer
    this->detectionTimer_ = this->create_wall_timer(
        std::chrono::duration<double>(this->dt_),
        std::bind(&DynamicDetector::detectionCB, this)
    );
    
    // Tracking and classification run once, in order, for each new detection.

    // visualization timer
    this->visTimer_ = this->create_wall_timer(
        std::chrono::duration<double>(this->dt_),
        std::bind(&DynamicDetector::visCB, this));
}

void DynamicDetector::resetTracking(const std::string& reason) {
    boxHist_.clear();pcHist_.clear();filters_.clear();missedFrames_.clear();
    positionHist_.clear();orientationHist_.clear();observationTimes_.clear();
    trackedBBoxes_.clear();dynamicBBoxes_.clear();dynamicStates_.clear();
    lastDetectionStampNs_=-1;newDetectFlag_=false;
    ++trackResets_;lastResetReason_=reason;
    RCLCPP_WARN(get_logger(),"Tracking reset: %s",reason.c_str());
}

void DynamicDetector::checkIngressClock() {
    const double clock=now().seconds();
    if(lastIngressClock_>=0 && clock<lastIngressClock_-.05) {
        poseTimeBuffer_.clear();pendingDepth_.clear();lastAdmittedDepth_=-1.;semanticTimeBuffer_.clear();semanticResults_={};
        resetTracking("ros_clock_rewind");depthImage_.release();depthHeader_={};
    }
    lastIngressClock_=clock;
}

void DynamicDetector::publishSyncEvent(const sensor_msgs::msg::Image::ConstSharedPtr image,double receipt,
    const std::string& outcome,const std::string& reason,double delta,bool hasPose) {
    ++syncReasons_[reason];
    diagnostic_msgs::msg::DiagnosticArray msg;msg.header.stamp=now();
    diagnostic_msgs::msg::DiagnosticStatus st;st.name=ns_+"/depth_pose_event";st.hardware_id="depth_pose_alignment";
    st.level=outcome=="matched"?0:1;st.message=reason;
    auto put=[&](const std::string& k,const std::string& v){diagnostic_msgs::msg::KeyValue kv;kv.key=k;kv.value=v;st.values.push_back(kv);};
    const double stamp=rclcpp::Time(image->header.stamp).seconds(),clock=now().seconds();
    put("outcome",outcome);put("depth_stamp",std::to_string(stamp));put("receipt",std::to_string(receipt));
    put("wait_s",std::to_string(clock-receipt));put("source_age_s",std::to_string(clock-stamp));
    put("pose_available",hasPose?"true":"false");put("pose_minus_depth_s",hasPose?std::to_string(delta):"nan");
    msg.status.push_back(st);syncEventPub_->publish(msg);
    if(outcome=="matched") {syncWaitMax_=std::max(syncWaitMax_,clock-receipt);syncWaitSum_+=clock-receipt;syncDeltaMax_=std::max(syncDeltaMax_,std::abs(delta));}
}

void DynamicDetector::bufferedDepthCB(const sensor_msgs::msg::Image::ConstSharedPtr image) {
    checkIngressClock();++depthReceived_;const double clock=now().seconds();
    const double time=rclcpp::Time(image->header.stamp).seconds();
    if(time<=lastAdmittedDepth_+1e-6){publishSyncEvent(image,clock,"dropped","out_of_order_depth");return;}
    if(clock-time>maxObservationAge_ || time>clock+.05) {
        ++syncExpired_;publishSyncEvent(image,clock,"dropped",time>clock+.05?"future_depth_stamp":"depth_stale_on_arrival");return;
    }
    auto it=std::lower_bound(pendingDepth_.begin(),pendingDepth_.end(),time,[](const auto& p,double t){return rclcpp::Time(p.image->header.stamp).seconds()<t;});
    if(it!=pendingDepth_.end() && std::abs(rclcpp::Time(it->image->header.stamp).seconds()-time)<1e-6){publishSyncEvent(image,clock,"dropped","duplicate_depth");return;}
    pendingDepth_.insert(it,{image,clock});
    while(pendingDepth_.size()>12){auto p=pendingDepth_.front();publishSyncEvent(p.image,p.receipt,"dropped","depth_queue_overflow");pendingDepth_.pop_front();++syncOverflow_;}
    drainDepthBuffer();
}

void DynamicDetector::bufferedOdomCB(const nav_msgs::msg::Odometry::ConstSharedPtr odom) {
    checkIngressClock();++poseReceived_;TimedPose pose;
    pose.time=rclcpp::Time(odom->header.stamp).seconds();pose.frame=odom->header.frame_id;pose.child=odom->child_frame_id;
    const auto& p=odom->pose.pose.position;const auto& q=odom->pose.pose.orientation;
    pose.position={p.x,p.y,p.z};pose.orientation=Eigen::Quaterniond(q.w,q.x,q.y,q.z);
    if(pose.time>now().seconds()+.05){++syncInvalidPose_;++syncReasons_["future_pose_stamp"];return;}
    const auto result=poseTimeBuffer_.insert(pose);
    if(result==PoseTimeBuffer::Insert::Invalid || result==PoseTimeBuffer::Insert::OldFrame){++syncInvalidPose_;++syncReasons_[result==PoseTimeBuffer::Insert::Invalid?"invalid_pose":"old_frame_pose"];return;}
    if(result==PoseTimeBuffer::Insert::FrameChanged) {
        resetTracking("odometry_frame_change");
        for(const auto& d:pendingDepth_)publishSyncEvent(d.image,d.receipt,"dropped","pose_frame_changed");
        pendingDepth_.clear();lastAdmittedDepth_=-1.;depthImage_.release();depthHeader_={};
    }
    drainDepthBuffer();
}

void DynamicDetector::drainDepthBuffer() {
    checkIngressClock();const double clock=now().seconds();
    sensor_msgs::msg::Image::ConstSharedPtr selected;TimedPose selectedPose;double selectedGap=0.,selectedReceipt=0.;
    PoseTimeBuffer::Match selectedMatch=PoseTimeBuffer::Match::AwaitFuture;
    for(auto it=pendingDepth_.begin();it!=pendingDepth_.end();) {
        const double time=rclcpp::Time(it->image->header.stamp).seconds();
        TimedPose pose;double gap=0.;const auto match=poseAllowInterpolation_?poseTimeBuffer_.sample(time,pose,gap):poseTimeBuffer_.nearest(time,poseMatchTolerance_,pose,gap);
        const bool found=match==PoseTimeBuffer::Match::Exact || match==PoseTimeBuffer::Match::Nearest || match==PoseTimeBuffer::Match::Interpolated;
        const bool hasPose=poseTimeBuffer_.size()>0;
        std::string missing=!hasPose?"no_pose_received":(match==PoseTimeBuffer::Match::AwaitFuture?"pose_behind_depth":(match==PoseTimeBuffer::Match::BeforeHistory?"depth_before_pose_history":"pose_gap_exceeds_limit"));
        if(time<=lastAdmittedDepth_+1e-6){publishSyncEvent(it->image,it->receipt,"dropped","depth_superseded",gap,hasPose);it=pendingDepth_.erase(it);++syncSuperseded_;continue;}
        if(clock-time>maxObservationAge_ || clock-it->receipt>syncMaxWait_){
            publishSyncEvent(it->image,it->receipt,"dropped",std::string(clock-time>maxObservationAge_?"source_age_expired/":"wait_timeout/")+missing,gap,hasPose);
            it=pendingDepth_.erase(it);++syncExpired_;continue;
        }
        if(found) {
            if(selected){publishSyncEvent(selected,selectedReceipt,"dropped","newer_matched_depth_selected",selectedGap,true);++syncSuperseded_;}
            selected=it->image;selectedPose=pose;selectedGap=gap;selectedReceipt=it->receipt;selectedMatch=match;
            it=pendingDepth_.erase(it);
        } else ++it;
    }
    if(!selected)return;
    auto odom=std::make_shared<nav_msgs::msg::Odometry>();odom->header=selected->header;
    odom->header.stamp=rclcpp::Time(static_cast<int64_t>(selectedPose.time*1e9));
    odom->header.frame_id=selectedPose.frame;odom->child_frame_id=selectedPose.child;
    odom->pose.pose.position.x=selectedPose.position.x();odom->pose.pose.position.y=selectedPose.position.y();odom->pose.pose.position.z=selectedPose.position.z();
    auto& q=odom->pose.pose.orientation;q.x=selectedPose.orientation.x();q.y=selectedPose.orientation.y();q.z=selectedPose.orientation.z();q.w=selectedPose.orientation.w();
    depthOdomCB(selected,odom);lastAdmittedDepth_=rclcpp::Time(selected->header.stamp).seconds();lastPairGap_=selectedGap;
    if(selectedMatch==PoseTimeBuffer::Match::Exact)++syncExact_;else if(selectedMatch==PoseTimeBuffer::Match::Nearest)++syncNearest_;else ++syncInterpolated_;
    publishSyncEvent(selected,selectedReceipt,"matched",selectedMatch==PoseTimeBuffer::Match::Exact?"exact_pose":(selectedMatch==PoseTimeBuffer::Match::Nearest?"nearest_actual_pose":"interpolated_pose"),selectedGap,true);
}

void DynamicDetector::publishTimingStatus() {
    diagnostic_msgs::msg::DiagnosticArray msg;msg.header.stamp=now();
    diagnostic_msgs::msg::DiagnosticStatus status;status.name=ns_+"/timing";status.hardware_id="depth_pose_alignment";
    const double age=lastDetectionStampNs_>=0?now().seconds()-double(lastDetectionStampNs_)*1e-9:-1.;
    status.level=age>=0&&age<=maxObservationAge_?diagnostic_msgs::msg::DiagnosticStatus::OK:diagnostic_msgs::msg::DiagnosticStatus::WARN;
    status.message=bufferedDepthOdomSync_&&!exactDepthOdomSync_&&localizationMode_==1?(poseAllowInterpolation_?"bounded_pose_interpolation":"buffered_nearest_actual_pose"):"explicit_legacy_sync";
    auto put=[&](const std::string& k,const auto& v){diagnostic_msgs::msg::KeyValue kv;kv.key=k;kv.value=std::to_string(v);status.values.push_back(kv);};
    put("depth_received",depthReceived_);put("pose_received",poseReceived_);put("matched_exact",syncExact_);put("matched_interpolated",syncInterpolated_);
    put("matched_nearest",syncNearest_);put("matched_wait_max_s",syncWaitMax_);put("matched_wait_mean_s",syncWaitSum_/std::max(uint64_t(1),syncExact_+syncNearest_+syncInterpolated_));put("matched_delta_max_s",syncDeltaMax_);
    for(const auto& reason:syncReasons_)put("reason/"+reason.first,reason.second);
    put("expired_depth",syncExpired_);put("queue_overflow",syncOverflow_);put("invalid_pose",syncInvalidPose_);put("superseded_depth",syncSuperseded_);
    put("pending_depth",pendingDepth_.size());put("cached_poses",poseTimeBuffer_.size());put("processed_age_s",age);put("last_pair_gap_s",lastPairGap_);put("tracking_resets",trackResets_);
    diagnostic_msgs::msg::KeyValue reason;reason.key="last_reset_reason";reason.value=lastResetReason_;status.values.push_back(reason);
    msg.status.push_back(status);timingPub_->publish(msg);
}

void DynamicDetector::depthPoseCB(
    const sensor_msgs::msg::Image::ConstSharedPtr img,
    const geometry_msgs::msg::PoseStamped::ConstSharedPtr pose)
{
    this->depthHeader_ = img->header;
    if (!pose->header.frame_id.empty()) this->worldFrameId_ = pose->header.frame_id;
    if (int(img->width) != imgCols_ || int(img->height) != imgRows_) {
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "Depth size differs from calibration; frame dropped");
        return;
    }
    // store current depth image
    cv_bridge::CvImagePtr imgPtr = cv_bridge::toCvCopy(img, img->encoding);
    if (img->encoding == sensor_msgs::image_encodings::TYPE_32FC1) {
        imgPtr->image.convertTo(imgPtr->image, CV_16UC1, this->depthScale_);
    }
    imgPtr->image.copyTo(this->depthImage_);

    // store current position and orientation (camera)
    Eigen::Matrix4d camPoseMatrix, camPoseColorMatrix;
    this->getCameraPose(pose, camPoseMatrix, camPoseColorMatrix);

    this->position_(0) = camPoseMatrix(0, 3);
    this->position_(1) = camPoseMatrix(1, 3);
    this->position_(2) = camPoseMatrix(2, 3);
    this->orientation_ = camPoseMatrix.block<3, 3>(0, 0);

    this->positionColor_(0) = camPoseColorMatrix(0, 3);
    this->positionColor_(1) = camPoseColorMatrix(1, 3);
    this->positionColor_(2) = camPoseColorMatrix(2, 3);
    this->orientationColor_ = camPoseColorMatrix.block<3, 3>(0, 0);
}

void DynamicDetector::depthOdomCB(
    const sensor_msgs::msg::Image::ConstSharedPtr img,
    const nav_msgs::msg::Odometry::ConstSharedPtr odom)
{
    const double gap = (double(img->header.stamp.sec)-double(depthHeader_.stamp.sec)) +
        (double(img->header.stamp.nanosec)-double(depthHeader_.stamp.nanosec))*1e-9;
    if (depthHeader_.stamp.sec != 0 && gap <= 0.) return;
    if (depthHeader_.stamp.sec != 0 && gap > trackRetainSeconds_) resetTracking("input_gap_exceeded_retention");
    if (!worldFrameId_.empty() && !odom->header.frame_id.empty() && worldFrameId_!=odom->header.frame_id)
        resetTracking("odometry_frame_change");
    if (!odom->header.frame_id.empty()) this->worldFrameId_ = odom->header.frame_id;
    const auto& p=odom->pose.pose.position;
    const auto& q=odom->pose.pose.orientation;
    const Eigen::Vector3d translation(p.x,p.y,p.z);
    const Eigen::Quaterniond rotation(q.w,q.x,q.y,q.z);
    if (!translation.allFinite() || translation.norm()>1000. || !rotation.coeffs().allFinite() ||
        std::abs(rotation.norm()-1.)>0.05) {
        depthImage_.release(); filteredPoints_.clear(); trackedBBoxes_.clear(); dynamicBBoxes_.clear();
        boxHist_.clear(); pcHist_.clear(); filters_.clear(); missedFrames_.clear();
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "Invalid odometry: depth tracking suspended; no synthetic motion is published");
        return;
    }
    if (!positionHist_.empty() && (translation-positionHist_.front()).norm()>1.) {
        resetTracking("localization_position_jump");
        RCLCPP_WARN(get_logger(), "Localization discontinuity: cleared old object tracks");
    }
    this->depthHeader_ = img->header;
    if (int(img->width) != imgCols_ || int(img->height) != imgRows_) {
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "Depth size differs from calibration; frame dropped");
        return;
    }
    // store current depth image
    cv_bridge::CvImagePtr imgPtr = cv_bridge::toCvCopy(img, img->encoding);
    if (img->encoding == sensor_msgs::image_encodings::TYPE_32FC1) {
        imgPtr->image.convertTo(imgPtr->image, CV_16UC1, this->depthScale_);
    }
    imgPtr->image.copyTo(this->depthImage_);

    // store current position and orientation (camera)
    Eigen::Matrix4d camPoseMatrix, camPoseColorMatrix;
    this->getCameraPose(odom, camPoseMatrix, camPoseColorMatrix);

    this->position_(0) = camPoseMatrix(0, 3);
    this->position_(1) = camPoseMatrix(1, 3);
    this->position_(2) = camPoseMatrix(2, 3);
    this->orientation_ = camPoseMatrix.block<3, 3>(0, 0);

    this->positionColor_(0) = camPoseColorMatrix(0, 3);
    this->positionColor_(1) = camPoseColorMatrix(1, 3);
    this->positionColor_(2) = camPoseColorMatrix(2, 3);
    this->orientationColor_ = camPoseColorMatrix.block<3, 3>(0, 0);
}

void DynamicDetector::alignedDepthCB(const sensor_msgs::msg::Image::ConstSharedPtr img)
{
    if (semanticAssist_ || yoloDetectionResults_.detections.empty()) return;
    cv_bridge::CvImagePtr imgPtr = cv_bridge::toCvCopy(img, img->encoding);
    if (img->encoding == sensor_msgs::image_encodings::TYPE_32FC1) {
        imgPtr->image.convertTo(imgPtr->image, CV_16UC1, this->depthScale_);
    }
    imgPtr->image.copyTo(this->alignedDepthImage_);

    cv::Mat depthNormalized;
    imgPtr->image.copyTo(depthNormalized);
    double min, max;
    cv::minMaxIdx(depthNormalized, &min, &max);
    cv::convertScaleAbs(depthNormalized, depthNormalized, 255.0 / max);
    depthNormalized.convertTo(depthNormalized, CV_8UC1);
    cv::applyColorMap(depthNormalized, depthNormalized, cv::COLORMAP_BONE);
    this->detectedAlignedDepthImg_ = depthNormalized;
}

void DynamicDetector::yoloDetectionCB(const vision_msgs::msg::Detection2DArray::SharedPtr detections) {
    if (semanticAssist_) {
        if(!semanticTimeCache_)semanticResults_=*detections;
        else {
            const double stamp=rclcpp::Time(detections->header.stamp).seconds();
            auto it=std::lower_bound(semanticTimeBuffer_.begin(),semanticTimeBuffer_.end(),stamp,
                [](const auto& a,double t){return rclcpp::Time(a.header.stamp).seconds()<t;});
            if(it!=semanticTimeBuffer_.end()&&std::abs(rclcpp::Time(it->header.stamp).seconds()-stamp)<1e-6)*it=*detections;
            else semanticTimeBuffer_.insert(it,*detections);
            while(semanticTimeBuffer_.size()>60 || (!semanticTimeBuffer_.empty() &&
                rclcpp::Time(semanticTimeBuffer_.back().header.stamp).seconds()-rclcpp::Time(semanticTimeBuffer_.front().header.stamp).seconds()>1.5))semanticTimeBuffer_.pop_front();
        }
    } else this->yoloDetectionResults_ = *detections;
}


void DynamicDetector::detectionCB()
{
    if (depthImage_.empty()) return;
    const double observationAge = (now()-rclcpp::Time(depthHeader_.stamp)).seconds();
    if (observationAge > maxObservationAge_ || observationAge < -0.05) return;
    const int64_t stamp = int64_t(depthHeader_.stamp.sec) * 1000000000LL + depthHeader_.stamp.nanosec;
    if (stamp == lastDetectionStampNs_) return;
    if (lastDetectionStampNs_ > 0) {
        const double elapsed = double(stamp-lastDetectionStampNs_)*1e-9;
        if (elapsed>0 && elapsed<=trackRetainSeconds_) dt_=elapsed;
    }
    lastDetectionStampNs_ = stamp;
    if(semanticAssist_ && semanticTimeCache_) {
        std::vector<double> times;for(const auto& item:semanticTimeBuffer_)times.push_back(rclcpp::Time(item.header.stamp).seconds());
        const int index=nearestSemanticIndex(times,rclcpp::Time(depthHeader_.stamp).seconds(),semanticForegroundMaxAge_,.05);
        if(index>=0){semanticResults_=semanticTimeBuffer_[index];++syncReasons_["semantic_source_time_matched"];}
        else {semanticResults_={};++syncReasons_["semantic_source_time_unavailable"];}
    }
    this->dbscanDetect();
    if (requireUVConfirmation_) this->uvDetect();
    if (!semanticAssist_) this->yoloDetectionTo3D();
    this->filterBBoxes();
    this->newDetectFlag_ = true;
    this->trackingCB();
    this->classificationCB();
}

void DynamicDetector::trackingCB()
{
    if (!newDetectFlag_) return;
    std::set<int> alive;for(const auto& h:boxHist_)if(!h.empty())alive.insert(int(h.front().id));
    trackIdPool_.synchronize(alive,observationTimes_.front());
    std::vector<int> bestMatch;
    this->boxAssociation(bestMatch);
    this->kalmanFilterAndUpdateHist(bestMatch);
    alive.clear();for(const auto& h:boxHist_)if(!h.empty())alive.insert(int(h.front().id));
    trackIdPool_.synchronize(alive,observationTimes_.front());
}

int DynamicDetector::semanticSupport(size_t track) {
    if (observationTimes_.empty() || semanticResults_.header.frame_id.empty()) return -1;
    const double stamp = rclcpp::Time(semanticResults_.header.stamp).seconds();
    const double age = observationTimes_.front()-stamp;
    if (age < -0.05 || age > semanticMaxAge_) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
            "YOLO semantic frame unavailable/stale; retaining geometry-only detection");
        return -1;
    }
    size_t best=0;
    for (size_t k=1;k<observationTimes_.size();++k)
        if (std::abs(observationTimes_[k]-stamp)<std::abs(observationTimes_[best]-stamp)) best=k;
    if (std::abs(observationTimes_[best]-stamp)>0.04 || track>=pcHist_.size() ||
        best>=pcHist_[track].size() || best>=positionHist_.size() || best>=orientationHist_.size()) return -1;
    const auto& points = pcHist_[track][best];
    if (points.size()<8) return -1;
    Eigen::Matrix4d worldDepth=Eigen::Matrix4d::Identity();
    worldDepth.block<3,3>(0,0)=orientationHist_[best];
    worldDepth.block<3,1>(0,3)=positionHist_[best];
    const Eigen::Matrix4d colorWorld=(worldDepth*body2Cam_.inverse()*body2CamColor_).inverse();
    for (const auto& detection : semanticResults_.detections) {
        if (detection.results.empty() || detection.results.front().hypothesis.score<0.45) continue;
        const auto& box=detection.bbox;
        const double left=box.center.position.x-box.size_x/2.;
        const double top=box.center.position.y-box.size_y/2.;
        int visible=0, inside=0;
        for (const auto& point : points) {
            Eigen::Vector4d p=colorWorld*Eigen::Vector4d(point.x(),point.y(),point.z(),1.);
            if (!p.allFinite() || p.z()<0.1) continue;
            const double u=fxC_*p.x()/p.z()+cxC_, v=fyC_*p.y()/p.z()+cyC_;
            ++visible;
            inside += u>=left && u<=left+box.size_x && v>=top && v<=top+box.size_y;
        }
        if (inside>=5 && visible>0 && double(inside)/visible>=0.35) return 1;
    }
    return 0;
}

std::vector<int> DynamicDetector::computeSemanticSupports() {
    std::vector<int> supports(boxHist_.size(), -1);
    if (!semanticAssist_ || observationTimes_.empty() || semanticResults_.header.frame_id.empty()) return supports;
    const double stamp = rclcpp::Time(semanticResults_.header.stamp).seconds();
    const double age = observationTimes_.front() - stamp;
    if (age < -0.35 || age > semanticMaxAge_) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
            "YOLO semantic frame unavailable/stale (age=%.3fs); semantic support skipped", age);
        return supports;
    }
    size_t best = 0;
    for (size_t k = 1; k < observationTimes_.size(); ++k)
        if (std::abs(observationTimes_[k] - stamp) < std::abs(observationTimes_[best] - stamp)) best = k;
    if (std::abs(observationTimes_[best] - stamp) > 0.15 ||
        best >= positionHist_.size() || best >= orientationHist_.size()) return supports;

    for (size_t track = 0; track < boxHist_.size(); ++track) {
        if (track < pcHist_.size() && !pcHist_[track].empty()) {
            const size_t pcIdx = std::min(best, pcHist_[track].size() - 1);
            if (pcHist_[track][pcIdx].size() >= 8) {
                supports[track] = 0;
            }
        }
    }

    Eigen::Matrix4d worldDepth = Eigen::Matrix4d::Identity();
    worldDepth.block<3,3>(0,0) = orientationHist_[best];
    worldDepth.block<3,1>(0,3) = positionHist_[best];
    const Eigen::Matrix4d colorWorld = (worldDepth * body2Cam_.inverse() * body2CamColor_).inverse();

    struct Candidate {
        size_t track;
        int inside;
        double ratio;
        double fgZ;
    };

    for (const auto& detection : semanticResults_.detections) {
        if (detection.results.empty() || detection.results.front().hypothesis.score < 0.45) continue;
        const auto& box = detection.bbox;
        const double insetX = 0.05 * box.size_x;
        const double insetY = 0.05 * box.size_y;
        const double left = box.center.position.x - box.size_x / 2. + insetX;
        const double right = box.center.position.x + box.size_x / 2. - insetX;
        const double top = box.center.position.y - box.size_y / 2. + insetY;
        const double bottom = box.center.position.y + box.size_y / 2. - insetY;
        if (right <= left || bottom <= top) continue;

        std::vector<Candidate> candidates;
        double minFgZ = std::numeric_limits<double>::infinity();

        for (size_t track = 0; track < boxHist_.size(); ++track) {
            if (supports[track] == -1) continue;
            const size_t pcIdx = std::min(best, pcHist_[track].size() - 1);
            const auto& points = pcHist_[track][pcIdx];
            int visible = 0, inside = 0;
            std::vector<double> insideDepths;
            insideDepths.reserve(points.size());
            for (const auto& point : points) {
                Eigen::Vector4d p = colorWorld * Eigen::Vector4d(point.x(), point.y(), point.z(), 1.);
                if (!p.allFinite() || p.z() < 0.1) continue;
                const double u = fxC_ * p.x() / p.z() + cxC_, v = fyC_ * p.y() / p.z() + cyC_;
                ++visible;
                if (u >= left && u <= right && v >= top && v <= bottom) {
                    ++inside;
                    insideDepths.push_back(p.z());
                }
            }
            const double ratio = (visible > 0) ? double(inside) / visible : 0.0;
            if (inside >= 5 && ratio >= 0.35) {
                std::sort(insideDepths.begin(), insideDepths.end());
                const double fgZ = insideDepths[size_t(0.25 * (insideDepths.size() - 1))];
                minFgZ = std::min(minFgZ, fgZ);
                candidates.push_back({track, inside, ratio, fgZ});
            }
        }

        if (candidates.empty()) continue;
        // Depth gating + 1-to-1 assignment: only the foreground cluster within 0.5m
        // of the closest matching object receives semantic support (prevents background bleed-through).
        size_t bestTrack = candidates.front().track;
        int bestInside = -1;
        double bestRatio = -1.0;
        for (const auto& c : candidates) {
            if (c.fgZ > minFgZ + 0.50) continue;
            if (c.inside > bestInside || (c.inside == bestInside && c.ratio > bestRatio)) {
                bestInside = c.inside;
                bestRatio = c.ratio;
                bestTrack = c.track;
            }
        }
        if (bestInside >= 0) {
            supports[bestTrack] = 1;
        }
    }
    return supports;
}

void DynamicDetector::classifyGeometryMotion() {
    dynamicBBoxes_.clear();
    const std::vector<int> semanticSupports = computeSemanticSupports();
    const double stateTime = rclcpp::Time(depthHeader_.stamp).seconds();
    // Retire state only when its stable ID disappears from tracker history.
    for(auto it=dynamicStates_.begin();it!=dynamicStates_.end();) {
        const bool exists=std::any_of(boxHist_.begin(),boxHist_.end(),[&](const auto& h){return !h.empty() && int(h.front().id)==it->first;});
        if(!exists)it=dynamicStates_.erase(it);else ++it;
    }
    // Use observed surface bounds rather than nearest-surface displacement:
    // nearest neighbours on a sideways-moving flat face can remain stationary.
    auto bounds = [](const std::vector<Eigen::Vector3d>& points) {
        Eigen::Vector4d result;
        for (int axis=0; axis<2; ++axis) {
            std::vector<double> values;
            for (const auto& point : points) if (point.allFinite()) values.push_back(point(axis));
            if (values.empty()) { result.setZero(); return result; }
            std::sort(values.begin(), values.end());
            result(2*axis) = values[size_t(0.05*(values.size()-1))];
            result(2*axis+1) = values[size_t(0.95*(values.size()-1))];
        }
        return result;
    };
    for (size_t i=0; i<boxHist_.size(); ++i) {
        auto& history=boxHist_[i];
        if (history.empty()) continue;
        auto& current=history.front();
        current.is_dynamic_candidate=false;
        current.is_dynamic=false;
        const bool wasDynamic=history.size()>1 && history[1].is_dynamic;
        const bool isCoasting=(i<missedFrames_.size() && missedFrames_[i]>0);
        current.is_coast = isCoasting;
        current.sem_support = semanticAssist_ ? semanticSupports[i] : -1;
        current.semantic_grace = false;
        auto& dynamicState=dynamicStates_[int(current.id)];
        bool movingEvidence=false, stationaryEvidence=false, continuingMotion=false;
        bool resumeRecentIdentity=false;
        if (isCoasting) {
            current.is_dynamic = wasDynamic;
            if (i < trackedBBoxes_.size()) {
                trackedBBoxes_[i].is_dynamic = current.is_dynamic;
                trackedBBoxes_[i].is_coast = current.is_coast;
                trackedBBoxes_[i].sem_support = current.sem_support;
            }
            if (current.is_dynamic) dynamicBBoxes_.push_back(current);
            continue;
        }
        const int gap=std::min(8, int(pcHist_[i].size())-1);
        if (gap>=3 && observationTimes_.size()>size_t(gap) && pcHist_[i][0].size()>=8 && pcHist_[i][gap].size()>=8 &&
            std::max({current.x_width,current.y_width,current.z_width})<3.0f) {
            // Fit all bounds in the observation window instead of differencing
            // two voxelised clouds; a single changing voxel must not flip labels.
            Eigen::Vector4d slope=Eigen::Vector4d::Zero();
            double meanTime=0.;
            for (int k=0; k<=gap; ++k) meanTime+=observationTimes_[k]/(gap+1);
            const double span=observationTimes_[0]-observationTimes_[gap];
            if (span<=0) continue;
            double denominator=0.;
            for (int k=0; k<=gap; ++k) {
                const double t=observationTimes_[k]-meanTime;
                slope += t*bounds(pcHist_[i][k]);
                denominator += t*t;
            }
            slope /= denominator;
            Eigen::Vector2d displacement=Eigen::Vector2d::Zero();
            for (int axis=0; axis<2; ++axis) {
                const double low=slope(2*axis)*span;
                const double high=slope(2*axis+1)*span;
                // A stable edge plus a moving edge is usually visibility/shape
                // change. True translation moves both edges in the same direction.
                if (low*high>0) displacement(axis)=std::copysign(std::min(std::abs(low),std::abs(high)), low);
            }
            const Eigen::Vector2d kfVelocity(current.Vx,current.Vy);
            const double speed=displacement.norm()/span;
            const double normProduct=displacement.norm()*kfVelocity.norm();
            const double agreement=normProduct>1e-9 ? displacement.dot(kfVelocity)/normProduct : 0.;
            current.is_dynamic_candidate = displacement.norm()>=0.05 && speed>=dynaVelThresh_ &&
                kfVelocity.allFinite() && kfVelocity.norm()>=dynaVelThresh_ && agreement>0.5;
            // Non-rigid targets may translate even while their outer bounds expand
            // in opposite directions. Fresh semantic support permits an additional
            // core-translation route; it never creates motion on its own.
            if (coreMotionEnabled_ || semanticHoldEnabled_) {
                std::vector<CoreMotionSample> coreSamples;
                for (int k=0; k<=gap && k<int(history.size()); ++k) {
                    if (history[k].is_coast || pcHist_[i][k].size()<8) continue;
                    const auto center = robustClusterCenterXY(pcHist_[i][k], history[k]);
                    coreSamples.push_back({observationTimes_[k], center, true});
                }
                const auto core = fitCoreMotion(coreSamples);
                const bool coreAllowed=coreMotionEnabled_ && semanticAssist_ &&
                    (semanticSupports[i]==1 || (semanticHoldEnabled_ && dynamicState.recentSemantic(stateTime,dynamicStateConfig_)));
                current.is_dynamic_candidate = current.is_dynamic_candidate ||
                    (coreAllowed && core.accepted(kfVelocity, dynaVelThresh_));
                // A turnaround can invalidate a straight-line fit while the core
                // keeps moving. This supports an EXISTING dynamic ID only; it
                // cannot start a new one or substitute for semantic grace limits.
                if(dynamicState.active && coreSamples.size()>=5 && core.span>=.2 && core.span<=2. &&
                   kfVelocity.allFinite() && kfVelocity.norm()>=dynaVelThresh_) {
                    Eigen::Vector2d lo=coreSamples.front().center, hi=lo;
                    for(const auto& sample:coreSamples) {lo=lo.cwiseMin(sample.center);hi=hi.cwiseMax(sample.center);}
                    continuingMotion=(hi-lo).norm()>=.03;
                }
                if(recentMotionResume_ && semanticSupports[i]==1) {
                    std::vector<CoreMotionSample> recent;
                    for(const auto& sample:coreSamples)if(stateTime-sample.time<=.45)recent.push_back(sample);
                    const auto shortMotion=fitCoreMotion(recent);
                    resumeRecentIdentity=canResumeRecentIdentity(dynamicState.last_motion,stateTime,
                        trackRetainSeconds_,true,shortMotion.accepted(kfVelocity,dynaVelThresh_));
                    if(resumeRecentIdentity) {continuingMotion=true;++syncReasons_["same_id_recent_motion_resume"];}
                }
                const double stationarySpeed=0.7*dynaVelThresh_;
                stationaryEvidence=coreSamples.size()>=5 && core.span>=.2 && core.span<=2. &&
                    core.residual<=.04 && core.velocity.norm()<stationarySpeed &&
                    kfVelocity.allFinite() && kfVelocity.norm()<stationarySpeed;
            }
            movingEvidence=current.is_dynamic_candidate || continuingMotion;
            // Semantics NEVER creates motion. Unknown objects remain eligible,
            // but need stronger motion evidence when a fresh semantic frame exists.
            const int support = semanticAssist_ ? semanticSupports[i] : -1;
            if (requireSemanticSupport_ && semanticAssist_) {
                current.is_dynamic_candidate = current.is_dynamic_candidate && (support == 1);
            } else if (support == 0) current.is_dynamic_candidate = current.is_dynamic_candidate &&
                gap>=8 && displacement.norm()>=0.12 && speed>=std::max(0.30, dynaVelThresh_) &&
                kfVelocity.norm()>=std::max(0.30, dynaVelThresh_) && agreement>0.8;
        }
        int recentHits=0;
        for (size_t k=0; k<std::min(size_t(5),history.size()); ++k)
            recentHits += history[k].is_dynamic_candidate;
        bool recentEvidence=false;
        for (size_t k=0; k<std::min(size_t(10),history.size()); ++k)
            recentEvidence = recentEvidence || history[k].is_dynamic_candidate;
        const int curSupport = semanticAssist_ ? semanticSupports[i] : -1;
        const bool stillMovingPerson = wasDynamic && recentEvidence &&
            (!semanticAssist_ || !requireSemanticSupport_ || curSupport == 1);
        // 2/5 confirmation for startup; bridge turnaround zero-velocity dips for up to 10 frames
        // while semantic support remains active.
        current.is_dynamic = recentHits>=2 || stillMovingPerson;
        if(semanticHoldEnabled_) {
            const bool requireSemantic=semanticAssist_ && requireSemanticSupport_;
            current.is_dynamic=dynamicState.update(stateTime,requireSemantic,current.sem_support==1,
                movingEvidence,stationaryEvidence,recentHits>=2 || resumeRecentIdentity,dynamicStateConfig_);
            current.semantic_grace=dynamicState.semantic_grace;
        }
        if (i < trackedBBoxes_.size()) {
            trackedBBoxes_[i].is_dynamic = current.is_dynamic;
            trackedBBoxes_[i].is_coast = current.is_coast;
            trackedBBoxes_[i].sem_support = current.sem_support;
            trackedBBoxes_[i].semantic_grace = current.semantic_grace;
        }
        if (current.is_dynamic) dynamicBBoxes_.push_back(current);
    }
}

void DynamicDetector::classificationCB()
{
    if (geometryMotionClassifier_) { classifyGeometryMotion(); return; }
    // Identification thread
    std::vector<onboardDetector::box3D> dynamicBBoxesTemp;

    // Iterate through all pointcloud/bounding boxes history (note that yolo's pointclouds are dummy pointcloud (empty))
    // NOTE: There are 3 cases which we don't need to perform dynamic obstacle identification.
    for (size_t i = 0; i < this->pcHist_.size(); ++i)
    {
        // ===================================================================================
        // CASE I: yolo recognized as dynamic dynamic obstacle
        if (this->boxHist_[i][0].is_human)
        {
            dynamicBBoxesTemp.push_back(this->boxHist_[i][0]);
            continue;
        }
        // ===================================================================================


        // ===================================================================================
        // CASE II: history length is not enough to run classification
        int curFrameGap;
        if (int(this->pcHist_[i].size()) < this->skipFrame_ + 1)
        {
            curFrameGap = this->pcHist_[i].size() - 1;
        }
        else
        {
            curFrameGap = this->skipFrame_;
        }
        if (curFrameGap <= 0 || positionHist_.size() <= size_t(curFrameGap) ||
            orientationHist_.size() <= size_t(curFrameGap)) continue;
        // ===================================================================================


        // ==================================================================================
        // CASE III: Force Dynamic (if the obstacle is classifed as dynamic for several time steps)
        int dynaFrames = 0;
        if (int(this->boxHist_[i].size()) > this->forceDynaCheckRange_)
        {
            for (int j = 1; j < this->forceDynaCheckRange_ + 1; ++j)
            {
                if (this->boxHist_[i][j].is_dynamic)
                {
                    ++dynaFrames;
                }
            }
        }

        if (dynaFrames >= this->forceDynaFrames_)
        {
            this->boxHist_[i][0].is_dynamic = true;
            dynamicBBoxesTemp.push_back(this->boxHist_[i][0]);
            continue;
        }
        // ===================================================================================

        std::vector<Eigen::Vector3d> currPc = this->pcHist_[i][0];
        std::vector<Eigen::Vector3d> prevPc = this->pcHist_[i][curFrameGap];
        Eigen::Vector3d Vcur(0., 0., 0.); // single point velocity
        Eigen::Vector3d Vbox(0., 0., 0.); // bounding box velocity
        Eigen::Vector3d Vkf(0., 0., 0.);  // velocity estimated from kalman filter
        int numPoints = currPc.size(); // it changes within loop
        int votes = 0;

        Vbox(0) = (this->boxHist_[i][0].x - this->boxHist_[i][curFrameGap].x) / (this->dt_ * curFrameGap);
        Vbox(1) = (this->boxHist_[i][0].y - this->boxHist_[i][curFrameGap].y) / (this->dt_ * curFrameGap);
        Vbox(2) = (this->boxHist_[i][0].z - this->boxHist_[i][curFrameGap].z) / (this->dt_ * curFrameGap);
        Vkf(0) = this->boxHist_[i][0].Vx;
        Vkf(1) = this->boxHist_[i][0].Vy;
        // The final decision requires this speed anyway; avoid quadratic point
        // matching for stationary walls and furniture.
        if (!Vkf.allFinite() || Vkf.norm() < this->dynaVelThresh_) continue;

        // find nearest neighbor
        int numSkip = 0;
        for (size_t j = 0; j < currPc.size(); ++j)
        {
            // don't perform classification for points unseen in previous frame
            if (!this->isInFov(this->positionHist_[curFrameGap], this->orientationHist_[curFrameGap], currPc[j]))
            {
                ++numSkip;
                --numPoints;
                continue;
            }

            double minDist = 2;
            Eigen::Vector3d nearestVect = Eigen::Vector3d::Zero();
            for (size_t k = 0; k < prevPc.size(); k++) // find the nearest point in the previous pointcloud
            {
                double dist = (currPc[j] - prevPc[k]).norm();
                if (abs(dist) < minDist)
                {
                    minDist = dist;
                    nearestVect = currPc[j] - prevPc[k];
                }
            }
            if (minDist >= 2.) {
                ++numSkip;
                --numPoints;
                continue;
            }
            Vcur = nearestVect / (this->dt_ * curFrameGap);
            Vcur(2) = 0;
            const double normProduct = Vcur.norm() * Vbox.norm();
            double velSim = normProduct > 1e-12 ? Vcur.dot(Vbox) / normProduct : 0.;

            if (velSim < 0)
            {
                ++numSkip;
                --numPoints;
            }
            else
            {
                if (Vcur.norm() > this->dynaVelThresh_)
                {
                    ++votes;
                }
            }
        }


        // update dynamic boxes
        double voteRatio = (numPoints > 0) ? double(votes) / double(numPoints) : 0;
        double velNorm = Vkf.norm();

        // voting and velocity threshold
        // 1. point cloud voting ratio.
        // 2. velocity (from kalman filter)
        // 3. enough valid point correspondence
        if (numPoints > 0 && voteRatio >= this->dynaVoteThresh_ && velNorm >= this->dynaVelThresh_ && double(numSkip) / double(numPoints) < this->maxSkipRatio_)
        {
            this->boxHist_[i][0].is_dynamic_candidate = true;
            // dynamic-consistency check
            int dynaConsistCount = 0;
            if (int(this->boxHist_[i].size()) >= this->dynamicConsistThresh_)
            {
                for (int j = 0; j < this->dynamicConsistThresh_; ++j)
                {
                    if (this->boxHist_[i][j].is_dynamic_candidate)
                    {
                        ++dynaConsistCount;
                    }
                }
            }
            if (dynaConsistCount == this->dynamicConsistThresh_)
            {
                // set as dynamic and push into history
                this->boxHist_[i][0].is_dynamic = true;
                dynamicBBoxesTemp.push_back(this->boxHist_[i][0]);
            }
        }
    }

    // filter the dynamic obstacles based on the target sizes
    if (this->constrainSize_)
    {
        std::vector<onboardDetector::box3D  > dynamicBBoxesBeforeConstrain = dynamicBBoxesTemp;
        dynamicBBoxesTemp.clear();

        for (onboardDetector::box3D   ob : dynamicBBoxesBeforeConstrain)
        {
            bool findMatch = false;
            for (Eigen::Vector3d targetSize : this->targetObjectSize_)
            {
                double xdiff = std::abs(ob.x_width - targetSize(0));
                double ydiff = std::abs(ob.y_width - targetSize(1));
                double zdiff = std::abs(ob.z_width - targetSize(2));
                if (xdiff < 0.5 and ydiff < 0.5 and zdiff < 0.5)
                {
                    findMatch = true;
                }
            }

            if (findMatch)
            {
                dynamicBBoxesTemp.push_back(ob);
            }
        }
    }

    this->dynamicBBoxes_ = dynamicBBoxesTemp;
}


void DynamicDetector::visCB(){
    if (depthImage_.empty()) {
        semanticForegroundPoints_.clear();semanticForegroundBoxes_.clear();
        publishPoints(semanticForegroundPoints_,semanticForegroundPub_);
        publish3dBox(semanticForegroundBoxes_,semanticForegroundBoxesPub_,0.,.7,.85);
        return;
    }
    const double observationAge = (now()-rclcpp::Time(depthHeader_.stamp)).seconds();
    if (observationAge > trackRetainSeconds_ || observationAge < -0.05) {
        dynamicBBoxes_.clear(); trackedBBoxes_.clear(); filteredPoints_.clear(); removedGroundPoints_.clear();
        semanticForegroundPoints_.clear();semanticForegroundBoxes_.clear();
        if(!boxHist_.empty())resetTracking("synchronized_observation_expired");
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
            "No fresh synchronized camera pose: dynamic classification suspended");
    }
    publishPoints(semanticForegroundPoints_,semanticForegroundPub_);
    publish3dBox(semanticForegroundBoxes_,semanticForegroundBoxesPub_,0.,.7,.85);
    this->publishUVImages();
    this->publish3dBox(this->uvBBoxes_, this->uvBBoxesPub_, 0, 1, 0);
    std::vector<Eigen::Vector3d> dynamicPoints;
    this->getDynamicPc(dynamicPoints);
    this->publishPoints(dynamicPoints, this->dynamicPointsPub_);
    this->publishPoints(this->filteredPoints_, this->filteredPointsPub_);
    this->publishPoints(removedGroundPoints_, groundPointsPub_);
    this->publish3dBox(this->dbBBoxes_, this->dbBBoxesPub_, 1, 0, 0);
    this->publishYoloImages();
    this->publish3dBox(this->yoloBBoxes_, this->yoloBBoxesPub_, 1, 0, 1);
    this->publish3dBox(this->filteredBBoxes_, this->filteredBBoxesPub_, 0, 1, 1);
    this->publish3dBox(this->trackedBBoxes_, this->trackedBBoxesPub_, 1, 1, 0);
    this->publish3dBox(this->dynamicBBoxes_, this->dynamicBBoxesPub_, 0, 0, 1);
    this->publishHistoryTraj();
    this->publishVelVis();
}

inline void DynamicDetector::getCameraPose(const geometry_msgs::msg::PoseStamped::ConstSharedPtr& pose, Eigen::Matrix4d& camPoseMatrix, Eigen::Matrix4d& camPoseColorMatrix){
    Eigen::Quaterniond quat;
    quat = Eigen::Quaterniond(pose->pose.orientation.w, pose->pose.orientation.x, pose->pose.orientation.y, pose->pose.orientation.z);
    Eigen::Matrix3d rot = quat.toRotationMatrix();

    // convert body pose to camera pose
    Eigen::Matrix4d map2body; map2body.setZero();
    map2body.block<3, 3>(0, 0) = rot;
    map2body(0, 3) = pose->pose.position.x; 
    map2body(1, 3) = pose->pose.position.y;
    map2body(2, 3) = pose->pose.position.z;
    map2body(3, 3) = 1.0;

    camPoseMatrix = map2body * this->body2Cam_;
    camPoseColorMatrix = map2body * this->body2CamColor_;
}

inline void DynamicDetector::getCameraPose(const nav_msgs::msg::Odometry::ConstSharedPtr& odom, Eigen::Matrix4d& camPoseMatrix, Eigen::Matrix4d& camPoseColorMatrix){
    Eigen::Quaterniond quat;
    quat = Eigen::Quaterniond(odom->pose.pose.orientation.w, odom->pose.pose.orientation.x, odom->pose.pose.orientation.y, odom->pose.pose.orientation.z);
    Eigen::Matrix3d rot = quat.toRotationMatrix();

    // convert body pose to camera pose
    Eigen::Matrix4d map2body; map2body.setZero();
    map2body.block<3, 3>(0, 0) = rot;
    map2body(0, 3) = odom->pose.pose.position.x; 
    map2body(1, 3) = odom->pose.pose.position.y;
    map2body(2, 3) = odom->pose.pose.position.z;
    map2body(3, 3) = 1.0;

    camPoseMatrix = map2body * this->body2Cam_;
    camPoseColorMatrix = map2body * this->body2CamColor_;
}


inline bool DynamicDetector::isInFilterRange(const Eigen::Vector3d& pos){
    if ((pos(0) >= this->position_(0) - this->localSensorRange_(0)) and (pos(0) <= this->position_(0) + this->localSensorRange_(0)) and 
        (pos(1) >= this->position_(1) - this->localSensorRange_(1)) and (pos(1) <= this->position_(1) + this->localSensorRange_(1)) and 
        (pos(2) >= this->position_(2) - this->localSensorRange_(2)) and (pos(2) <= this->position_(2) + this->localSensorRange_(2))){
        return true;
    }
    else{
        return false;
    }        
}

inline void DynamicDetector::posToIndex(const Eigen::Vector3d& pos, Eigen::Vector3i& idx, double res){
    idx(0) = floor( (pos(0) - this->position_(0) + localSensorRange_(0)) / res);
    idx(1) = floor( (pos(1) - this->position_(1) + localSensorRange_(1)) / res);
    idx(2) = floor( (pos(2) - this->position_(2) + localSensorRange_(2)) / res);
}

inline int DynamicDetector::indexToAddress(const Eigen::Vector3i& idx, double res){
    return idx(0) * ceil(2*this->localSensorRange_(1)/res) * ceil(2*this->localSensorRange_(2)/res) + idx(1) * ceil(2*this->localSensorRange_(2)/res) + idx(2);
    // return idx(0) * ceil(this->localSensorRange_(0)/res) + idx(1) * ceil(this->localSensorRange_(1)/res) + idx(2);
}

inline int DynamicDetector::posToAddress(const Eigen::Vector3d& pos, double res){
    Eigen::Vector3i idx;
    this->posToIndex(pos, idx, res);
    // ROS_INFO("passed posToIndex, idx: %i", idx);
    // cout << "PASSED posToIndex, idx: " << idx <<endl;
    return this->indexToAddress(idx, res);
}

inline void DynamicDetector::indexToPos(const Eigen::Vector3i& idx, Eigen::Vector3d& pos, double res){
    pos(0) = (idx(0) + 0.5) * res - localSensorRange_(0) + this->position_(0);
    pos(1) = (idx(1) + 0.5) * res - localSensorRange_(1) + this->position_(1);
    pos(2) = (idx(2) + 0.5) * res - localSensorRange_(2) + this->position_(2);
}

inline onboardDetector::Point DynamicDetector::eigenToDBPoint(const Eigen::Vector3d& p){
    onboardDetector::Point pDB;
    pDB.x = p(0);
    pDB.y = p(1);
    pDB.z = p(2);
    pDB.clusterID = -1;
    return pDB;
}

inline Eigen::Vector3d DynamicDetector::dbPointToEigen(const onboardDetector::Point& pDB){
    Eigen::Vector3d p;
    p(0) = pDB.x;
    p(1) = pDB.y;
    p(2) = pDB.z;
    return p;
}

inline void DynamicDetector::eigenToDBPointVec(const std::vector<Eigen::Vector3d>& points, std::vector<onboardDetector::Point>& pointsDB, int size){
    for (int i=0; i<size; ++i){
        Eigen::Vector3d p = points[i];
        onboardDetector::Point pDB = this->eigenToDBPoint(p);
        pointsDB.push_back(pDB);
    }
}


void DynamicDetector::uvDetect(){
    // initialization
    if (this->uvDetector_ == nullptr){
        this->uvDetector_ = std::make_unique<UVdetector>();
        this->uvDetector_->fx = this->fx_;
        this->uvDetector_->fy = this->fy_;
        this->uvDetector_->px = this->cx_;
        this->uvDetector_->py = this->cy_;
        this->uvDetector_->depthScale_ = this->depthScale_; 
        this->uvDetector_->max_dist = this->raycastMaxLength_ * 1000;
    }

    // detect from depth map
    if (!this->depthImage_.empty()){
        this->uvDetector_->depth = this->depthImage_;
        this->uvDetector_->detect();
        this->uvDetector_->extract_3Dbox();

        this->uvDetector_->display_U_map();
        this->uvDetector_->display_bird_view();
        this->uvDetector_->display_depth();

        // transform to the world frame (recalculate the bounding boxes)
        std::vector<onboardDetector::box3D> uvBBoxes;
        this->transformUVBBoxes(uvBBoxes);
        this->uvBBoxes_ = uvBBoxes;
    }
}

void DynamicDetector::dbscanDetect(){
    // 1. get pointcloud
    this->projectDepthImage();

    // 2. update pose history
    this->updatePoseHist();

    // 3. filter points
    this->filterPoints(this->projPoints_, this->filteredPoints_);

    // 4. cluster points and get bounding boxes
    semanticForegroundPoints_.clear(); semanticForegroundBoxes_.clear();
    if(semanticForegroundEnabled_ && semanticAssist_ && !requireUVConfirmation_) clusterSemanticForeground();
    else {
    this->clusterPointsAndBBoxes(this->filteredPoints_, this->dbBBoxes_, this->pcClusters_, this->pcClusterCenters_, this->pcClusterStds_);
    }
}

void DynamicDetector::clusterSemanticForeground() {
    const double time=rclcpp::Time(depthHeader_.stamp).seconds();
    Eigen::Matrix4d worldColor=Eigen::Matrix4d::Identity();
    worldColor.block<3,3>(0,0)=orientationColor_;worldColor.block<3,1>(0,3)=positionColor_;
    const double semanticTime=rclcpp::Time(semanticResults_.header.stamp).seconds();
    const double age=time-semanticTime;
    const bool fresh=!semanticResults_.header.frame_id.empty() && age>=-.05 && age<=semanticForegroundMaxAge_;
    if(fresh && !observationTimes_.empty()) {
        size_t best=0;
        for(size_t k=1;k<observationTimes_.size();++k)
            if(std::abs(observationTimes_[k]-semanticTime)<std::abs(observationTimes_[best]-semanticTime))best=k;
        if(best<positionHist_.size() && best<orientationHist_.size() && std::abs(observationTimes_[best]-semanticTime)<=.15) {
            Eigen::Matrix4d worldDepth=Eigen::Matrix4d::Identity();
            worldDepth.block<3,3>(0,0)=orientationHist_[best];worldDepth.block<3,1>(0,3)=positionHist_[best];
            worldColor=worldDepth*body2Cam_.inverse()*body2CamColor_;
        }
    }
    const Eigen::Matrix4d colorWorld=worldColor.inverse();
    std::vector<SemanticRoi> rois;
    if(fresh)for(const auto& d:semanticResults_.detections) {
        if(d.results.empty() || !std::isfinite(d.results.front().hypothesis.score) || d.results.front().hypothesis.score<.45)continue;
        rois.push_back({d.bbox.center.position.x,d.bbox.center.position.y,d.bbox.size_x,d.bbox.size_y,semanticTime});
    }
    auto overlap=[](const SemanticRoi& a,const SemanticRoi& b) {
        const double w=std::max(0.,std::min(a.cx+a.width/2,b.cx+b.width/2)-std::max(a.cx-a.width/2,b.cx-b.width/2));
        const double h=std::max(0.,std::min(a.cy+a.height/2,b.cy+b.height/2)-std::max(a.cy-a.height/2,b.cy-b.height/2));
        return w*h/std::max(1.,a.width*a.height+b.width*b.height-w*h);
    };
    // A bounded seed only selects CURRENT measured points. Its semantic stamp
    // is never refreshed by predictions; a fully occluded target cannot invent a cloud.
    for(const auto& history:boxHist_) {
        if(history.size()<3)continue;
        const auto& b=history.front();
        const double seedAge=time-b.semantic_seed_stamp;
        if(!b.semantic_candidate || seedAge<-.05 || seedAge>semanticForegroundSeedAge_)continue;
        const double dt=observationTimes_.size()>1?std::max(0.,time-observationTimes_[1]):dt_;
        Eigen::Vector3d center(b.x+b.Vx*dt,b.y+b.Vy*dt,b.z);
        Eigen::Vector2d lo=Eigen::Vector2d::Constant(std::numeric_limits<double>::infinity()),hi=-lo;
        bool valid=true;
        for(int a:{-1,1})for(int c:{-1,1})for(int d:{-1,1}) {
            Eigen::Vector3d p=center+Eigen::Vector3d(a*b.x_width,c*b.y_width,d*b.z_width)*.5;
            const Eigen::Vector4d q=colorWorld*Eigen::Vector4d(p.x(),p.y(),p.z(),1.);
            if(!q.allFinite()||q.z()<=.1){valid=false;continue;}
            const Eigen::Vector2d uv(fxC_*q.x()/q.z()+cxC_,fyC_*q.y()/q.z()+cyC_);
            lo=lo.cwiseMin(uv);hi=hi.cwiseMax(uv);
        }
        const Eigen::Vector4d q=colorWorld*Eigen::Vector4d(center.x(),center.y(),center.z(),1.);
        if(!valid || q.z()<=.1)continue;
        SemanticRoi seed{(lo.x()+hi.x())/2,(lo.y()+hi.y())/2,(hi.x()-lo.x())*1.05,(hi.y()-lo.y())*1.05,b.semantic_seed_stamp,q.z(),true};
        bool covered=false;
        for(auto& roi:rois)if(overlap(seed,roi)>.25) {
            if(!roi.predicted_only)roi.preferred_depth=q.z();covered=true;
        }
        if(!covered)rois.push_back(seed);
    }
    std::vector<bool> claimed;
    const auto groups=extractSemanticForeground(filteredPoints_,colorWorld,fxC_,fyC_,cxC_,cyC_,rois,foregroundConfig_,claimed);
    std::vector<Eigen::Vector3d> residual;residual.reserve(filteredPoints_.size());
    for(size_t i=0;i<filteredPoints_.size();++i)if(!claimed[i])residual.push_back(filteredPoints_[i]);
    clusterPointsAndBBoxes(residual,dbBBoxes_,pcClusters_,pcClusterCenters_,pcClusterStds_);
    for(const auto& group:groups) {
        std::vector<Eigen::Vector3d> points;points.reserve(group.indices.size());
        for(size_t i:group.indices)points.push_back(filteredPoints_[i]);
        Eigen::Vector3d lo=points.front(),hi=lo,center=Eigen::Vector3d::Zero(),stddev=Eigen::Vector3d::Zero();
        for(const auto& p:points){lo=lo.cwiseMin(p);hi=hi.cwiseMax(p);}
        calcPcFeat(points,center,stddev);
        onboardDetector::box3D b;b.x=(lo.x()+hi.x())/2;b.y=(lo.y()+hi.y())/2;b.z=(lo.z()+hi.z())/2;
        b.x_width=std::max(.1,hi.x()-lo.x());b.y_width=std::max(.1,hi.y()-lo.y());b.z_width=hi.z()-lo.z();
        b.semantic_candidate=true;b.semantic_seed_stamp=group.seed_stamp;
        // Suppress only near-duplicate candidate records, not raw observations.
        for(size_t i=dbBBoxes_.size();i-->0;)if(calBoxIOU(b,dbBBoxes_[i])>.5) {
            dbBBoxes_.erase(dbBBoxes_.begin()+i);pcClusters_.erase(pcClusters_.begin()+i);
            pcClusterCenters_.erase(pcClusterCenters_.begin()+i);pcClusterStds_.erase(pcClusterStds_.begin()+i);
        }
        dbBBoxes_.push_back(b);pcClusters_.push_back(points);pcClusterCenters_.push_back(center);pcClusterStds_.push_back(stddev);
        semanticForegroundBoxes_.push_back(b);semanticForegroundPoints_.insert(semanticForegroundPoints_.end(),points.begin(),points.end());
    }
}

void DynamicDetector::yoloDetectionTo3D(){
    std::vector<onboardDetector::box3D> yoloBBoxesTemp;
    for (size_t i = 0; i < this->yoloDetectionResults_.detections.size(); ++i){
        onboardDetector::box3D bbox3D;
        cv::Rect bboxVis;
        this->getYolo3DBBox(this->yoloDetectionResults_.detections[i], bbox3D, bboxVis);
        cv::rectangle(this->detectedAlignedDepthImg_, bboxVis, cv::Scalar(0, 255, 0), 5, 8, 0);
        yoloBBoxesTemp.push_back(bbox3D);
    }
    this->yoloBBoxes_ = yoloBBoxesTemp;    
}

void DynamicDetector::boxAssociation(std::vector<int>& bestMatch){
    int numObjs = this->filteredBBoxes_.size();
    
    if (this->boxHist_.empty()) {
        // New histories/filters/identities are initialized exactly once below.
        bestMatch.assign(numObjs,-1);
    }
    else{
        // start association only if a new detection is available
        if (this->newDetectFlag_){
            this->boxAssociationHelper(bestMatch);
        }
    }

    this->newDetectFlag_ = false; // the most recent detection has been associated
}

void DynamicDetector::boxAssociationHelper(std::vector<int>& bestMatch){
    int numObjs = this->filteredBBoxes_.size();
    std::vector<onboardDetector::box3D> propedBoxes;
    std::vector<Eigen::VectorXd> propedBoxesFeat;
    std::vector<Eigen::VectorXd> currBoxesFeat;
    bestMatch.resize(numObjs);
    std::deque<std::deque<onboardDetector::box3D>> boxHistTemp; 

    // linear propagation: prediction of previous box in current frame
    this->linearProp(propedBoxes);

    // generate feature
    this->genFeat(propedBoxes, numObjs, propedBoxesFeat, currBoxesFeat);

    // calculate association: find best match
    this->findBestMatch(propedBoxesFeat, currBoxesFeat, propedBoxes, bestMatch);

}

void DynamicDetector::genFeat(const std::vector<onboardDetector::box3D>& propedBoxes, int numObjs, std::vector<Eigen::VectorXd>& propedBoxesFeat, std::vector<Eigen::VectorXd>& currBoxesFeat){
    propedBoxesFeat.resize(propedBoxes.size());
    currBoxesFeat.resize(numObjs);
    this->genFeatHelper(propedBoxesFeat, propedBoxes);
    this->genFeatHelper(currBoxesFeat, this->filteredBBoxes_);
}

void DynamicDetector::genFeatHelper(std::vector<Eigen::VectorXd>& features, const std::vector<onboardDetector::box3D>& boxes){
    // Features of predicted tracks must never index current-frame point arrays:
    // the number/order of tracks changes as objects enter and leave the image.
    for (size_t i=0; i<boxes.size(); ++i) {
        features[i].resize(6);
        features[i] << boxes[i].x-position_(0), boxes[i].y-position_(1), boxes[i].z-position_(2),
                       boxes[i].x_width, boxes[i].y_width, boxes[i].z_width;
    }
}

void DynamicDetector::linearProp(std::vector<onboardDetector::box3D>& propedBoxes){
    onboardDetector::box3D propedBox;
    for (size_t i=0 ; i<this->boxHist_.size() ; i++){
        propedBox = this->boxHist_[i][0];
        propedBox.x += propedBox.Vx*this->dt_;
        propedBox.y += propedBox.Vy*this->dt_;
        propedBoxes.push_back(propedBox);
    }
}

void DynamicDetector::findBestMatch(const std::vector<Eigen::VectorXd>& propedBoxesFeat, const std::vector<Eigen::VectorXd>& currBoxesFeat, const std::vector<onboardDetector::box3D>& propedBoxes, std::vector<int>& bestMatch){
    
    struct Candidate { int current, previous; double score; };
    std::vector<Candidate> candidates;
    bestMatch.assign(filteredBBoxes_.size(), -1);
    for (size_t i=0; i<filteredBBoxes_.size(); ++i) {
        auto current = filteredBBoxes_[i];
        const auto center = robustClusterCenterXY(filteredPcClusters_[i], current);
        current.x = center.x(); current.y = center.y();
        for (size_t j=0; j<propedBoxes.size(); ++j) {
            const auto& previous = propedBoxes[j];
            const Eigen::Vector3d delta(current.x-previous.x, current.y-previous.y, current.z-previous.z);
            const double extent = std::max<double>(0.2, std::sqrt(previous.x_width*previous.x_width + previous.y_width*previous.y_width));
            const double gate = std::max(0.50, std::min(1.0, 0.25 + 0.5*extent));
            const auto& old=boxHist_[j].front();
            const bool personPair=personAwareAssociation_ && current.semantic_candidate &&
                (old.semantic_candidate || old.sem_support==1);
            if(personPair) {
                const double age=observationTimes_.front()-old.last_observed_stamp;
                auto score=personAssociationScore(center,Eigen::Vector2d(previous.x,previous.y),
                    Eigen::Vector2d(old.obs_x,old.obs_y),age,trackRetainSeconds_,
                    current.z,current.z_width,old.z,old.z_width);
                if(score)candidates.push_back({int(i),int(j),*score});
                continue;
            }
            if (!delta.allFinite() || delta.norm() > gate) continue;
            const double iou = calBoxIOU(current, previous);
            const double score = (std::isfinite(iou) ? iou : 0.) + 0.25*std::exp(-delta.squaredNorm()/(gate*gate)) +
                (current.semantic_candidate && previous.semantic_candidate ? .10 : 0.);
            candidates.push_back({int(i), int(j), score});
        }
    }
    std::sort(candidates.begin(), candidates.end(), [](const Candidate& a, const Candidate& b) { return a.score > b.score; });
    std::vector<bool> used(propedBoxes.size(), false);
    for (const auto& candidate : candidates) {
        if (bestMatch[candidate.current] < 0 && !used[candidate.previous]) {
            bestMatch[candidate.current] = candidate.previous;
            used[candidate.previous] = true;
            if(candidate.score>=2.) {
                ++syncReasons_[boxHist_[candidate.previous].front().is_coast?"person_same_id_reacquired":"person_anchor_association"];
            }
        }
    }
}


Eigen::Vector2d DynamicDetector::robustClusterCenterXY(
    const std::vector<Eigen::Vector3d>& points,
    const onboardDetector::box3D& fallback) const
{
    return coreCenterXY(points, Eigen::Vector2d(fallback.x, fallback.y));
}

void DynamicDetector::kalmanFilterAndUpdateHist(const std::vector<int>& bestMatch){
    std::vector<std::deque<onboardDetector::box3D>> boxHistTemp; 
    std::vector<std::deque<std::vector<Eigen::Vector3d>>> pcHistTemp;
    std::vector<onboardDetector::kalman_filter> filtersTemp;
    std::vector<int> missedFramesTemp;
    std::vector<bool> prevMatched(this->boxHist_.size(), false);
    std::deque<onboardDetector::box3D> newSingleBoxHist;
    std::deque<std::vector<Eigen::Vector3d>> newSinglePcHist; 
    onboardDetector::kalman_filter newFilter;
    std::vector<onboardDetector::box3D> trackedBBoxesTemp;

    newSingleBoxHist.resize(0);
    newSinglePcHist.resize(0);
    int numObjs = this->filteredBBoxes_.size();

    for (int i=0 ; i<numObjs ; i++){
        TrackIdentity fresh;
        if(bestMatch[i]<0) {
            fresh=trackIdPool_.allocate(observationTimes_.front());
            if(fresh.slot<0){RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),5000,"Track ID pool exhausted; new candidate skipped");continue;}
        }
        onboardDetector::box3D newEstimatedBBox; // from kalman filter

        // inheret history. push history one by one
        if (bestMatch[i]>=0){
            prevMatched[bestMatch[i]] = true;
            boxHistTemp.push_back(this->boxHist_[bestMatch[i]]);
            pcHistTemp.push_back(this->pcHist_[bestMatch[i]]);
            filtersTemp.push_back(this->filters_[bestMatch[i]]);
            missedFramesTemp.push_back(0);

            // kalman filter to get new state estimation using torso median center
            onboardDetector::box3D currDetectedBBox = this->filteredBBoxes_[i];
            onboardDetector::box3D obsBox = currDetectedBBox;
            const Eigen::Vector2d robustXY = this->robustClusterCenterXY(this->filteredPcClusters_[i], currDetectedBBox);
            obsBox.x = robustXY.x();
            obsBox.y = robustXY.y();

            Eigen::MatrixXd Z;
            this->getKalmanObservationAcc(obsBox, bestMatch[i], Z);
            MatrixXd dynamics=MatrixXd::Identity(6,6);
            const auto& previous=boxHist_[bestMatch[i]].front();
            const double filterDt=previous.is_coast && previous.last_observed_stamp>=0 ?
                observationTimes_.front()-previous.last_observed_stamp : dt_;
            dynamics(0,2)=filterDt; dynamics(1,3)=filterDt;
            dynamics(0,4)=0.5*filterDt*filterDt; dynamics(1,5)=0.5*filterDt*filterDt;
            dynamics(2,4)=filterDt; dynamics(3,5)=filterDt;
            filtersTemp.back().setA(dynamics);
            filtersTemp.back().estimate(Z, MatrixXd::Zero(6,1));
            
            int size = 6;
            newEstimatedBBox.id = this->boxHist_[bestMatch[i]][0].id;
            newEstimatedBBox.track_generation = this->boxHist_[bestMatch[i]][0].track_generation;
            newEstimatedBBox.x = filtersTemp.back().output(0);
            newEstimatedBBox.y = filtersTemp.back().output(1);
            newEstimatedBBox.z = currDetectedBBox.z;
            newEstimatedBBox.obs_x = obsBox.x;
            newEstimatedBBox.obs_y = obsBox.y;
            newEstimatedBBox.is_coast = false;
            newEstimatedBBox.Vx = filtersTemp.back().output(2);
            newEstimatedBBox.Vy = filtersTemp.back().output(3);
            newEstimatedBBox.Ax = filtersTemp.back().output(4);
            newEstimatedBBox.Ay = filtersTemp.back().output(5);   
                      

            newEstimatedBBox.x_width = currDetectedBBox.x_width;
            newEstimatedBBox.y_width = currDetectedBBox.y_width;
            newEstimatedBBox.z_width = currDetectedBBox.z_width;
            newEstimatedBBox.is_dynamic = currDetectedBBox.is_dynamic;
            newEstimatedBBox.is_human = currDetectedBBox.is_human;
            newEstimatedBBox.semantic_candidate = currDetectedBBox.semantic_candidate;
            newEstimatedBBox.semantic_seed_stamp = currDetectedBBox.semantic_seed_stamp;
        }
        else{
            boxHistTemp.push_back(newSingleBoxHist);
            pcHistTemp.push_back(newSinglePcHist);
            missedFramesTemp.push_back(0);

            // create new kalman filter for this object
            onboardDetector::box3D currDetectedBBox = this->filteredBBoxes_[i];
            onboardDetector::box3D obsBox = currDetectedBBox;
            const Eigen::Vector2d robustXY = this->robustClusterCenterXY(this->filteredPcClusters_[i], currDetectedBBox);
            obsBox.x = robustXY.x();
            obsBox.y = robustXY.y();
            MatrixXd states, A, B, H, P, Q, R;    
            this->kalmanFilterMatrixAcc(obsBox, states, A, B, H, P, Q, R);
            
            newFilter.setup(states, A, B, H, P, Q, R);
            filtersTemp.push_back(newFilter);
            newEstimatedBBox = obsBox;
            newEstimatedBBox.obs_x = obsBox.x;
            newEstimatedBBox.obs_y = obsBox.y;
            newEstimatedBBox.is_coast = false;
            newEstimatedBBox.id = fresh.slot;
            newEstimatedBBox.track_generation = fresh.generation;
            
        }

        // Metadata belongs to this processed observation, not the visualization timer.
        newEstimatedBBox.state_stamp = observationTimes_.front();
        newEstimatedBBox.last_observed_stamp = newEstimatedBBox.state_stamp;
        const auto& covariance = filtersTemp.back().covariance();
        newEstimatedBBox.covariance_valid = covariance.rows() >= 4;
        if(newEstimatedBBox.covariance_valid)for(int a=0;a<4;++a)for(int c=0;c<4;++c)
            newEstimatedBBox.covariance_xyv[a*4+c] = .5*(covariance(a,c)+covariance(c,a));

        // pop old data if len of hist > size limit
        if (int(boxHistTemp.back().size()) == this->histSize_){
            boxHistTemp.back().pop_back();
            pcHistTemp.back().pop_back();
        }

        // push new data into history
        boxHistTemp.back().push_front(newEstimatedBBox);
        pcHistTemp.back().push_front(this->filteredPcClusters_[i]);

        // update new tracked bounding boxes
        trackedBBoxesTemp.push_back(newEstimatedBBox);
    }

    // Retention is in source seconds, independent of frame rate and missing detections.
    for (size_t j = 0; j < this->boxHist_.size(); ++j) {
        if (prevMatched[j] || this->boxHist_[j].size() < 3) continue;
        const int nextMissed = (j < this->missedFrames_.size() ? this->missedFrames_[j] : 0) + 1;
        const auto& previous=boxHist_[j].front();
        if(!retainTrackAcrossGap(observationTimes_.front(),previous.last_observed_stamp,trackRetainSeconds_))continue;

        auto histCopy = this->boxHist_[j];
        auto pcCopy = this->pcHist_[j];
        auto filterCopy = this->filters_[j];
        onboardDetector::box3D coastBox = histCopy.front();
        coastBox.is_coast = true;
        coastBox.state_stamp = observationTimes_.front();
        coastBox.x += coastBox.Vx * this->dt_;
        coastBox.y += coastBox.Vy * this->dt_;
        coastBox.Vx *= 0.92;
        coastBox.Vy *= 0.92;
        coastBox.Ax *= 0.5;
        coastBox.Ay *= 0.5;

        if (int(histCopy.size()) == this->histSize_) {
            histCopy.pop_back();
            pcCopy.pop_back();
        }
        histCopy.push_front(coastBox);
        pcCopy.push_front(pcCopy.empty() ? std::vector<Eigen::Vector3d>{} : pcCopy.front());

        boxHistTemp.push_back(std::move(histCopy));
        pcHistTemp.push_back(std::move(pcCopy));
        filtersTemp.push_back(std::move(filterCopy));
        missedFramesTemp.push_back(nextMissed);
        trackedBBoxesTemp.push_back(coastBox);
    }

    if (boxHistTemp.size()){
        for (size_t i=0; i<trackedBBoxesTemp.size(); ++i){ 
            if (int(boxHistTemp[i].size()) >= this->fixSizeHistThresh_){
                if ((abs(trackedBBoxesTemp[i].x_width-boxHistTemp[i][1].x_width)/boxHistTemp[i][1].x_width) <= this->fixSizeDimThresh_ &&
                    (abs(trackedBBoxesTemp[i].y_width-boxHistTemp[i][1].y_width)/boxHistTemp[i][1].y_width) <= this->fixSizeDimThresh_&&
                    (abs(trackedBBoxesTemp[i].z_width-boxHistTemp[i][1].z_width)/boxHistTemp[i][1].z_width) <= this->fixSizeDimThresh_){
                    trackedBBoxesTemp[i].x_width = boxHistTemp[i][1].x_width;
                    trackedBBoxesTemp[i].y_width = boxHistTemp[i][1].y_width;
                    trackedBBoxesTemp[i].z_width = boxHistTemp[i][1].z_width;
                    boxHistTemp[i][0].x_width = trackedBBoxesTemp[i].x_width;
                    boxHistTemp[i][0].y_width = trackedBBoxesTemp[i].y_width;
                    boxHistTemp[i][0].z_width = trackedBBoxesTemp[i].z_width;
                }

            }
        }
    }
    
    // update history member variable
    this->boxHist_ = boxHistTemp;
    this->pcHist_ = pcHistTemp;
    this->filters_ = filtersTemp;
    this->missedFrames_ = missedFramesTemp;

    // update tracked bounding boxes
    this->trackedBBoxes_=  trackedBBoxesTemp;

}

void DynamicDetector::kalmanFilterMatrixVel(const onboardDetector::box3D& currDetectedBBox, MatrixXd& states, MatrixXd& A, MatrixXd& B, MatrixXd& H, MatrixXd& P, MatrixXd& Q, MatrixXd& R){
    states.resize(4,1);
    states(0) = currDetectedBBox.x;
    states(1) = currDetectedBBox.y;
    // init vel and acc to zeros
    states(2) = 0.;
    states(3) = 0.;

    MatrixXd ATemp;
    ATemp.resize(4, 4);
    ATemp <<  0, 0, 1, 0,
              0, 0, 0, 1,
              0, 0, 0, 0,
              0 ,0, 0, 0;
    A = MatrixXd::Identity(4,4) + this->dt_*ATemp;
    B = MatrixXd::Zero(4, 4);
    H = MatrixXd::Identity(4, 4);
    P = MatrixXd::Identity(4, 4) * this->eP_;
    Q = MatrixXd::Identity(4, 4);
    Q(0,0) *= this->eQPos_; Q(1,1) *= this->eQPos_; Q(2,2) *= this->eQVel_; Q(3,3) *= this->eQVel_; 
    R = MatrixXd::Identity(4, 4);
    R(0,0) *= this->eRPos_; R(1,1) *= this->eRPos_; R(2,2) *= this->eRVel_; R(3,3) *= this->eRVel_;

}

void DynamicDetector::kalmanFilterMatrixAcc(const onboardDetector::box3D& currDetectedBBox, MatrixXd& states, MatrixXd& A, MatrixXd& B, MatrixXd& H, MatrixXd& P, MatrixXd& Q, MatrixXd& R){
    states.resize(6,1);
    states(0) = currDetectedBBox.x;
    states(1) = currDetectedBBox.y;
    // init vel and acc to zeros
    states(2) = 0.;
    states(3) = 0.;
    states(4) = 0.;
    states(5) = 0.;

    MatrixXd ATemp;
    ATemp.resize(6, 6);

    ATemp <<  1, 0, this->dt_, 0, 0.5*pow(this->dt_, 2), 0,
              0, 1, 0, this->dt_, 0, 0.5*pow(this->dt_, 2),
              0, 0, 1, 0, this->dt_, 0,
              0 ,0, 0, 1, 0, this->dt_,
              0, 0, 0, 0, 1, 0,
              0, 0, 0, 0, 0, 1;
    A = ATemp;
    B = MatrixXd::Zero(6, 6);
    H = MatrixXd::Identity(6, 6);
    P = MatrixXd::Identity(6, 6) * this->eP_;
    Q = MatrixXd::Identity(6, 6);
    Q(0,0) *= this->eQPos_; Q(1,1) *= this->eQPos_; Q(2,2) *= this->eQVel_; Q(3,3) *= this->eQVel_; Q(4,4) *= this->eQAcc_; Q(5,5) *= this->eQAcc_;
    R = MatrixXd::Identity(6, 6);
    R(0,0) *= this->eRPos_; R(1,1) *= this->eRPos_; R(2,2) *= this->eRVel_; R(3,3) *= this->eRVel_; R(4,4) *= this->eRAcc_; R(5,5) *= this->eRAcc_;
}

void DynamicDetector::getKalmanObservationVel(const onboardDetector::box3D& currDetectedBBox, int bestMatchIdx, MatrixXd& Z){
    Z.resize(4,1);
    Z(0) = currDetectedBBox.x; 
    Z(1) = currDetectedBBox.y;

    // use previous k frame for velocity estimation
    int k = this->kfAvgFrames_;
    int historySize = this->boxHist_[bestMatchIdx].size();
    if (historySize < k){
        k = historySize;
    }
    int previousIndex=-1, realCount=0;
    for(int j=0;j<historySize;++j)if(!boxHist_[bestMatchIdx][j].is_coast) {
        previousIndex=j;if(++realCount>=k)break;
    }
    if(previousIndex<0)return;
    onboardDetector::box3D prevMatchBBox = this->boxHist_[bestMatchIdx][previousIndex];

    Z(2) = (currDetectedBBox.x-prevMatchBBox.x)/(this->dt_*k);
    Z(3) = (currDetectedBBox.y-prevMatchBBox.y)/(this->dt_*k);
}

void DynamicDetector::getKalmanObservationAcc(const onboardDetector::box3D& currDetectedBBox, int bestMatchIdx, Eigen::MatrixXd& Z){
    Z.resize(6, 1);
    Z.setZero();

    if (bestMatchIdx < 0 || bestMatchIdx >= static_cast<int>(boxHist_.size())) {
        return;
    }

    int historySize = this->boxHist_[bestMatchIdx].size();
    if (historySize == 0) {
        return;
    }

    int k = this->kfAvgFrames_;
    if (k <= 0) {
        k = 1;
    }
    if (historySize < k) {
        k = historySize;
    }
    if (k <= 0) {
        return;
    }

    onboardDetector::box3D prevMatchBBox = this->boxHist_[bestMatchIdx][k-1];

    Z(0) = currDetectedBBox.x;
    Z(1) = currDetectedBBox.y;
    const double elapsed=prevMatchBBox.last_observed_stamp>=0 ?
        observationTimes_.front()-prevMatchBBox.last_observed_stamp : dt_*k;
    if (elapsed<=0) return;
    Z(2) = (currDetectedBBox.x - prevMatchBBox.x) / elapsed;
    Z(3) = (currDetectedBBox.y - prevMatchBBox.y) / elapsed;
    Z(4) = (Z(2) - prevMatchBBox.Vx) / elapsed;
    Z(5) = (Z(3) - prevMatchBBox.Vy) / elapsed;
}

void DynamicDetector::transformUVBBoxes(std::vector<onboardDetector::box3D>& bboxes){
    bboxes.clear();
    for(size_t i = 0; i < this->uvDetector_->box3Ds.size(); ++i){
        onboardDetector::box3D bbox;
        double x = this->uvDetector_->box3Ds[i].x; 
        double y = this->uvDetector_->box3Ds[i].y;
        double z = this->uvDetector_->box3Ds[i].z;
        double xWidth = this->uvDetector_->box3Ds[i].x_width;
        double yWidth = this->uvDetector_->box3Ds[i].y_width;
        double zWidth = this->uvDetector_->box3Ds[i].z_width;

        Eigen::Vector3d center (x, y, z);
        Eigen::Vector3d size (xWidth, yWidth, zWidth);
        Eigen::Vector3d newCenter, newSize;

        this->transformBBox(center, size, this->position_, this->orientation_, newCenter, newSize);

        // assign values to bounding boxes in the map frame
        bbox.x = newCenter(0);
        bbox.y = newCenter(1);
        bbox.z = newCenter(2);
        bbox.x_width = newSize(0);
        bbox.y_width = newSize(1);
        bbox.z_width = newSize(2);
        bboxes.push_back(bbox);            
    }        
}

void DynamicDetector::filterBBoxes(){
    // Generic depth-only objects need not satisfy the U-depth obstacle template.
    // Retain real DBSCAN clusters; motion classification remains mandatory.
    if (!requireUVConfirmation_) {
        filteredBBoxes_ = dbBBoxes_;
        filteredPcClusters_ = pcClusters_;
        filteredPcClusterCenters_ = pcClusterCenters_;
        filteredPcClusterStds_ = pcClusterStds_;
        return;
    }
    std::vector<onboardDetector::box3D> filteredBBoxesTemp;
    std::vector<std::vector<Eigen::Vector3d>> filteredPcClustersTemp;
    std::vector<Eigen::Vector3d> filteredPcClusterCentersTemp;
    std::vector<Eigen::Vector3d> filteredPcClusterStdsTemp; 
    // find best IOU match for both uv and dbscan. If they are best for each other, then add to filtered bbox and fuse.
    for (size_t i=0 ; i<this->uvBBoxes_.size(); ++i){
        onboardDetector::box3D uvBBox = this->uvBBoxes_[i];
        double bestIOUForUVBBox, bestIOUForDBBBox;
        int bestMatchForUVBBox = this->getBestOverlapBBox(uvBBox, this->dbBBoxes_, bestIOUForUVBBox);
        if (bestMatchForUVBBox == -1) continue; // no match at all
        onboardDetector::box3D matchedDBBBox = this->dbBBoxes_[bestMatchForUVBBox]; 
        std::vector<Eigen::Vector3d> matchedPcCluster = this->pcClusters_[bestMatchForUVBBox];
        Eigen::Vector3d matchedPcClusterCenter = this->pcClusterCenters_[bestMatchForUVBBox];
        Eigen::Vector3d matchedPcClusterStd = this->pcClusterStds_[bestMatchForUVBBox];
        int bestMatchForDBBBox = this->getBestOverlapBBox(matchedDBBBox, this->uvBBoxes_, bestIOUForDBBBox);

        // if best match is each other and both the IOU is greater than the threshold
        if (bestMatchForDBBBox == int(i) and bestIOUForUVBBox > this->boxIOUThresh_ and bestIOUForDBBBox > this->boxIOUThresh_){
            onboardDetector::box3D bbox;
            
            // take concervative strategy
            double xmax = std::max(uvBBox.x+uvBBox.x_width/2, matchedDBBBox.x+matchedDBBBox.x_width/2);
            double xmin = std::min(uvBBox.x-uvBBox.x_width/2, matchedDBBBox.x-matchedDBBBox.x_width/2);
            double ymax = std::max(uvBBox.y+uvBBox.y_width/2, matchedDBBBox.y+matchedDBBBox.y_width/2);
            double ymin = std::min(uvBBox.y-uvBBox.y_width/2, matchedDBBBox.y-matchedDBBBox.y_width/2);
            double zmax = std::max(uvBBox.z+uvBBox.z_width/2, matchedDBBBox.z+matchedDBBBox.z_width/2);
            double zmin = std::min(uvBBox.z-uvBBox.z_width/2, matchedDBBBox.z-matchedDBBBox.z_width/2);
            bbox.x = (xmin+xmax)/2;
            bbox.y = (ymin+ymax)/2;
            bbox.z = (zmin+zmax)/2;
            bbox.x_width = xmax-xmin;
            bbox.y_width = ymax-ymin;
            bbox.z_width = zmax-zmin;
            bbox.Vx = 0;
            bbox.Vy = 0;

            filteredBBoxesTemp.push_back(bbox);
            filteredPcClustersTemp.push_back(matchedPcCluster);      
            filteredPcClusterCentersTemp.push_back(matchedPcClusterCenter);
            filteredPcClusterStdsTemp.push_back(matchedPcClusterStd);
        }
    }

    // yolo bounding box filter
    if (this->yoloBBoxes_.size() != 0){ // if no detected or not using yolo, this will not triggered
        std::vector<onboardDetector::box3D> filteredBBoxesTempCopy = filteredBBoxesTemp;
        std::vector<std::vector<Eigen::Vector3d>> filteredPcClustersTempCopy = filteredPcClustersTemp;
        std::vector<Eigen::Vector3d> filteredPcClusterCentersTempCopy = filteredPcClusterCentersTemp;
        std::vector<Eigen::Vector3d> filteredPcClusterStdsTempCopy = filteredPcClusterStdsTemp;
        std::vector<Eigen::Vector3d> emptyPoints {};
        Eigen::Vector3d emptyPcFeat {0,0,0};
        for (size_t i=0; i<this->yoloBBoxes_.size(); ++i){
            onboardDetector::box3D yoloBBox = this->yoloBBoxes_[i]; yoloBBox.is_dynamic = true; yoloBBox.is_human = true; // dynamic obstacle detected by yolo
            Eigen::Vector3d bboxPos (this->yoloBBoxes_[i].x, this->yoloBBoxes_[i].y, this->yoloBBoxes_[i].z);
            double distanceToCamera = (bboxPos - this->position_).norm();
            if (distanceToCamera >= this->raycastMaxLength_){
                continue; // do not use unreliable YOLO resutls which are distance too far from camera
            }
            double bestIOUForYoloBBox, bestIOUForFilteredBBox;
            int bestMatchForYoloBBox = this->getBestOverlapBBox(yoloBBox, filteredBBoxesTemp, bestIOUForYoloBBox);
            if (bestMatchForYoloBBox == -1){ // no match for yolo bounding boxes with any filtered bbox. 2 reasons: a) distance too far, filtered boxes no detection, b) distance not far but cannot match. Probably Yolo error
                if (distanceToCamera >= this->yoloOverwriteDistance_){ // a) distance too far, filtered boxes no detection. directly add results
                    filteredBBoxesTempCopy.push_back(yoloBBox); // add yolo bbox because filtered bbox is not able to get detection results at far distance
                    filteredPcClustersTempCopy.push_back(emptyPoints); // no pc need for yolo 
                    filteredPcClusterCentersTempCopy.push_back(emptyPcFeat);
                    filteredPcClusterStdsTempCopy.push_back(emptyPcFeat);
                }
                else{ // b) distance not far but cannot match. Probably Yolo error, ignore results
                    continue;
                }
            }
            else{ // find best match for yolo bbox
                onboardDetector::box3D matchedFilteredBBox = filteredBBoxesTemp[bestMatchForYoloBBox];
                int bestMatchForFilteredBBox = this->getBestOverlapBBox(matchedFilteredBBox, this->yoloBBoxes_, bestIOUForFilteredBBox);
                // if best match is each other and both the IOU is greater than the threshold
                if (bestMatchForFilteredBBox == int(i) and bestIOUForYoloBBox > this->boxIOUThresh_ and bestIOUForFilteredBBox > this->boxIOUThresh_){
                    onboardDetector::box3D bbox; bbox.is_dynamic = true; bbox.is_human = true;
                    
                    // take concervative strategy
                    double xmax = std::max(yoloBBox.x+yoloBBox.x_width/2, matchedFilteredBBox.x+matchedFilteredBBox.x_width/2);
                    double xmin = std::min(yoloBBox.x-yoloBBox.x_width/2, matchedFilteredBBox.x-matchedFilteredBBox.x_width/2);
                    double ymax = std::max(yoloBBox.y+yoloBBox.y_width/2, matchedFilteredBBox.y+matchedFilteredBBox.y_width/2);
                    double ymin = std::min(yoloBBox.y-yoloBBox.y_width/2, matchedFilteredBBox.y-matchedFilteredBBox.y_width/2);
                    double zmax = std::max(yoloBBox.z+yoloBBox.z_width/2, matchedFilteredBBox.z+matchedFilteredBBox.z_width/2);
                    double zmin = std::min(yoloBBox.z-yoloBBox.z_width/2, matchedFilteredBBox.z-matchedFilteredBBox.z_width/2);
                    bbox.x = (xmin+xmax)/2;
                    bbox.y = (ymin+ymax)/2;
                    bbox.z = (zmin+zmax)/2;
                    bbox.x_width = xmax-xmin;
                    bbox.y_width = ymax-ymin;
                    bbox.z_width = zmax-zmin;
                    bbox.Vx = 0;
                    bbox.Vy = 0;
                    
                    filteredBBoxesTempCopy[bestMatchForYoloBBox] = bbox; // replace the filtered bbox with the new fused bounding box
                    filteredPcClustersTempCopy[bestMatchForYoloBBox] = emptyPoints;      // since it is yolo based, we dont need pointcloud for classification                     
                    filteredPcClusterCentersTempCopy[bestMatchForYoloBBox] = emptyPcFeat;
                    filteredPcClusterStdsTempCopy[bestMatchForYoloBBox] = emptyPcFeat;
                }
            }
        }
        filteredBBoxesTemp = filteredBBoxesTempCopy;
        filteredPcClustersTemp = filteredPcClustersTempCopy;
        filteredPcClusterCentersTemp = filteredPcClusterCentersTempCopy;
        filteredPcClusterStdsTemp = filteredPcClusterStdsTempCopy;
    }

    this->filteredBBoxes_ = filteredBBoxesTemp;
    this->filteredPcClusters_ = filteredPcClustersTemp;
    this->filteredPcClusterCenters_ = filteredPcClusterCentersTemp;
    this->filteredPcClusterStds_ = filteredPcClusterStdsTemp;
}

void DynamicDetector::projectDepthImage(){
    this->projPointsNum_ = 0;

    int cols = this->depthImage_.cols;
    int rows = this->depthImage_.rows;
    uint16_t* rowPtr;

    Eigen::Vector3d currPointCam, currPointMap;
    double depth;
    const double inv_factor = 1.0 / this->depthScale_;
    const double inv_fx = 1.0 / this->fx_;
    const double inv_fy = 1.0 / this->fy_;

    // iterate through each pixel in the depth image
    for (int v=this->depthFilterMargin_; v<rows-this->depthFilterMargin_; v=v+this->skipPixel_){ // row
        rowPtr = this->depthImage_.ptr<uint16_t>(v) + this->depthFilterMargin_;
        for (int u=this->depthFilterMargin_; u<cols-this->depthFilterMargin_; u=u+this->skipPixel_){ // column
            const uint16_t rawDepth = *rowPtr;
            rowPtr += this->skipPixel_;
            depth = rawDepth * inv_factor;
            
            if (rawDepth == 0) {
                depth = this->raycastMaxLength_ + 0.1;
            } else if (depth < this->depthMinValue_) {
                continue;
            } else if (depth > this->depthMaxValue_) {
                depth = this->raycastMaxLength_ + 0.1;
            }

            // get 3D point in camera frame
            currPointCam(0) = (u - this->cx_) * depth * inv_fx;
            currPointCam(1) = (v - this->cy_) * depth * inv_fy;
            currPointCam(2) = depth;
            currPointMap = this->orientation_ * currPointCam + this->position_; // transform to map coordinate

            this->projPoints_[this->projPointsNum_] = currPointMap;
            this->pointsDepth_[this->projPointsNum_] = depth;
            this->projPointsNum_ = this->projPointsNum_ + 1;
        }
    }
}


void DynamicDetector::groundMapCB(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
    if (msg->header.frame_id.empty()) {
        groundSurface_->clear(); groundMapFrame_.clear();
        groundFilterState_ = "invalid_ground_frame"; return;
    }
    std::vector<Eigen::Vector3d> points;
    const size_t count = size_t(msg->width)*msg->height;
    if (count==0) {
        groundSurface_->clear(); groundMapFrame_=msg->header.frame_id;
        groundMapStamp_=rclcpp::Time(msg->header.stamp);groundFilterState_="waiting_ground_map";return;
    }
    if (msg->point_step==0 || msg->row_step < size_t(msg->width)*msg->point_step ||
        msg->data.size() < size_t(msg->row_step)*msg->height) {
        groundSurface_->clear();groundFilterState_="invalid_ground_cloud";return;
    }
    const size_t stride = std::max(size_t(1), (count+groundMapMaxPoints_-1)/groundMapMaxPoints_);
    points.reserve(std::min(count, groundMapMaxPoints_));
    try {
        sensor_msgs::PointCloud2ConstIterator<float> x(*msg,"x"), y(*msg,"y"), z(*msg,"z");
        size_t index=0;
        for (; x!=x.end(); ++x,++y,++z,++index) {
            if (index%stride) continue;
            Eigen::Vector3d p(*x,*y,*z);
            if (p.allFinite()) points.push_back(p);
        }
    } catch (const std::exception& e) {
        groundSurface_->clear(); groundFilterState_="invalid_ground_cloud";
        RCLCPP_WARN(get_logger(), "Invalid ground map cloud: %s", e.what()); return;
    }
    groundSurface_->update(points);
    groundMapFrame_=msg->header.frame_id;
    groundMapStamp_=rclcpp::Time(msg->header.stamp);
    groundFilterState_=groundSurface_->empty()?"waiting_ground_map":"map_cached";
}

bool DynamicDetector::groundTransform(Eigen::Matrix4d& matrix) {
    matrix.setIdentity();
    if (groundMapFrame_==worldFrameId_) return true;
    if (!groundTfBuffer_ || groundMapFrame_.empty()) {groundFilterState_="waiting_ground_tf";return false;}
    geometry_msgs::msg::TransformStamped t;
    const rclcpp::Time depthTime(depthHeader_.stamp);
    bool latest=false;
    try {
        t=groundTfBuffer_->lookupTransform(groundMapFrame_, worldFrameId_, depthTime, rclcpp::Duration::from_seconds(0.));
    } catch (const tf2::TransformException&) {
        try {
            t=groundTfBuffer_->lookupTransform(groundMapFrame_, worldFrameId_, tf2::TimePointZero);
            latest=true;
        } catch (const tf2::TransformException&) {groundFilterState_="waiting_ground_tf";return false;}
    }
    const rclcpp::Time tfTime(t.header.stamp);
    if (tfTime.nanoseconds()!=0) {
        groundTfAge_=(depthTime-tfTime).seconds();
        if (latest && (groundTfAge_>groundTfMaxAge_ || groundTfAge_<-0.15)) {
            groundFilterState_="stale_ground_tf";return false;
        }
    }
    const auto& q=t.transform.rotation;const auto& v=t.transform.translation;
    Eigen::Quaterniond rotation(q.w,q.x,q.y,q.z);
    Eigen::Vector3d translation(v.x,v.y,v.z);
    if (!rotation.coeffs().allFinite() || !translation.allFinite() || std::abs(rotation.norm()-1.)>.01) {
        groundFilterState_="invalid_ground_tf";return false;
    }
    matrix.block<3,3>(0,0)=rotation.normalized().toRotationMatrix();matrix.block<3,1>(0,3)=translation;
    return true;
}

void DynamicDetector::publishGroundStatus() {
    diagnostic_msgs::msg::DiagnosticArray msg;msg.header.stamp=now();
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name=ns_+"/ground_filter";status.hardware_id="rtabmap_ground_prior";status.message=groundFilterState_;
    status.level=(groundFilterState_=="ready" || groundFilterState_=="legacy_height" || groundFilterState_=="disabled")
        ? diagnostic_msgs::msg::DiagnosticStatus::OK : diagnostic_msgs::msg::DiagnosticStatus::WARN;
    auto put=[&](const std::string& key,const std::string& value) {diagnostic_msgs::msg::KeyValue kv;kv.key=key;kv.value=value;status.values.push_back(kv);};
    put("mode",groundFilterMode_);put("ground_topic",groundMapTopic_);put("ground_frame",groundMapFrame_);
    put("point_frame",worldFrameId_);put("map_points",std::to_string(groundSurface_->pointCount()));
    put("map_cells",std::to_string(groundSurface_->cellCount()));put("cached_local_models",std::to_string(groundSurface_->cacheCount()));
    put("input_voxels",std::to_string(groundInputPoints_));put("supported_voxels",std::to_string(groundSupportedPoints_));
    put("removed_ground_voxels",std::to_string(removedGroundPoints_.size()));put("tf_age_s",std::to_string(groundTfAge_));
    put("filter_ms",std::to_string(groundFilterMs_));
    msg.status.push_back(status);groundStatusPub_->publish(msg);
}

void DynamicDetector::filterPoints(const std::vector<Eigen::Vector3d>& points, std::vector<Eigen::Vector3d>& filteredPoints){
    // currently there is only one filtered (might include more in the future)
    std::vector<Eigen::Vector3d> voxelFilteredPoints;
    this->voxelFilter(points, voxelFilteredPoints);
    removedGroundPoints_.clear();
    groundInputPoints_ = voxelFilteredPoints.size();
    groundSupportedPoints_ = 0;
    groundTfAge_ = 0.;
    const auto started = std::chrono::steady_clock::now();
    Eigen::Matrix4d mapFromWorld = Eigen::Matrix4d::Identity();
    if (!groundFilterEnabled_) {
        groundFilterState_ = "disabled";
        filteredPoints = std::move(voxelFilteredPoints);
    } else if (groundFilterMode_ == "legacy_height") {
        groundFilterState_ = "legacy_height";
        filteredPoints = std::move(voxelFilteredPoints);
    } else if (groundSurface_->empty()) {
        groundFilterState_ = "waiting_ground_map";
        filteredPoints = std::move(voxelFilteredPoints);
    } else if (!groundTransform(mapFromWorld)) {
        // Missing/stale TF never turns an unknown point into ground.
        filteredPoints = std::move(voxelFilteredPoints);
    } else {
        filteredPoints.clear(); filteredPoints.reserve(voxelFilteredPoints.size());
        for (const auto& p : voxelFilteredPoints) {
            Eigen::Vector3d mapPoint = mapFromWorld.block<3,3>(0,0)*p + mapFromWorld.block<3,1>(0,3);
            bool supported = false;
            const bool ground = groundSurface_->isGround(mapPoint, &supported);
            if (supported) ++groundSupportedPoints_;
            if (ground) removedGroundPoints_.push_back(p);
            else filteredPoints.push_back(p);
        }
        groundFilterState_ = groundSupportedPoints_ ? "ready" : "no_local_ground_support";
    }
    groundFilterMs_ = std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count();
    publishGroundStatus();
}


void DynamicDetector::clusterPointsAndBBoxes(const std::vector<Eigen::Vector3d>& points, std::vector<onboardDetector::box3D>& bboxes, std::vector<std::vector<Eigen::Vector3d>>& pcClusters, std::vector<Eigen::Vector3d>& pcClusterCenters, std::vector<Eigen::Vector3d>& pcClusterStds){
    std::vector<onboardDetector::Point> pointsDB;
    this->eigenToDBPointVec(points, pointsDB, points.size());

    this->dbCluster_.reset(new DBSCAN (this->dbMinPointsCluster_, this->dbEpsilon_, pointsDB));

    // DBSCAN clustering
    this->dbCluster_->run();

    // get the cluster data with bounding boxes
    // iterate through all the clustered points and find number of clusters
    int clusterNum = 0;
    for (size_t i=0; i<this->dbCluster_->m_points.size(); ++i){
        onboardDetector::Point pDB = this->dbCluster_->m_points[i];
        if (pDB.clusterID > clusterNum){
            clusterNum = pDB.clusterID;
        }
    }

    pcClusters.clear();
    pcClusterCenters.clear();
    pcClusterStds.clear();
    pcClusters.resize(clusterNum);
    for (size_t i=0; i<this->dbCluster_->m_points.size(); ++i){
        onboardDetector::Point pDB = this->dbCluster_->m_points[i];
        if (pDB.clusterID > 0){
            Eigen::Vector3d p = this->dbPointToEigen(pDB);
            pcClusters[pDB.clusterID-1].push_back(p);
        }            
    }

    for (size_t i=0 ; i<pcClusters.size() ; ++i){
        Eigen::Vector3d pcClusterCenter(0.,0.,0.);
        Eigen::Vector3d pcClusterStd(0.,0.,0.);
        this->calcPcFeat(pcClusters[i], pcClusterCenter, pcClusterStd);
        pcClusterCenters.push_back(pcClusterCenter);
        pcClusterStds.push_back(pcClusterStd);
    }

    // calculate the bounding boxes based on the clusters
    bboxes.clear();
    // bboxes.resize(clusterNum);
    for (size_t i=0; i<pcClusters.size(); ++i){
        onboardDetector::box3D box;

        double xmin = pcClusters[i][0](0);
        double ymin = pcClusters[i][0](1);
        double zmin = pcClusters[i][0](2);
        double xmax = pcClusters[i][0](0);
        double ymax = pcClusters[i][0](1);
        double zmax = pcClusters[i][0](2);
        for (size_t j=0; j<pcClusters[i].size(); ++j){
            xmin = (pcClusters[i][j](0)<xmin)?pcClusters[i][j](0):xmin;
            ymin = (pcClusters[i][j](1)<ymin)?pcClusters[i][j](1):ymin;
            zmin = (pcClusters[i][j](2)<zmin)?pcClusters[i][j](2):zmin;
            xmax = (pcClusters[i][j](0)>xmax)?pcClusters[i][j](0):xmax;
            ymax = (pcClusters[i][j](1)>ymax)?pcClusters[i][j](1):ymax;
            zmax = (pcClusters[i][j](2)>zmax)?pcClusters[i][j](2):zmax;
        }
        box.id = i;

        box.x = (xmax + xmin)/2.0;
        box.y = (ymax + ymin)/2.0;
        box.z = (zmax + zmin)/2.0;
        box.x_width = (xmax - xmin)>0.1?(xmax-xmin):0.1;
        box.y_width = (ymax - ymin)>0.1?(ymax-ymin):0.1;
        box.z_width = (zmax - zmin);
        bboxes.push_back(box);
    }
}

void DynamicDetector::voxelFilter(const std::vector<Eigen::Vector3d>& points, std::vector<Eigen::Vector3d>& filteredPoints){
    const double res = 0.1; // resolution of voxel
    int xVoxels = ceil(2*this->localSensorRange_(0)/res); int yVoxels = ceil(2*this->localSensorRange_(1)/res); int zVoxels = ceil(2*this->localSensorRange_(2)/res);
    int totalVoxels = xVoxels * yVoxels * zVoxels;
    // std::vector<bool> voxelOccupancyVec (totalVoxels, false);
    std::vector<int> voxelOccupancyVec (totalVoxels, 0);

    // Iterate through each points in the cloud
    filteredPoints.clear();
    
    for (int i=0; i<this->projPointsNum_; ++i){
        Eigen::Vector3d p = points[i];

        if (this->isInFilterRange(p) && (!groundFilterEnabled_ || groundFilterMode_ != "legacy_height" || p(2) >= groundHeight_) && this->pointsDepth_[i] <= this->raycastMaxLength_){
            // find the corresponding voxel id in the vector and check whether it is occupied
            int pID = this->posToAddress(p, res);
            if (pID < 0 || pID >= totalVoxels) continue;

            // add one point
            voxelOccupancyVec[pID] +=1;

            // add only if thresh points are found
            if (voxelOccupancyVec[pID] == this->voxelOccThresh_){
                filteredPoints.push_back(p);
            }
        }
    }  
}

void DynamicDetector::calcPcFeat(const std::vector<Eigen::Vector3d>& pcCluster, Eigen::Vector3d& pcClusterCenter, Eigen::Vector3d& pcClusterStd){
    int numPoints = pcCluster.size();
    
    // center
    for (int i=0 ; i<numPoints ; i++){
        pcClusterCenter(0) += pcCluster[i](0)/numPoints;
        pcClusterCenter(1) += pcCluster[i](1)/numPoints;
        pcClusterCenter(2) += pcCluster[i](2)/numPoints;
    }

    // std
    for (int i=0 ; i<numPoints ; i++){
        pcClusterStd(0) += std::pow(pcCluster[i](0) - pcClusterCenter(0),2);
        pcClusterStd(1) += std::pow(pcCluster[i](1) - pcClusterCenter(1),2);
        pcClusterStd(2) += std::pow(pcCluster[i](2) - pcClusterCenter(2),2);
    }        

    // take square root
    pcClusterStd(0) = std::sqrt(pcClusterStd(0)/numPoints);
    pcClusterStd(1) = std::sqrt(pcClusterStd(1)/numPoints);
    pcClusterStd(2) = std::sqrt(pcClusterStd(2)/numPoints);
}


double DynamicDetector::calBoxIOU(const onboardDetector::box3D& box1, const onboardDetector::box3D& box2){
    double box1Volume = box1.x_width * box1.y_width * box1.z_width;
    double box2Volume = box2.x_width * box2.y_width * box2.z_width;

    double l1Y = box1.y+box1.y_width/2-(box2.y-box2.y_width/2);
    double l2Y = box2.y+box2.y_width/2-(box1.y-box1.y_width/2);
    double l1X = box1.x+box1.x_width/2-(box2.x-box2.x_width/2);
    double l2X = box2.x+box2.x_width/2-(box1.x-box1.x_width/2);
    double l1Z = box1.z+box1.z_width/2-(box2.z-box2.z_width/2);
    double l2Z = box2.z+box2.z_width/2-(box1.z-box1.z_width/2);
    double overlapX = std::min( l1X , l2X );
    double overlapY = std::min( l1Y , l2Y );
    double overlapZ = std::min( l1Z , l2Z );
   
    if (std::max(l1X, l2X)<=std::max(box1.x_width,box2.x_width)){ 
        overlapX = std::min(box1.x_width, box2.x_width);
    }
    if (std::max(l1Y, l2Y)<=std::max(box1.y_width,box2.y_width)){ 
        overlapY = std::min(box1.y_width, box2.y_width);
    }
    if (std::max(l1Z, l2Z)<=std::max(box1.z_width,box2.z_width)){ 
        overlapZ = std::min(box1.z_width, box2.z_width);
    }


    double overlapVolume = overlapX * overlapY *  overlapZ;
    double IOU = overlapVolume / (box1Volume+box2Volume-overlapVolume);
    
    // D-IOU
    if (overlapX<=0 || overlapY<=0 ||overlapZ<=0){
        IOU = 0;
    }
    return IOU;
}

void DynamicDetector::publishUVImages(){
    cv::Mat gray, overlay;
    cv::convertScaleAbs(depthImage_, gray, 255.0/(depthMaxValue_*depthScale_));
    cv::applyColorMap(gray, overlay, cv::COLORMAP_BONE);
    if ((now()-rclcpp::Time(depthHeader_.stamp)).seconds()>0.3)
        cv::putText(overlay, "CAMERA MOTION UNKNOWN", cv::Point(10,25), cv::FONT_HERSHEY_SIMPLEX, .65, cv::Scalar(0,0,255), 2);
    auto drawBoxes = [&](const std::vector<box3D>& boxes, const cv::Scalar& color, const char* label) {
        for (const auto& box : boxes) {
            std::vector<cv::Point2f> pixels;
            bool behind = false;
            for (int ix : {-1, 1}) for (int iy : {-1, 1}) for (int iz : {-1, 1}) {
                const Eigen::Vector3d world(box.x+ix*box.x_width/2., box.y+iy*box.y_width/2., box.z+iz*box.z_width/2.);
                const Eigen::Vector3d camera = orientation_.transpose()*(world-position_);
                if (!camera.allFinite() || camera.z() < 0.05) { behind = true; continue; }
                pixels.emplace_back(fx_*camera.x()/camera.z()+cx_, fy_*camera.y()/camera.z()+cy_);
            }
            if (behind || pixels.empty()) continue;
            const cv::Rect rect = cv::boundingRect(pixels) & cv::Rect(0, 0, overlay.cols, overlay.rows);
            if (rect.empty()) continue;
            cv::rectangle(overlay, rect, color, 2);
            cv::putText(overlay, label, cv::Point(rect.x, std::max(15, rect.y-4)), cv::FONT_HERSHEY_SIMPLEX, 0.5, color, 1);
        }
    };
    if (showAllTracksOverlay_) drawBoxes(trackedBBoxes_, cv::Scalar(0, 220, 220), "TRACKED");
    drawBoxes(dynamicBBoxes_, cv::Scalar(0, 0, 255), "DYNAMIC");
    sensor_msgs::msg::Image::ConstSharedPtr depthBoxMsg = cv_bridge::CvImage(depthHeader_, "bgr8", overlay).toImageMsg();
    this->uvDepthMapPub_.publish(depthBoxMsg);
    if (uvDetector_) {
    sensor_msgs::msg::Image::ConstSharedPtr UmapBoxMsg = cv_bridge::CvImage(depthHeader_, "bgr8", uvDetector_->U_map_show).toImageMsg();
    sensor_msgs::msg::Image::ConstSharedPtr birdBoxMsg = cv_bridge::CvImage(depthHeader_, "bgr8", uvDetector_->bird_view).toImageMsg();
    this->uDepthMapPub_.publish(UmapBoxMsg); 
    this->uvBirdViewPub_.publish(birdBoxMsg);     
    }
}

void DynamicDetector::publish3dBox(const std::vector<box3D>& boxes, const rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr publisher, double r, double g, double b) {
    // visualization using bounding boxes 
    visualization_msgs::msg::Marker line;
    visualization_msgs::msg::MarkerArray lines;
    line.header.frame_id = this->worldFrameId_;
    line.header.stamp = this->depthHeader_.stamp;
    line.type = visualization_msgs::msg::Marker::LINE_LIST;
    line.action = visualization_msgs::msg::Marker::ADD;
    line.ns = "box3D";  
    line.scale.x = 0.06;
    line.color.r = r;
    line.color.g = g;
    line.color.b = b;
    line.color.a = 1.0;
    line.lifetime = rclcpp::Duration::from_seconds(0.3);
    
    // An empty complete snapshot still carries the last processed source time.
    visualization_msgs::msg::Marker clear;
    clear.header = line.header;
    if(lastDetectionStampNs_>0)clear.header.stamp = rclcpp::Time(lastDetectionStampNs_);
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    lines.markers.push_back(clear);
    for(size_t i = 0; i < boxes.size(); i++){
        line.header.stamp = depthHeader_.stamp;
        if(boxes[i].state_stamp>=0)line.header.stamp = rclcpp::Time(int64_t(boxes[i].state_stamp*1e9));
        line.points.clear();
        line.id = int(boxes[i].id);
        // visualization msgs
        line.text = " Vx " + std::to_string(boxes[i].Vx) + " Vy " + std::to_string(boxes[i].Vy) +
            " obs " + std::to_string(boxes[i].obs_x) + " " + std::to_string(boxes[i].obs_y) +
            " coast " + std::to_string(boxes[i].is_coast ? 1 : 0) +
            " sem " + std::to_string(boxes[i].sem_support) +
            " dyn " + std::to_string(boxes[i].is_dynamic ? 1 : 0) +
            " grace " + std::to_string(boxes[i].semantic_grace ? 1 : 0) +
            " fg " + std::to_string(boxes[i].semantic_candidate ? 1 : 0);
        if(boxes[i].state_stamp>=0) {
            std::ostringstream metadata;metadata<<std::setprecision(16)<<" st "<<boxes[i].state_stamp<<" ot "<<boxes[i].last_observed_stamp;
            if(boxes[i].covariance_valid){metadata<<" cov ";for(int j=0;j<16;++j){if(j)metadata<<",";metadata<<boxes[i].covariance_xyv[j];}}
            if(boxes[i].track_generation>0)metadata<<" uid "<<trackSession_<<"_"<<int(boxes[i].id)<<"_"<<boxes[i].track_generation;
            line.text += metadata.str();
        }
        double x = boxes[i].x; 
        double y = boxes[i].y; 
        double z = boxes[i].z;

        // double x_width = std::max(boxes[i].x_width,boxes[i].y_width);
        // double y_width = std::max(boxes[i].x_width,boxes[i].y_width);
        double x_width = boxes[i].x_width;
        double y_width = boxes[i].y_width;
        double z_width = boxes[i].z_width;

        // double z = 
        
        vector<geometry_msgs::msg::Point> verts;
        geometry_msgs::msg::Point p;
        // vertice 0
        p.x = x-x_width / 2.; p.y = y-y_width / 2.; p.z = z-z_width / 2.;
        verts.push_back(p);

        // vertice 1
        p.x = x-x_width / 2.; p.y = y+y_width / 2.; p.z = z-z_width / 2.;
        verts.push_back(p);

        // vertice 2
        p.x = x+x_width / 2.; p.y = y+y_width / 2.; p.z = z-z_width / 2.;
        verts.push_back(p);

        // vertice 3
        p.x = x+x_width / 2.; p.y = y-y_width / 2.; p.z = z-z_width / 2.;
        verts.push_back(p);

        // vertice 4
        p.x = x-x_width / 2.; p.y = y-y_width / 2.; p.z = z+z_width / 2.;
        verts.push_back(p);

        // vertice 5
        p.x = x-x_width / 2.; p.y = y+y_width / 2.; p.z = z+z_width / 2.;
        verts.push_back(p);

        // vertice 6
        p.x = x+x_width / 2.; p.y = y+y_width / 2.; p.z = z+z_width / 2.;
        verts.push_back(p);

        // vertice 7
        p.x = x+x_width / 2.; p.y = y-y_width / 2.; p.z = z+z_width / 2.;
        verts.push_back(p);
        
        int vert_idx[12][2] = {
            {0,1},
            {1,2},
            {2,3},
            {0,3},
            {0,4},
            {1,5},
            {3,7},
            {2,6},
            {4,5},
            {5,6},
            {4,7},
            {6,7}
        };
        
        for (size_t i=0;i<12;i++){
            line.points.push_back(verts[vert_idx[i][0]]);
            line.points.push_back(verts[vert_idx[i][1]]);
        }
        
        lines.markers.push_back(line);
        
        line.id++;
    }
    // publish
    publisher->publish(lines);
}

void DynamicDetector::transformBBox(const Eigen::Vector3d& center, const Eigen::Vector3d& size, const Eigen::Vector3d& position, const Eigen::Matrix3d& orientation,
    Eigen::Vector3d& newCenter, Eigen::Vector3d& newSize){
double x = center(0); 
double y = center(1);
double z = center(2);
double xWidth = size(0);
double yWidth = size(1);
double zWidth = size(2);

// get 8 bouding boxes coordinates in the camera frame
Eigen::Vector3d p1 (x+xWidth/2.0, y+yWidth/2.0, z+zWidth/2.0);
Eigen::Vector3d p2 (x+xWidth/2.0, y+yWidth/2.0, z-zWidth/2.0);
Eigen::Vector3d p3 (x+xWidth/2.0, y-yWidth/2.0, z+zWidth/2.0);
Eigen::Vector3d p4 (x+xWidth/2.0, y-yWidth/2.0, z-zWidth/2.0);
Eigen::Vector3d p5 (x-xWidth/2.0, y+yWidth/2.0, z+zWidth/2.0);
Eigen::Vector3d p6 (x-xWidth/2.0, y+yWidth/2.0, z-zWidth/2.0);
Eigen::Vector3d p7 (x-xWidth/2.0, y-yWidth/2.0, z+zWidth/2.0);
Eigen::Vector3d p8 (x-xWidth/2.0, y-yWidth/2.0, z-zWidth/2.0);

// transform 8 points to the map coordinate frame
Eigen::Vector3d p1m = orientation * p1 + position;
Eigen::Vector3d p2m = orientation * p2 + position;
Eigen::Vector3d p3m = orientation * p3 + position;
Eigen::Vector3d p4m = orientation * p4 + position;
Eigen::Vector3d p5m = orientation * p5 + position;
Eigen::Vector3d p6m = orientation * p6 + position;
Eigen::Vector3d p7m = orientation * p7 + position;
Eigen::Vector3d p8m = orientation * p8 + position;
std::vector<Eigen::Vector3d> pointsMap {p1m, p2m, p3m, p4m, p5m, p6m, p7m, p8m};

// find max min in x, y, z directions
double xmin=p1m(0); double xmax=p1m(0); 
double ymin=p1m(1); double ymax=p1m(1);
double zmin=p1m(2); double zmax=p1m(2);
for (Eigen::Vector3d pm : pointsMap){
if (pm(0) < xmin){xmin = pm(0);}
if (pm(0) > xmax){xmax = pm(0);}
if (pm(1) < ymin){ymin = pm(1);}
if (pm(1) > ymax){ymax = pm(1);}
if (pm(2) < zmin){zmin = pm(2);}
if (pm(2) > zmax){zmax = pm(2);}
}
newCenter(0) = (xmin + xmax)/2.0;
newCenter(1) = (ymin + ymax)/2.0;
newCenter(2) = (zmin + zmax)/2.0;
newSize(0) = xmax - xmin;
newSize(1) = ymax - ymin;
newSize(2) = zmax - zmin;
}

void DynamicDetector::getYolo3DBBox(const vision_msgs::msg::Detection2D& detection, onboardDetector::box3D& bbox3D, cv::Rect& bboxVis){
    if (this->alignedDepthImage_.empty()){
        return;
    }

    const Eigen::Vector3d humanSize (0.5, 0.5, 1.8); // FIX THAT

    // 1. retrive 2D detection result
    int topX = int(detection.bbox.center.position.x); 
    int topY = int(detection.bbox.center.position.y); 
    int xWidth = int(detection.bbox.size_x); 
    int yWidth = int(detection.bbox.size_y); 
    bboxVis.x = topX;
    bboxVis.y = topY;
    bboxVis.height = yWidth;
    bboxVis.width = xWidth;

    // 2. get thickness estimation (double MAD: double Median Absolute Deviation)
    uint16_t* rowPtr;
    double depth;
    const double inv_factor = 1.0 / this->depthScale_;
    int vMin = std::max(topY, this->depthFilterMargin_);
    int uMin = std::max(topX, this->depthFilterMargin_);
    int vMax = std::min(topY+yWidth, this->imgRows_-this->depthFilterMargin_);
    int uMax = std::min(topX+xWidth, this->imgCols_-this->depthFilterMargin_);
    std::vector<double> depthValues;


    // record the depth values in the potential regions
    for (int v=vMin; v<vMax; ++v){ // row
        rowPtr = this->alignedDepthImage_.ptr<uint16_t>(v);
        for (int u=uMin; u<uMax; ++u){ // column
            depth = (*rowPtr) * inv_factor;
            if (depth >= this->depthMinValue_ and depth <= this->depthMaxValue_){
                depthValues.push_back(depth);
            }
            ++rowPtr;
        }
    }
    if (depthValues.size() == 0){ // in case of out of range
        return;
    }

    // double MAD calculation
    double depthMedian, MAD;
    this->calculateMAD(depthValues, depthMedian, MAD);
    // cout << "MAD: " << MAD << endl;

    double depthMin = 10.0; double depthMax = -10.0;
    // find min max depth value
    for (int v=vMin; v<vMax; ++v){ // row
        rowPtr = this->alignedDepthImage_.ptr<uint16_t>(v);
        for (int u=uMin; u<uMax; ++u){ // column
            depth = (*rowPtr) * inv_factor;
            if (depth >= this->depthMinValue_ and depth <= this->depthMaxValue_){
                if ((depth < depthMin) and (depth >= depthMedian - 1.5 * MAD)){
                    depthMin = depth;
                }

                if ((depth > depthMax) and (depth <= depthMedian + 1.5 * MAD)){
                    depthMax = depth;
                }
            }
            ++rowPtr;
        }
    }
    
    if (depthMin == 10.0 or depthMax == -10.0){ // in case the depth value is not available
        return;
    }

    // 3. project points into 3D in the camera frame
    Eigen::Vector3d pUL, pBR, center;
    pUL(0) = (topX - this->cxC_) * depthMedian / this->fxC_;
    pUL(1) = (topY - this->cyC_) * depthMedian / this->fyC_;
    pUL(2) = depthMedian;

    pBR(0) = (topX + xWidth - this->cxC_) * depthMedian / this->fxC_;
    pBR(1) = (topY + yWidth- this->cyC_) * depthMedian / this->fyC_;
    pBR(2) = depthMedian;

    center(0) = (pUL(0) + pBR(0))/2.0;
    center(1) = (pUL(1) + pBR(1))/2.0;
    center(2) = depthMedian;

    double xWidth3D = std::abs(pBR(0) - pUL(0));
    double yWidth3D = std::abs(pBR(1) - pUL(1));
    double zWidth3D = depthMax - depthMin; 
    if ((zWidth3D/humanSize(2)>=2.0) or (zWidth3D/humanSize(2) <= 0.5)){ // error is too large, then use the predefined size
        zWidth3D = humanSize(2);
    }       
    Eigen::Vector3d size (xWidth3D, yWidth3D, zWidth3D);

    // 4. transform 3D points into world frame
    Eigen::Vector3d newCenter, newSize;
    this->transformBBox(center, size, this->positionColor_, this->orientationColor_, newCenter, newSize);
    bbox3D.x = newCenter(0);
    bbox3D.y = newCenter(1);
    bbox3D.z = newCenter(2);

    bbox3D.x_width = newSize(0);
    bbox3D.y_width = newSize(1);
    bbox3D.z_width = newSize(2);

    // 5. check the bounding box size. If the bounding box size is too different from the predefined size, overwrite the size
    if ((bbox3D.x_width/humanSize(0)>=2.0) or (bbox3D.x_width/humanSize(0)<=0.5)){
        bbox3D.x_width = humanSize(0);
    }

    if ((bbox3D.y_width/humanSize(1)>=2.0) or (bbox3D.y_width/humanSize(1)<=0.5)){
        bbox3D.y_width = humanSize(1);
    }

    if ((bbox3D.z_width/humanSize(2)>=2.0) or (bbox3D.z_width/humanSize(2)<=0.5)){
        bbox3D.z = humanSize(2)/2.;
        bbox3D.z_width = humanSize(2);
    }
}

bool DynamicDetector::isInFov(const Eigen::Vector3d& position, const Eigen::Matrix3d& orientation, Eigen::Vector3d& point){
    Eigen::Vector3d worldRay = point - position;
    Eigen::Vector3d camUnitX(1,0,0);
    Eigen::Vector3d camUnitY(0,1,0);
    Eigen::Vector3d camUnitZ(0,0,1);
    Eigen::Vector3d camRay;
    Eigen::Vector3d displacement; 

    // z is in depth direction in camera coord
    camRay = orientation.inverse()*worldRay;
    double camRayX = abs(camRay.dot(camUnitX));
    double camRayY = abs(camRay.dot(camUnitY));
    double camRayZ = abs(camRay.dot(camUnitZ));

    double htan = camRayX/camRayZ;
    double vtan = camRayY/camRayZ;
    
    double pi = 3.1415926;
    return htan<tan(42*pi/180) && vtan<tan(28*pi/180) && camRayZ<this->depthMaxValue_; // FIX THAT
}

void DynamicDetector::updatePoseHist(){
    observationTimes_.push_front(double(depthHeader_.stamp.sec)+depthHeader_.stamp.nanosec*1e-9);
    while (observationTimes_.size()>size_t(histSize_)) observationTimes_.pop_back();
    this->positionHist_.push_front(this->position_);
    this->orientationHist_.push_front(this->orientation_);
    while (int(this->positionHist_.size()) > this->histSize_) this->positionHist_.pop_back();
    while (int(this->orientationHist_.size()) > this->histSize_) this->orientationHist_.pop_back();
}


void DynamicDetector::calculateMAD(std::vector<double>& depthValues, double& depthMedian, double& MAD){
    std::sort(depthValues.begin(), depthValues.end());
    int medianIdx = int(depthValues.size()/2);
    depthMedian = depthValues[medianIdx]; // median of all data

    std::vector<double> deviations;
    for (size_t i=0; i<depthValues.size(); ++i){
        deviations.push_back(std::abs(depthValues[i] - depthMedian));
    }
    std::sort(deviations.begin(), deviations.end());
    MAD = deviations[int(deviations.size()/2)];
}

int DynamicDetector::getBestOverlapBBox(const onboardDetector::box3D& currBBox, const std::vector<onboardDetector::box3D>& targetBBoxes, double& bestIOU){
    bestIOU = 0.0;
    int bestIOUIdx = -1; // no match
    for (size_t i=0; i<targetBBoxes.size(); ++i){
        onboardDetector::box3D targetBBox = targetBBoxes[i];
        double IOU = this->calBoxIOU(currBBox, targetBBox);
        if (IOU > bestIOU){
            bestIOU = IOU;
            bestIOUIdx = i;
        }
    }
    return bestIOUIdx;
}

void DynamicDetector::getDynamicPc(std::vector<Eigen::Vector3d>& dynamicPc){
    Eigen::Vector3d curPoint;
    for (size_t i=0 ; i<this->filteredPoints_.size() ; ++i){
        curPoint = this->filteredPoints_[i];
        for (size_t j=0; j<this->dynamicBBoxes_.size() ; ++j){
            if (abs(curPoint(0)-this->dynamicBBoxes_[j].x)<=this->dynamicBBoxes_[j].x_width/2 and 
                abs(curPoint(1)-this->dynamicBBoxes_[j].y)<=this->dynamicBBoxes_[j].y_width/2 and 
                abs(curPoint(2)-this->dynamicBBoxes_[j].z)<=this->dynamicBBoxes_[j].z_width/2) {
                    dynamicPc.push_back(curPoint);
                    break;
                }
        }
    }
}

void DynamicDetector::publishPoints(const std::vector<Eigen::Vector3d>& points, const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher){
    pcl::PointXYZ pt;
    pcl::PointCloud<pcl::PointXYZ> cloud;        
    for (size_t i=0; i<points.size(); ++i){
        pt.x = points[i](0);
        pt.y = points[i](1);
        pt.z = points[i](2);
        cloud.push_back(pt);
    }    
    cloud.width = cloud.points.size();
    cloud.height = 1; // FIX THAT
    cloud.is_dense = true;
    cloud.header.frame_id = this->worldFrameId_; // FIX THAT

    sensor_msgs::msg::PointCloud2 cloudMsg;
    pcl::toROSMsg(cloud, cloudMsg);
    cloudMsg.header.stamp = this->depthHeader_.stamp;
    publisher->publish(cloudMsg);
}

void DynamicDetector::publishYoloImages(){
    if (detectedAlignedDepthImg_.empty()) return;
    sensor_msgs::msg::Image::ConstSharedPtr detectedAlignedImgMsg = cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", this->detectedAlignedDepthImg_).toImageMsg();
    this->detectedAlignedDepthImgPub_.publish(detectedAlignedImgMsg);
}

void DynamicDetector::publishHistoryTraj(){
    visualization_msgs::msg::MarkerArray trajMsg;
    int countMarker = 0;
    for (size_t i=0; i<this->boxHist_.size(); ++i){
        visualization_msgs::msg::Marker traj;
        traj.header.frame_id = this->worldFrameId_; // FIX THAT
        traj.header.stamp = this->now();
        traj.ns = "dynamic_detector";
        traj.id = countMarker;
        traj.type = visualization_msgs::msg::Marker::LINE_LIST;
        traj.scale.x = 0.03;
        traj.scale.y = 0.03;
        traj.scale.z = 0.03;
        traj.color.a = 1.0; // Don't forget to set the alpha!
        traj.color.r = 0.0;
        traj.color.g = 1.0;
        traj.color.b = 0.0;
        for (size_t j=0; j<this->boxHist_[i].size()-1; ++j){
            geometry_msgs::msg::Point p1, p2;
            onboardDetector::box3D box1 = this->boxHist_[i][j];
            onboardDetector::box3D box2 = this->boxHist_[i][j+1];
            p1.x = box1.x; p1.y = box1.y; p1.z = box1.z;
            p2.x = box2.x; p2.y = box2.y; p2.z = box2.z;
            traj.points.push_back(p1);
            traj.points.push_back(p2);
        }

        ++countMarker;
        trajMsg.markers.push_back(traj);
    }
    this->historyTrajPub_->publish(trajMsg);
}

void DynamicDetector::publishVelVis(){ // publish velocities for all tracked objects
    visualization_msgs::msg::MarkerArray velVisMsg;
    int countMarker = 0;
    for (size_t i=0; i<this->trackedBBoxes_.size(); ++i){
        visualization_msgs::msg::Marker velMarker;
        velMarker.header.frame_id = this->worldFrameId_; // FIX THAT
        velMarker.header.stamp = this->now();
        velMarker.ns = "dynamic_detector";
        velMarker.id =  countMarker;
        velMarker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
        velMarker.pose.position.x = this->trackedBBoxes_[i].x;
        velMarker.pose.position.y = this->trackedBBoxes_[i].y;
        velMarker.pose.position.z = this->trackedBBoxes_[i].z + this->trackedBBoxes_[i].z_width/2. + 0.3;
        velMarker.scale.x = 0.15;
        velMarker.scale.y = 0.15;
        velMarker.scale.z = 0.15;
        velMarker.color.a = 1.0;
        velMarker.color.r = 1.0;
        velMarker.color.g = 0.0;
        velMarker.color.b = 0.0;
        velMarker.lifetime = rclcpp::Duration::from_seconds(0.1);
        double vx = this->trackedBBoxes_[i].Vx;
        double vy = this->trackedBBoxes_[i].Vy;
        double vNorm = sqrt(vx*vx+vy*vy);
        std::string velText = "Vx=" + std::to_string(vx) + ", Vy=" + std::to_string(vy) + ", |V|=" + std::to_string(vNorm);
        velMarker.text = velText;
        velVisMsg.markers.push_back(velMarker);
        ++countMarker;
    }
    this->velVisPub_->publish(velVisMsg);
}

}
