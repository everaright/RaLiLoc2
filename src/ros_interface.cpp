#include "raliloc2/raliloc2_common.h"
#include "raliloc2/planarity_analyzer.h"
#include "raliloc2/robust_point_to_plane_icp.h"
#include "raliloc2/pointwise_correction.h"
// Angle brackets on purpose: src/ still contains a stale, read-only duplicate
// of map_manager.h (owned by another user). A quoted include would resolve to
// that sibling file before include/. Remove the duplicate to switch back.
#include <raliloc2/map_manager.h>
#include "raliloc2/degeneracy_analyzer.h"
#include "raliloc2/alignment_evaluator.h"
#include "raliloc2/icp_optimization_pipeline.h"
#include "raliloc2/candidate_evaluator.h"
#include "raliloc2/ros_interface.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <limits>
#include <map>
#include <mutex>
#include <numeric>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>

#include <geometry_msgs/Pose.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <pcl/common/point_tests.h>
#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <ros/ros.h>
#include <ros/topic.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/String.h>

namespace {
using namespace raliloc2;


class WorldFrameCloudMergerICP {
 public:
  WorldFrameCloudMergerICP()
      : nh_(),
        pnh_("~"),
        latest_child_frame_id_("body"),
        last_kf_odom_pose_(Mat4::Identity()),
        last_kf_corrected_pose_(Mat4::Identity()) {
    loadParameters();
    map_manager_.configure(nh_, map_topic_, map_reload_interval_,
                           map_reload_timeout_, map_reload_once_);
    raliloc2::DegeneracyConfig dc;
    dc.feature_sample_max_points = icp_feature_sample_max_points_;
    dc.ratio_thresh_3d = icp_degenerate_ratio_thresh_;
    dc.ratio_thresh_2d = icp_degenerate_ratio_thresh_2d_;
    dc.min_spread = icp_min_spread_;
    dc.axis_ratio_thresh = icp_axis_ratio_thresh_;
    dc.fuse_lidar_enable = degeneracy_fuse_lidar_enable_;
    dc.fuse_radar_weight = degeneracy_fuse_radar_weight_;
    dc.fuse_match_radius = degeneracy_fuse_match_radius_;
    dc.fuse_match_neighbors = degeneracy_fuse_match_neighbors_;
    dc.fuse_min_lidar_points = degeneracy_fuse_min_lidar_points_;
    dc.fuse_max_lidar_points = degeneracy_fuse_max_lidar_points_;
    degeneracy_analyzer_.setConfig(dc);
    raliloc2::DegeneracyHysteresisConfig hc;
    hc.enabled = degeneracy_hysteresis_enable_;
    hc.ratio_thresh_3d = icp_degenerate_ratio_thresh_;
    hc.ratio_thresh_2d = icp_degenerate_ratio_thresh_2d_;
    hc.axis_ratio_thresh = icp_axis_ratio_thresh_;
    hc.enter_scale = degeneracy_hysteresis_enter_scale_;
    hc.exit_scale = degeneracy_hysteresis_exit_scale_;
    hc.axis_enter_scale = degeneracy_hysteresis_axis_enter_scale_;
    hc.axis_exit_scale = degeneracy_hysteresis_axis_exit_scale_;
    degeneracy_stabilizer_.setConfig(hc);
    alignment_evaluator_.setMaxPoints(icp_eval_max_points_);
    raliloc2::IcpOptimizationConfig optimization_config;
    optimization_config.pointwise.enabled = pointwise_correction_enable_;
    optimization_config.pointwise.k = pointwise_correction_k_;
    optimization_config.pointwise.sigma = pointwise_correction_sigma_;
    optimization_config.pointwise.step = pointwise_correction_step_;
    optimization_config.icp_iters_per_correction = icp_iters_per_correction_;
    optimization_config.pointwise_stop_avg_disp_thresh = pointwise_correction_stop_avg_disp_thresh_;
    optimization_config.radar_covariance_enabled = radar_covariance_enable_;
    optimization_config.radar_covariance_neighbors = radar_covariance_neighbors_;
    optimization_config.radar_covariance_initial_confidence = radar_covariance_initial_confidence_;
    optimization_config.radar_covariance_growth_rate = radar_covariance_growth_rate_;
    optimization_config.radar_covariance_min_quality = radar_covariance_min_quality_;
    optimization_config.radar_covariance_min_stability = radar_covariance_min_stability_;
    optimization_config.radar_covariance_stability_shape_scale = radar_covariance_stability_shape_scale_;
    optimization_config.radar_covariance_stability_scale_scale = radar_covariance_stability_scale_scale_;
    optimization_config.radar_source_planarity_gate_enabled = radar_source_planarity_gate_enable_;
    optimization_config.radar_source_planarity_neighbors = radar_source_planarity_neighbors_;
    optimization_config.radar_source_planarity_min_initial = radar_source_planarity_min_initial_;
    optimization_config.radar_source_planarity_min_final = radar_source_planarity_min_final_;
    optimization_config.map_fine_voxel_low_count = map_fine_voxel_low_count_;
    optimization_config.map_fine_voxel_high_count = map_fine_voxel_high_count_;
    optimization_config.map_fine_voxel_small = map_fine_voxel_small_;
    optimization_config.map_fine_voxel_mid = map_fine_voxel_mid_;
    optimization_config.map_fine_voxel_large = map_fine_voxel_large_;
    optimization_pipeline_.setConfig(optimization_config);
    raliloc2::CandidateAcceptanceConfig candidate_config;
    candidate_config.min_matched = icp_accept_min_matched_;
    candidate_config.max_rmse = icp_accept_max_rmse_;
    candidate_config.min_match_ratio = icp_accept_min_match_ratio_;
    candidate_config.max_translation_update = icp_update_trans_limit_;
    candidate_config.max_rotation_update_deg = icp_update_rotdeg_limit_;
    candidate_evaluator_.setConfig(candidate_config);

    raw_path_.header.frame_id = world_frame_;
    corrected_path_.header.frame_id = world_frame_;

    pub_merged_ = nh_.advertise<sensor_msgs::PointCloud2>(pub_topic_, 5);
    pub_merged_correct_ = nh_.advertise<sensor_msgs::PointCloud2>(pub_correct_topic_, 5);
    pub_odom_correct_ = nh_.advertise<nav_msgs::Odometry>(pub_odom_correct_topic_, 10);
    pub_submap_ = nh_.advertise<sensor_msgs::PointCloud2>(pub_submap_topic_, 5);
  pub_nonrigid_final_ = nh_.advertise<sensor_msgs::PointCloud2>(
    pub_nonrigid_final_topic_, 5);
    pub_scan_downsampled_ = nh_.advertise<sensor_msgs::PointCloud2>(
        pub_scan_downsampled_topic_, 5);
    // Full paths are latched and refreshed sparsely; per-frame updates use
    // PoseStamped so subscribers do not receive the complete history again.
    pub_path_ = nh_.advertise<nav_msgs::Path>(pub_path_topic_, 1, true);
    pub_raw_path_ = nh_.advertise<nav_msgs::Path>(pub_raw_path_topic_, 1, true);
    pub_raw_pose_incremental_ =
        nh_.advertise<geometry_msgs::PoseStamped>(pub_raw_pose_topic_, 1000);
    pub_corrected_pose_incremental_ =
        nh_.advertise<geometry_msgs::PoseStamped>(pub_corrected_pose_topic_, 1000);

    odom_sub_ = nh_.subscribe(odom_topic_, 10000, &WorldFrameCloudMergerICP::cbOdom, this);
    cloud_sub_ = nh_.subscribe(cloud_topic_, 10000, &WorldFrameCloudMergerICP::cbCloud, this);
  smoke_state_sub_ =
    nh_.subscribe(smoke_state_topic_, 1000, &WorldFrameCloudMergerICP::cbSmokeState, this);

    // Start map I/O only after ROS publishers/subscribers are registered,
    // matching the original node startup ordering.
    if (icp_enable_) map_manager_.loadMap(30.0);
    map_manager_.startReloadIfEnabled(icp_enable_ && map_reload_enable_);

  }

  ~WorldFrameCloudMergerICP() { shutdown(); }

  void shutdown() {
    bool expected = false;
    if (!shutdown_called_.compare_exchange_strong(expected, true)) {
      return;
    }

    map_manager_.shutdown();
  }

 private:
  struct OdomItem {
    double t = 0.0;
    Mat4 pose = Mat4::Identity();
  };

  struct CloudFrame {
    std::vector<Vec3> points;
    double t = 0.0;
    Mat4 pose = Mat4::Identity();
  };

  void loadParameters() {
    // Subscribed topics match the DopRIO frontend defaults (/doprio/odometry,
    // /doprio/points) so the backend connects to it out of the box. The prior
    // map is published by doprio/scripts/prior_map_publisher.py on /Laser_map.
    pnh_.param<std::string>("odom_topic", odom_topic_, "/doprio/odometry");
    pnh_.param<std::string>("cloud_topic", cloud_topic_, "/doprio/points");
    pnh_.param<std::string>("map_topic", map_topic_, "/Laser_map");

    pnh_.param<std::string>("pub_topic", pub_topic_, "/merged_scan_icp");
    pnh_.param<std::string>("pub_correct_topic", pub_correct_topic_, "/merged_scan_icp_correct");
    pnh_.param<std::string>("pub_odom_correct_topic", pub_odom_correct_topic_, "/odom_correct_0");
    pnh_.param<std::string>("pub_submap_topic", pub_submap_topic_, "/submap_points");
  pnh_.param<std::string>("pub_nonrigid_final_topic", pub_nonrigid_final_topic_,
              "/merged_scan_icp_nonrigid_final");
  pnh_.param<std::string>("pub_scan_downsampled_topic", pub_scan_downsampled_topic_,
                          "/merged_scan_icp_downsampled");
    pnh_.param<std::string>("pub_path_topic", pub_path_topic_, "/corrected_path");
    pnh_.param<std::string>("pub_raw_path_topic", pub_raw_path_topic_, "/raw_path");
    pnh_.param<std::string>("pub_raw_pose_topic", pub_raw_pose_topic_,
                            "/raw_pose_incremental");
    pnh_.param<std::string>("pub_corrected_pose_topic", pub_corrected_pose_topic_,
                            "/corrected_pose_incremental");
    pnh_.param("path_full_publish_every_n", path_full_publish_every_n_, 10);
    path_full_publish_every_n_ = std::max(path_full_publish_every_n_, 1);

    pnh_.param<std::string>("world_frame", world_frame_, "camera_init");
    pnh_.param<std::string>("body_frame", body_frame_, "body");

    // Relocalization initial transform: aligns the frontend world frame
    // (camera_init) to the prior-map frame. 16 row-major numbers, identity by
    // default. Resolution order:
    //   ~world_to_map_matrix  (explicit node param)
    //   /reloc/world_to_map_matrix  (loaded from doprio/config/reloc.yaml)
    //   identity
    std::string world_to_map_str = "";
    pnh_.param<std::string>("world_to_map_matrix", world_to_map_str, world_to_map_str);
    if (world_to_map_str.empty()) {
      nh_.param<std::string>("/reloc/world_to_map_matrix", world_to_map_str,
                             world_to_map_str);
    }
    if (world_to_map_str.empty()) {
      world_to_map_str = "1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1";
    }
    {
      std::istringstream iss(world_to_map_str);
      Mat4 m = Mat4::Identity();
      bool ok = true;
      for (int r = 0; r < 4 && ok; ++r) {
        for (int c = 0; c < 4; ++c) {
          if (!(iss >> m(r, c))) {
            ok = false;
            break;
          }
        }
      }
      if (!ok) {
        ROS_WARN("world_to_map_matrix must be 16 numbers; using identity. Got: %s",
                 world_to_map_str.c_str());
        m = Mat4::Identity();
      }
      world_to_map_matrix_ = m;
    }

    pnh_.param("window_size", window_size_, 10000);
    pnh_.param("max_odom_buffer", max_odom_buffer_, 20000);
    pnh_.param("max_interp_gap", max_interp_gap_, 0.2);
    // Backward-compatible fallback for older launches. Garden overrides the
    // sensor-specific values below to downsample LiDAR and mmWave separately.
    pnh_.param("voxel_size", voxel_size_, 0.0);
    pnh_.param("lidar_voxel_size", lidar_voxel_size_, voxel_size_);
    pnh_.param("mmwave_frame_voxel_size", mmwave_frame_voxel_size_, 0.0);
    pnh_.param("mmwave_voxel_size", mmwave_voxel_size_, voxel_size_);
    pnh_.param("radar_local_z_min", radar_local_z_min_, -3.0);
    pnh_.param("radar_local_z_max", radar_local_z_max_, 3.0);

    pnh_.param<std::string>("pose_mode", pose_mode_, "nearest");
    std::transform(pose_mode_.begin(), pose_mode_.end(), pose_mode_.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (pose_mode_ != "nearest" && pose_mode_ != "interpolate") {
      ROS_WARN("Invalid pose_mode=%s, fallback to nearest", pose_mode_.c_str());
      pose_mode_ = "nearest";
    }

    pnh_.param("icp_enable", icp_enable_, true);
    pnh_.param("crop_range", crop_range_, 15.0);
    pnh_.param("icp_min_points", icp_min_points_, 30);
    pnh_.param("icp_max_points", icp_max_points_, 5000);
    pnh_.param("denoise_ror_enable", denoise_ror_enable_, true);
    pnh_.param("denoise_ror_radius", denoise_ror_radius_, 0.6);
    pnh_.param("denoise_ror_min_neighbors", denoise_ror_min_neighbors_, 4);
    denoise_ror_radius_ = std::max(denoise_ror_radius_, 1e-6);
    denoise_ror_min_neighbors_ = std::max(denoise_ror_min_neighbors_, 1);
    pnh_.param("denoise_sor_enable", denoise_sor_enable_, true);
    pnh_.param("denoise_sor_mean_k", denoise_sor_mean_k_, 20);
    pnh_.param("denoise_sor_stddev_mul", denoise_sor_stddev_mul_, 1.0);
    denoise_sor_mean_k_ = std::max(denoise_sor_mean_k_, 2);
    denoise_sor_stddev_mul_ = std::max(denoise_sor_stddev_mul_, 1e-6);
    pnh_.param("denoise_require_smoke", denoise_require_smoke_, true);
    pnh_.param("denoise_smoke_delay_sec", denoise_smoke_delay_sec_, 5.0);
    denoise_smoke_delay_sec_ = std::max(denoise_smoke_delay_sec_, 0.0);
    pnh_.param<std::string>("smoke_state_topic", smoke_state_topic_, "/smoke_state");
  pnh_.param("pointwise_correction_enable", pointwise_correction_enable_, true);
  pnh_.param("pointwise_correction_k", pointwise_correction_k_, 5);
  pnh_.param("pointwise_correction_sigma", pointwise_correction_sigma_, 0.5);
  pnh_.param("pointwise_correction_step", pointwise_correction_step_, 0.3);
  pnh_.param("pointwise_correction_stop_avg_disp_thresh",
             pointwise_correction_stop_avg_disp_thresh_, 0.05);
  pnh_.param("icp_iters_per_correction", icp_iters_per_correction_, 5);
  pnh_.param("radar_covariance_enable", radar_covariance_enable_, true);
  pnh_.param("radar_covariance_neighbors", radar_covariance_neighbors_, 20);
  pnh_.param("radar_covariance_initial_confidence", radar_covariance_initial_confidence_, 0.05);
  pnh_.param("radar_covariance_growth_rate", radar_covariance_growth_rate_, 0.25);
  pnh_.param("radar_covariance_min_quality", radar_covariance_min_quality_, 0.10);
  pnh_.param("radar_covariance_min_stability", radar_covariance_min_stability_, 0.25);
  pnh_.param("radar_covariance_stability_shape_scale", radar_covariance_stability_shape_scale_, 0.25);
  pnh_.param("radar_covariance_stability_scale_scale", radar_covariance_stability_scale_scale_, 0.50);
  pnh_.param("radar_source_planarity_gate_enable", radar_source_planarity_gate_enable_, true);
  pnh_.param("radar_source_planarity_neighbors", radar_source_planarity_neighbors_, 10);
  pnh_.param("radar_source_planarity_min_initial", radar_source_planarity_min_initial_, 0.10);
  pnh_.param("radar_source_planarity_min_final", radar_source_planarity_min_final_, 0.30);
  pnh_.param("publish_nonrigid_final_cloud", publish_nonrigid_final_cloud_, true);
  pnh_.param("publish_scan_downsampled_cloud", publish_scan_downsampled_cloud_, true);
  pnh_.param("z_axis_correction_enable", z_axis_correction_enable_, true);
  pointwise_correction_k_ = std::max(pointwise_correction_k_, 3);
  pointwise_correction_sigma_ = std::max(pointwise_correction_sigma_, 1e-6);
  pointwise_correction_step_ = clampValue(pointwise_correction_step_, 0.0, 1.0);
  pointwise_correction_stop_avg_disp_thresh_ =
      std::max(pointwise_correction_stop_avg_disp_thresh_, 0.0);
  icp_iters_per_correction_ = std::max(icp_iters_per_correction_, 1);
  radar_covariance_neighbors_ = std::max(radar_covariance_neighbors_, 3);
  radar_covariance_initial_confidence_ =
      clampValue(radar_covariance_initial_confidence_, 0.0, 1.0);
  radar_covariance_growth_rate_ =
      clampValue(radar_covariance_growth_rate_, 0.0, 1.0);
  radar_covariance_min_quality_ =
      clampValue(radar_covariance_min_quality_, 0.0, 1.0);
  radar_covariance_min_stability_ =
      clampValue(radar_covariance_min_stability_, 0.0, 1.0);
  radar_covariance_stability_shape_scale_ =
      std::max(radar_covariance_stability_shape_scale_, 1e-3);
  radar_covariance_stability_scale_scale_ =
      std::max(radar_covariance_stability_scale_scale_, 1e-3);
  radar_source_planarity_neighbors_ =
      std::max(radar_source_planarity_neighbors_, 3);
  radar_source_planarity_min_initial_ =
      clampValue(radar_source_planarity_min_initial_, 0.0, 1.0);
  radar_source_planarity_min_final_ =
      clampValue(radar_source_planarity_min_final_,
                 radar_source_planarity_min_initial_, 1.0);
    pnh_.param("icp_eval_max_dist_normal", icp_eval_max_dist_normal_, 0.1);
    pnh_.param("icp_eval_max_dist_line", icp_eval_max_dist_line_, 0.2);
    icp_eval_max_dist_normal_ = std::max(icp_eval_max_dist_normal_, 1e-6);
    icp_eval_max_dist_line_ = std::max(icp_eval_max_dist_line_, 1e-6);
    pnh_.param("icp_eval_max_points", icp_eval_max_points_, 1200);
    icp_eval_max_points_ = std::max(icp_eval_max_points_, 200);
    pnh_.param("icp_feature_sample_max_points", icp_feature_sample_max_points_, 1500);
    icp_feature_sample_max_points_ =
        std::max(icp_feature_sample_max_points_, 300);
    pnh_.param("map_fine_voxel_low_count", map_fine_voxel_low_count_, 50000);
    pnh_.param("map_fine_voxel_high_count", map_fine_voxel_high_count_, 150000);
    pnh_.param("map_fine_voxel_small", map_fine_voxel_small_, 0.2);
    pnh_.param("map_fine_voxel_mid", map_fine_voxel_mid_, 0.4);
    pnh_.param("map_fine_voxel_large", map_fine_voxel_large_, 0.6);
    map_fine_voxel_low_count_ = std::max(map_fine_voxel_low_count_, 0);
    map_fine_voxel_high_count_ =
        std::max(map_fine_voxel_high_count_, map_fine_voxel_low_count_);
    map_fine_voxel_small_ = std::max(map_fine_voxel_small_, 0.0);
    map_fine_voxel_mid_ = std::max(map_fine_voxel_mid_, 0.0);
    map_fine_voxel_large_ = std::max(map_fine_voxel_large_, 0.0);

    pnh_.param("radar_submap_count", radar_submap_count_, 20);
    pnh_.param("accumulate_only_in_smoke", accumulate_only_in_smoke_, false);

    pnh_.param("icp_accept_min_matched", icp_accept_min_matched_, 200);
    icp_accept_min_matched_ = std::max(icp_accept_min_matched_, 30);
    pnh_.param("icp_accept_max_rmse", icp_accept_max_rmse_, 0.3);
    pnh_.param("icp_accept_min_match_ratio", icp_accept_min_match_ratio_, 0.5);
    pnh_.param("icp_update_trans_limit", icp_update_trans_limit_, 2.0);
    pnh_.param("icp_update_rotdeg_limit", icp_update_rotdeg_limit_, 10.0);

    pnh_.param("icp_degenerate_ratio_thresh", icp_degenerate_ratio_thresh_, 2.0);
    pnh_.param("icp_degenerate_ratio_thresh_2d",
               icp_degenerate_ratio_thresh_2d_, 2.0);
    pnh_.param("icp_min_spread", icp_min_spread_, 15.0);
  pnh_.param("icp_axis_ratio_thresh", icp_axis_ratio_thresh_, 5.0);

    // Radar-LiDAR fused degeneracy covariance (RaLiLoc2 Eq.14-18).
    pnh_.param("degeneracy_fuse_lidar_enable", degeneracy_fuse_lidar_enable_, true);
    pnh_.param("degeneracy_fuse_radar_weight", degeneracy_fuse_radar_weight_, 0.6);
    pnh_.param("degeneracy_fuse_match_radius", degeneracy_fuse_match_radius_, 0.8);
    pnh_.param("degeneracy_fuse_match_neighbors", degeneracy_fuse_match_neighbors_, 5);
    pnh_.param("degeneracy_fuse_min_lidar_points", degeneracy_fuse_min_lidar_points_, 30);
    pnh_.param("degeneracy_fuse_max_lidar_points", degeneracy_fuse_max_lidar_points_, 4000);
    degeneracy_fuse_radar_weight_ =
        raliloc2::clampValue(degeneracy_fuse_radar_weight_, 0.0, 1.0);
    degeneracy_fuse_match_radius_ = std::max(degeneracy_fuse_match_radius_, 1e-3);
    degeneracy_fuse_match_neighbors_ = std::max(degeneracy_fuse_match_neighbors_, 1);
    degeneracy_fuse_min_lidar_points_ = std::max(degeneracy_fuse_min_lidar_points_, 1);
    degeneracy_fuse_max_lidar_points_ =
        std::max(degeneracy_fuse_max_lidar_points_, degeneracy_fuse_min_lidar_points_);

    // Degeneracy-type hysteresis: keeps the correction subspace from flapping
    // between keyframes (normal <-> line_like <-> point_like). The band is
    // expressed as a scale of icp_degenerate_ratio_thresh(_2d) /
    // icp_axis_ratio_thresh so one setting serves both indoor and outdoor
    // profiles even though their base ratios differ by orders of magnitude.
    pnh_.param("degeneracy_hysteresis_enable", degeneracy_hysteresis_enable_, true);
    pnh_.param("degeneracy_hysteresis_enter_scale",
               degeneracy_hysteresis_enter_scale_, 1.2);
    pnh_.param("degeneracy_hysteresis_exit_scale",
               degeneracy_hysteresis_exit_scale_, 0.8);
    pnh_.param("degeneracy_hysteresis_axis_enter_scale",
               degeneracy_hysteresis_axis_enter_scale_, 1.2);
    pnh_.param("degeneracy_hysteresis_axis_exit_scale",
               degeneracy_hysteresis_axis_exit_scale_, 0.8);
    degeneracy_hysteresis_enter_scale_ =
        std::max(degeneracy_hysteresis_enter_scale_, 1.0);
    degeneracy_hysteresis_axis_enter_scale_ =
        std::max(degeneracy_hysteresis_axis_enter_scale_, 1.0);
    // Keep a real band: exit must stay strictly below enter.
    if (degeneracy_hysteresis_exit_scale_ >= degeneracy_hysteresis_enter_scale_) {
      ROS_WARN("degeneracy_hysteresis_exit_scale (%.3f) >= enter_scale (%.3f); "
               "falling back to %.3f",
               degeneracy_hysteresis_exit_scale_,
               degeneracy_hysteresis_enter_scale_,
               degeneracy_hysteresis_enter_scale_ * 0.8);
      degeneracy_hysteresis_exit_scale_ = degeneracy_hysteresis_enter_scale_ * 0.8;
    }
    if (degeneracy_hysteresis_axis_exit_scale_ >=
        degeneracy_hysteresis_axis_enter_scale_) {
      ROS_WARN("degeneracy_hysteresis_axis_exit_scale (%.3f) >= axis_enter_scale "
               "(%.3f); falling back to %.3f",
               degeneracy_hysteresis_axis_exit_scale_,
               degeneracy_hysteresis_axis_enter_scale_,
               degeneracy_hysteresis_axis_enter_scale_ * 0.8);
      degeneracy_hysteresis_axis_exit_scale_ =
          degeneracy_hysteresis_axis_enter_scale_ * 0.8;
    }
    degeneracy_hysteresis_exit_scale_ =
        clampValue(degeneracy_hysteresis_exit_scale_, 0.0,
                   degeneracy_hysteresis_enter_scale_);
    degeneracy_hysteresis_axis_exit_scale_ =
        clampValue(degeneracy_hysteresis_axis_exit_scale_, 0.0,
                   degeneracy_hysteresis_axis_enter_scale_);

    pnh_.param("kf_dist_thresh", kf_dist_thresh_, 1.0);
    pnh_.param("kf_angle_thresh", kf_angle_thresh_, 10.0);

    pnh_.param("map_reload_enable", map_reload_enable_, true);
    pnh_.param("map_reload_interval", map_reload_interval_, 10.0);
    pnh_.param("map_reload_timeout", map_reload_timeout_, 5.0);
    pnh_.param("map_reload_once", map_reload_once_, false);

    latest_child_frame_id_ = body_frame_;
  }

  static Mat4 poseToMat(const nav_msgs::Odometry& odom_msg) {
    const geometry_msgs::Point& p = odom_msg.pose.pose.position;
    const geometry_msgs::Quaternion& q = odom_msg.pose.pose.orientation;

    Eigen::Quaterniond quat(q.w, q.x, q.y, q.z);
    if (quat.norm() < 1e-12) {
      quat = Eigen::Quaterniond::Identity();
    } else {
      quat.normalize();
    }

    Mat4 T = Mat4::Identity();
    T.topLeftCorner<3, 3>() = quat.toRotationMatrix();
    T.topRightCorner<3, 1>() = Vec3(p.x, p.y, p.z);
    return T;
  }

  static geometry_msgs::Pose matToPose(const Mat4& T) {
    geometry_msgs::Pose pose;
    pose.position.x = T(0, 3);
    pose.position.y = T(1, 3);
    pose.position.z = T(2, 3);

    Eigen::Quaterniond quat(T.topLeftCorner<3, 3>());
    quat.normalize();
    pose.orientation.x = quat.x();
    pose.orientation.y = quat.y();
    pose.orientation.z = quat.z();
    pose.orientation.w = quat.w();
    return pose;
  }

  bool getNearestPoseLocked(double t, Mat4* pose) const {
    if (odom_buffer_.empty()) {
      return false;
    }

    double best_dt = std::numeric_limits<double>::infinity();
    bool found = false;
    for (const OdomItem& item : odom_buffer_) {
      const double dt = std::abs(item.t - t);
      if (dt < best_dt) {
        best_dt = dt;
        *pose = item.pose;
        found = true;
      }
    }
    return found;
  }

  bool getInterpolatedPoseLocked(double t, Mat4* pose) const {
    if (odom_buffer_.empty()) {
      return false;
    }

    if (odom_buffer_.size() == 1) {
      *pose = odom_buffer_.front().pose;
      return true;
    }

    int idx_right = -1;
    for (std::size_t i = 0; i < odom_buffer_.size(); ++i) {
      if (odom_buffer_[i].t >= t) {
        idx_right = static_cast<int>(i);
        break;
      }
    }

    if (idx_right == 0) {
      *pose = odom_buffer_.front().pose;
      return true;
    }

    if (idx_right < 0) {
      *pose = odom_buffer_.back().pose;
      return true;
    }

    const OdomItem& left = odom_buffer_[static_cast<std::size_t>(idx_right - 1)];
    const OdomItem& right = odom_buffer_[static_cast<std::size_t>(idx_right)];

    if (right.t <= left.t) {
      return getNearestPoseLocked(t, pose);
    }

    if ((right.t - left.t) > max_interp_gap_) {
      return getNearestPoseLocked(t, pose);
    }

    const double alpha = (t - left.t) / (right.t - left.t);
    *pose = interpolateTransform(left.pose, right.pose, alpha);
    return true;
  }

  bool getPoseForTimeLocked(double t, Mat4* pose) const {
    if (pose_mode_ == "nearest") {
      return getNearestPoseLocked(t, pose);
    }
    return getInterpolatedPoseLocked(t, pose);
  }

  void cbSmokeState(const std_msgs::String::ConstPtr& msg) {
    std::string state = msg->data;
    std::transform(state.begin(), state.end(), state.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    const bool is_smoke = (state == "smoke" || state == "true" || state == "1");

    // Serialize the sensor-mode transition with cbCloud(). In Garden mode,
    // the pre-handover LiDAR frames must never leak into the radar submap.
    std::lock_guard<std::mutex> lock(mutex_);
    const bool prev_is_smoke = smoke_state_is_smoke_.exchange(is_smoke);
    if (is_smoke && !prev_is_smoke) {
      smoke_state_enter_wall_sec_.store(ros::WallTime::now().toSec());
    } else if (!is_smoke) {
      smoke_state_enter_wall_sec_.store(-1.0);
    }

    if (accumulate_only_in_smoke_ && is_smoke != prev_is_smoke) {
      world_cloud_buffer_.clear();
      force_next_keyframe_ = true;
      // The observation geometry changes source, so the committed degeneracy
      // type must not be carried across the handover.
      degeneracy_stabilizer_.reset();
      ROS_WARN("Sensor handover detected (%s): cleared cloud buffer; radar accumulation starts from this frame.",
               is_smoke ? "LiDAR -> mmWave" : "mmWave -> LiDAR");
    }
  }

  std::vector<Vec3> filterPointsByLocalZ(const std::vector<Vec3>& points_world,
                                         const Mat4& anchor_pose) const {
    if (points_world.empty()) {
      return points_world;
    }

    const Mat4 anchor_inv = inverseTransform(anchor_pose);
    std::vector<Vec3> filtered;
    filtered.reserve(points_world.size());
    for (const Vec3& point_world : points_world) {
      const Vec3 point_local = transformPoint(point_world, anchor_inv);
      if (point_local.z() >= radar_local_z_min_ &&
          point_local.z() <= radar_local_z_max_) {
        filtered.push_back(point_world);
      }
    }
    return filtered;
  }

  std::vector<Vec3> denoiseMergedPoints(const std::vector<Vec3>& points_world) const {
    if (points_world.empty()) {
      return points_world;
    }

    if (denoise_require_smoke_ && !smoke_state_is_smoke_.load()) {
      return points_world;
    }

    if (denoise_require_smoke_) {
      const double enter_t = smoke_state_enter_wall_sec_.load();
      if (enter_t <= 0.0) {
        return points_world;
      }
      const double dt_smoke = ros::WallTime::now().toSec() - enter_t;
      if (dt_smoke < denoise_smoke_delay_sec_) {
        return points_world;
      }
    }

    PointCloudPtr cloud = toPclCloud(points_world);

    if (denoise_ror_enable_ &&
        denoise_ror_radius_ > 0.0 &&
        denoise_ror_min_neighbors_ > 0 &&
        cloud->size() >= static_cast<std::size_t>(denoise_ror_min_neighbors_ + 1)) {
      pcl::RadiusOutlierRemoval<PointT> ror;
      PointCloudPtr ror_filtered(new PointCloud());
      ror.setInputCloud(cloud);
      ror.setRadiusSearch(static_cast<float>(denoise_ror_radius_));
      ror.setMinNeighborsInRadius(denoise_ror_min_neighbors_);
      ror.filter(*ror_filtered);
      cloud = ror_filtered;
    }

    if (denoise_sor_enable_ &&
        denoise_sor_mean_k_ > 1 &&
        denoise_sor_stddev_mul_ > 0.0 &&
        cloud->size() >= static_cast<std::size_t>(denoise_sor_mean_k_)) {
      pcl::StatisticalOutlierRemoval<PointT> sor;
      PointCloudPtr sor_filtered(new PointCloud());
      sor.setInputCloud(cloud);
      sor.setMeanK(denoise_sor_mean_k_);
      sor.setStddevMulThresh(denoise_sor_stddev_mul_);
      sor.filter(*sor_filtered);
      cloud = sor_filtered;
    }

    return fromPclCloud(*cloud);
  }

  void predictCorrectedPose(const Mat4& current_pose,
                            Mat4* predicted_pose,
                            Mat4* predicted_delta,
                            bool* has_prediction) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!last_kf_valid_) {
      *predicted_pose = current_pose;
      *predicted_delta = Mat4::Identity();
      *has_prediction = false;
      return;
    }

    const Mat4 odom_rel = inverseTransform(last_kf_odom_pose_) * current_pose;
    *predicted_pose = last_kf_corrected_pose_ * odom_rel;
    *predicted_delta = *predicted_pose * inverseTransform(current_pose);
    *has_prediction = true;
  }

  void setLastKeyframePoses(const Mat4& odom_pose, const Mat4& corrected_pose) {
    std::lock_guard<std::mutex> lock(mutex_);
    last_kf_odom_pose_ = odom_pose;
    last_kf_corrected_pose_ = corrected_pose;
    last_kf_valid_ = true;
  }

  void publishCorrectedOdom(const Mat4& raw_pose,
                            const Mat4& corrected_pose,
                            const ros::Time& stamp,
                            const std::string& child_frame_id) {
    nav_msgs::Odometry odom_out;
    odom_out.header.stamp = stamp;
    odom_out.header.frame_id = world_frame_;
    odom_out.child_frame_id = child_frame_id;
    odom_out.pose.pose = matToPose(corrected_pose);
    pub_odom_correct_.publish(odom_out);

    geometry_msgs::PoseStamped raw_pose_stamped;
    raw_pose_stamped.header = odom_out.header;
    raw_pose_stamped.pose = matToPose(raw_pose);

    geometry_msgs::PoseStamped corrected_pose_stamped;
    corrected_pose_stamped.header = odom_out.header;
    corrected_pose_stamped.pose = odom_out.pose.pose;

    raw_path_.poses.push_back(raw_pose_stamped);
    corrected_path_.poses.push_back(corrected_pose_stamped);
    pub_raw_pose_incremental_.publish(raw_pose_stamped);
    pub_corrected_pose_incremental_.publish(corrected_pose_stamped);

    ++trajectory_pose_count_;
    if (trajectory_pose_count_ == 1U ||
        trajectory_pose_count_ % static_cast<std::size_t>(path_full_publish_every_n_) == 0U) {
      raw_path_.header.frame_id = world_frame_;
      raw_path_.header.stamp = stamp;
      corrected_path_.header.frame_id = world_frame_;
      corrected_path_.header.stamp = stamp;
      pub_raw_path_.publish(raw_path_);
      pub_path_.publish(corrected_path_);
    }
  }

  void cbOdom(const nav_msgs::OdometryConstPtr& msg) {
    const Mat4 T = poseToMat(*msg);
    const double t = msg->header.stamp.toSec();

    std::lock_guard<std::mutex> lock(mutex_);
    latest_child_frame_id_ =
        msg->child_frame_id.empty() ? body_frame_ : msg->child_frame_id;

    if (static_cast<int>(odom_buffer_.size()) >= max_odom_buffer_) {
      odom_buffer_.pop_front();
    }
    odom_buffer_.push_back({t, T});
  }

  void cbCloud(const sensor_msgs::PointCloud2ConstPtr& msg) {
    const std::vector<Vec3> local_points = pointCloudMsgToVec(*msg);
    if (local_points.empty()) {
      return;
    }

    const double t = msg->header.stamp.toSec();

    Mat4 T_world = Mat4::Identity();
    Mat4 current_pose = Mat4::Identity();
    std::string child_frame_id;
    bool is_keyframe = false;
    int frame_count = 0;
    int target_frame_count = 1;
    bool smoke_mode = false;
    const bool global_map_loaded = map_manager_.isLoaded();
    std::vector<Vec3> merged_points;

    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!getPoseForTimeLocked(t, &T_world)) {
        return;
      }

      // Relocalization: apply the initial world-to-map transform so the cloud,
      // submap crop and corrected pose are all expressed in the map frame.
      T_world = world_to_map_matrix_ * T_world;

      smoke_mode = smoke_state_is_smoke_.load();
      const bool accumulate_frames = !accumulate_only_in_smoke_ || smoke_mode;
      child_frame_id = latest_child_frame_id_;

      // Downsample each incoming mmWave frame before it enters the 30-frame
      // deque. This reduces both retained buffer memory and the cost of merging
      // the sliding window. LiDAR is a one-frame input and is downsampled after
      // the window is assembled, immediately before ICP.
      std::vector<Vec3> frame_points = local_points;
      const double frame_voxel_size = smoke_mode ? mmwave_frame_voxel_size_ : 0.0;
      if (frame_voxel_size > 0.0 && !frame_points.empty()) {
        frame_points = voxelDownsample(frame_points, frame_voxel_size);
      }
      const std::vector<Vec3> world_points = transformPoints(frame_points, T_world);

      // Garden mode: LiDAR is processed as a single scan. After the handover,
      // keep a true fixed-length mmWave sliding window: once it reaches
      // radar_submap_count_ frames, evict the oldest frame before appending
      // the newest one. Other launch configurations retain window_size_.
      const int active_buffer_limit =
          (accumulate_only_in_smoke_ && smoke_mode)
              ? std::max(radar_submap_count_, 1)
              : std::max(window_size_, 1);
      if (!accumulate_frames) {
        world_cloud_buffer_.clear();
      } else {
        while (static_cast<int>(world_cloud_buffer_.size()) >= active_buffer_limit) {
          world_cloud_buffer_.pop_front();
        }
      }
      world_cloud_buffer_.push_back({world_points, t, T_world});

      ++cloud_count_;
      current_pose = T_world;

      if (force_next_keyframe_) {
        is_keyframe = true;
        force_next_keyframe_ = false;
      } else if (!last_kf_valid_) {
        is_keyframe = true;
      } else {
        const Mat4 rel_pose = inverseTransform(last_kf_odom_pose_) * current_pose;
        const double dist = rel_pose.topRightCorner<3, 1>().norm();
        const double angle =
            so3Log(rel_pose.topLeftCorner<3, 3>()).norm() * 180.0 / M_PI;
        is_keyframe = (dist > kf_dist_thresh_ || angle > kf_angle_thresh_);
      }

      target_frame_count = accumulate_frames
          ? std::max(radar_submap_count_, 1)
          : 1;
      const int keep_count =
          std::min<int>(static_cast<int>(world_cloud_buffer_.size()),
                        target_frame_count);
      const int start_index =
          static_cast<int>(world_cloud_buffer_.size()) - keep_count;

      std::size_t total_points = 0;
      for (int i = start_index; i < static_cast<int>(world_cloud_buffer_.size()); ++i) {
        total_points += world_cloud_buffer_[static_cast<std::size_t>(i)].points.size();
      }

      merged_points.reserve(total_points);
      for (int i = start_index; i < static_cast<int>(world_cloud_buffer_.size()); ++i) {
        const std::vector<Vec3>& frame_points =
            world_cloud_buffer_[static_cast<std::size_t>(i)].points;
        merged_points.insert(merged_points.end(), frame_points.begin(), frame_points.end());
      }

      frame_count = keep_count;
    }

    const double merged_voxel_size =
        smoke_mode ? mmwave_voxel_size_ : lidar_voxel_size_;
    if (merged_voxel_size > 0.0 && !merged_points.empty()) {
      merged_points = voxelDownsample(merged_points, merged_voxel_size);
    }
    merged_points = filterPointsByLocalZ(merged_points, current_pose);
    merged_points = denoiseMergedPoints(merged_points);

    ROS_INFO_THROTTLE(2.0,
                      "RaLiLoc cloud buffer: sensor=%s frames=%d/%d frame_voxel=%.2fm merged_voxel=%.2fm merged_points=%zu",
                      smoke_mode ? "mmWave" : "LiDAR", frame_count,
                      target_frame_count,
                      smoke_mode ? mmwave_frame_voxel_size_ : 0.0,
                      merged_voxel_size, merged_points.size());

    pub_merged_.publish(vecToPointCloudMsg(merged_points, world_frame_, msg->header.stamp));

    if (!is_keyframe) {
      Mat4 corrected_pose = Mat4::Identity();
      Mat4 predicted_delta = Mat4::Identity();
      bool has_prediction = false;
      predictCorrectedPose(current_pose, &corrected_pose, &predicted_delta, &has_prediction);
      publishCorrectedOdom(current_pose, corrected_pose, msg->header.stamp, child_frame_id);
      return;
    }

    const int min_frames_for_icp =
        (accumulate_only_in_smoke_ && smoke_mode)
            ? std::max(radar_submap_count_, 1)
            : 1;
    if (icp_enable_ && global_map_loaded &&
        static_cast<int>(merged_points.size()) >= icp_min_points_ &&
        static_cast<int>(merged_points.size()) <= icp_max_points_ &&
        frame_count >= min_frames_for_icp) {
      const ros::WallTime crop_start = ros::WallTime::now();
      const std::vector<Vec3> submap_points =
          map_manager_.cropSubmap(current_pose, crop_range_);
      const double crop_time = (ros::WallTime::now() - crop_start).toSec();

      if (submap_points.size() >= 100) {
        const std::vector<Vec3> scan_points_for_icp = merged_points;

        PointCloudPtr submap_cloud = toPclCloud(submap_points);
        pcl::KdTreeFLANN<PointT> eval_tree;
        eval_tree.setInputCloud(submap_cloud);

    const std::vector<Vec3> matched_lidar_points =
        degeneracy_analyzer_.collectMatchedLidar(scan_points_for_icp, submap_points,
                                                 &eval_tree);
    const DegeneracyInfo raw_degeneracy_info = degeneracy_analyzer_.analyze(
        scan_points_for_icp, &current_pose, &matched_lidar_points);
    const DegeneracyInfo degeneracy_info =
        degeneracy_stabilizer_.stabilize(raw_degeneracy_info);
    // Per-keyframe (not throttled): type flapping between keyframes is what
    // makes the correction intermittent, so every keyframe must be visible.
    ROS_INFO("Degeneracy: type=%s (raw=%s) radar_pts=%d matched_lidar_pts=%d omega=%.2f "
             "ratio=%.2f ratio2d=%.2f axis=%.2f spread=%.1f",
             degeneracy_info.degen_type.c_str(),
             raw_degeneracy_info.degen_type.c_str(),
             degeneracy_info.num_points,
             degeneracy_info.num_lidar_points,
             degeneracy_info.fuse_radar_weight, degeneracy_info.ratio,
             degeneracy_info.ratio_2d, degeneracy_info.axis_ratio,
             degeneracy_info.spread);
    const double eval_max_dist =
      (degeneracy_info.degen_type == "normal")
        ? icp_eval_max_dist_normal_
        : icp_eval_max_dist_line_;

    Candidate odom_candidate;
        odom_candidate.label = "odom";
        odom_candidate.T_delta = Mat4::Identity();
        odom_candidate.pose = current_pose;
        odom_candidate.metrics =
      alignment_evaluator_.evaluate(scan_points_for_icp, submap_points, Mat4::Identity(),
                   &eval_tree, eval_max_dist);

        Candidate fallback_candidate = odom_candidate;
        Mat4 predicted_pose = current_pose;
        Mat4 init_T = Mat4::Identity();
        bool has_prediction = false;
        predictCorrectedPose(current_pose, &predicted_pose, &init_T, &has_prediction);
        if (has_prediction) {
          fallback_candidate.label = "predicted";
          fallback_candidate.T_delta = init_T;
          fallback_candidate.pose = predicted_pose;
          fallback_candidate.metrics =
        alignment_evaluator_.evaluate(scan_points_for_icp, submap_points, init_T,
                                       &eval_tree, eval_max_dist);
        } else {
          init_T = Mat4::Identity();
        }

        const ros::WallTime icp_start = ros::WallTime::now();
  Candidate selected_candidate = fallback_candidate;
  AlignmentMetrics icp_metrics = fallback_candidate.metrics;
  bool icp_attempted = false;
  bool icp_accepted = false;
  Mat4 T_delta_icp = Mat4::Identity();
  std::vector<Vec3> nonrigid_final_points_world;
  std::vector<Vec3> scan_downsampled_points_world;
        double update_trans = 0.0;
        double update_rot_deg = 0.0;

        if (!(degeneracy_info.is_degenerate &&
              degeneracy_info.degen_type == "point_like")) {
      const auto icp_result = optimization_pipeline_.runJointIcpOptimization(
        scan_points_for_icp, submap_points, init_T, init_T, current_pose,
        &eval_tree, degeneracy_info, eval_max_dist,
        &nonrigid_final_points_world,
        &scan_downsampled_points_world, alignment_evaluator_);
      icp_attempted = true;
      T_delta_icp = icp_result.first;
      icp_metrics = icp_result.second;

      if (publish_scan_downsampled_cloud_ && !scan_downsampled_points_world.empty()) {
        pub_scan_downsampled_.publish(
            vecToPointCloudMsg(scan_downsampled_points_world,
                               world_frame_, msg->header.stamp));
      }

      if (publish_nonrigid_final_cloud_ && !nonrigid_final_points_world.empty()) {
        pub_nonrigid_final_.publish(
            vecToPointCloudMsg(nonrigid_final_points_world,
                               world_frame_, msg->header.stamp));
      }

          const Mat4 pose_init = init_T * current_pose;
          const Mat4 pose_icp = T_delta_icp * current_pose;
          evaluatePoseError(pose_icp, pose_init, &update_trans, &update_rot_deg);

          if (candidate_evaluator_.passes(icp_metrics, update_trans, update_rot_deg)) {
            icp_accepted = true;
            selected_candidate.label = "icp";
            selected_candidate.T_delta = T_delta_icp;
            selected_candidate.pose = pose_icp;
            selected_candidate.metrics = icp_metrics;

            ROS_INFO("Accept ICP: update=%.3fm/%.3fdeg, match_ratio=%.3f, rmse=%.3f, pts=%d, ratio=%.3f, ratio2d=%.3f, axis_ratio=%.3f, degen=%s lidar_pts=%d omega=%.2f",
                     update_trans, update_rot_deg, icp_metrics.match_ratio,
                     icp_metrics.rmse, icp_metrics.num_matched,
                     degeneracy_info.ratio,
                     degeneracy_info.ratio_2d,
                     degeneracy_info.axis_ratio,
                     degeneracy_info.degen_type.c_str(),
                     degeneracy_info.num_lidar_points,
                     degeneracy_info.fuse_radar_weight);
          } else {
            ROS_WARN("Reject ICP: update=%.3fm/%.3fdeg, match_ratio=%.3f, rmse=%.3f, pts=%d, ratio=%.3f, ratio2d=%.3f, axis_ratio=%.3f, degen=%s lidar_pts=%d omega=%.2f",
                     update_trans, update_rot_deg, icp_metrics.match_ratio,
                     icp_metrics.rmse, icp_metrics.num_matched,
                     degeneracy_info.ratio,
                     degeneracy_info.ratio_2d,
                     degeneracy_info.axis_ratio,
                     degeneracy_info.degen_type.c_str(),
                     degeneracy_info.num_lidar_points,
                     degeneracy_info.fuse_radar_weight);
          }
        }


        // Perform a 1D search along Z after the ICP stage when an ICP update
        // was attempted; otherwise search around the original icp0 estimate.
  if (z_axis_correction_enable_ && icp_attempted) {
          const Candidate original_candidate = selected_candidate;
          const Mat4 center_T_delta =
              icp_accepted ? selected_candidate.T_delta : T_delta_icp;

          // Prefer nonrigid-corrected cloud for z-search evaluation when
          // pointwise correction is enabled and nonrigid output is available.
          bool use_nonrigid_for_z_search = false;
          const std::vector<Vec3>* z_search_scan_points = &scan_points_for_icp;
          Mat4 z_search_eval_base = Mat4::Identity();
          if (pointwise_correction_enable_ && !nonrigid_final_points_world.empty()) {
            use_nonrigid_for_z_search = true;
            z_search_scan_points = &nonrigid_final_points_world;
            z_search_eval_base = center_T_delta;
          }

          Mat4 eval_T_center = center_T_delta;
          if (use_nonrigid_for_z_search) {
            eval_T_center = Mat4::Identity();
          }
          const AlignmentMetrics center_metrics = alignment_evaluator_.evaluate(
              *z_search_scan_points, submap_points, eval_T_center,
              &eval_tree, eval_max_dist);

          double best_offset = 0.0;
          AlignmentMetrics best_metrics = center_metrics;
          Mat4 best_T_delta = center_T_delta;

          const double z_min = -1.0;
          const double z_max = 1.0;
          const double z_step = 0.1;

          for (double dz = z_min; dz <= z_max + 1e-9; dz += z_step) {
            if (std::abs(dz) < 1e-9) {
              continue;
            }

            Mat4 T_z = Mat4::Identity();
            T_z(2, 3) = dz;
            Mat4 T_delta_z = T_z * center_T_delta;

            Mat4 eval_T = T_delta_z;
            if (use_nonrigid_for_z_search) {
              eval_T = T_delta_z * inverseTransform(z_search_eval_base);
            }

            const AlignmentMetrics metrics_z =
                alignment_evaluator_.evaluate(*z_search_scan_points, submap_points,
                                         eval_T, &eval_tree, eval_max_dist);

            const bool better = candidate_evaluator_.better(metrics_z, best_metrics);
            if (better) {
              best_offset = dz;
              best_metrics = metrics_z;
              best_T_delta = T_delta_z;
            }
          }

          // Final gate: apply (T_delta_icp + z search) only if all thresholds pass.
          const Mat4 pose_init = init_T * current_pose;
          const Mat4 pose_best = best_T_delta * current_pose;
          double update_trans_best = 0.0;
          double update_rot_deg_best = 0.0;
          evaluatePoseError(pose_best, pose_init, &update_trans_best, &update_rot_deg_best);

          const bool pass_final_gate = candidate_evaluator_.passes(
              best_metrics, update_trans_best, update_rot_deg_best);

          if (pass_final_gate) {
            selected_candidate.label =
                icp_accepted ? original_candidate.label + "_z" : "icp_z";
            selected_candidate.T_delta = best_T_delta;
            selected_candidate.pose = pose_best;
            selected_candidate.metrics = best_metrics;
            ROS_INFO("Accept ICP+Z: dz=%.3f, update=%.3fm/%.3fdeg, match_ratio=%.3f, rmse=%.3f, pts=%d",
                     best_offset, update_trans_best, update_rot_deg_best,
                     best_metrics.match_ratio, best_metrics.rmse,
                     best_metrics.num_matched);
          } else {
            selected_candidate = original_candidate;
            ROS_WARN("Reject ICP+Z: dz=%.3f, update=%.3fm/%.3fdeg, match_ratio=%.3f, rmse=%.3f, pts=%d, rollback=%s",
                     best_offset, update_trans_best, update_rot_deg_best,
                     best_metrics.match_ratio, best_metrics.rmse,
                     best_metrics.num_matched,
                     original_candidate.label.c_str());
          }
        }

        
        const double icp_time = (ros::WallTime::now() - icp_start).toSec();
        (void)crop_time;
        (void)icp_time;

        const std::vector<Vec3> corrected_points =
      transformPoints(scan_points_for_icp, selected_candidate.T_delta);
        const Mat4 corrected_pose = selected_candidate.pose;
        setLastKeyframePoses(current_pose, corrected_pose);

        pub_merged_correct_.publish(
            vecToPointCloudMsg(corrected_points, world_frame_, msg->header.stamp));
        publishCorrectedOdom(current_pose, corrected_pose, msg->header.stamp, child_frame_id);
        pub_submap_.publish(
            vecToPointCloudMsg(submap_points, world_frame_, msg->header.stamp));
      } else {
        ROS_WARN_THROTTLE(2.0, "Submap too small, skip ICP");
        Mat4 corrected_pose = Mat4::Identity();
        Mat4 predicted_delta = Mat4::Identity();
        bool has_prediction = false;
        predictCorrectedPose(current_pose, &corrected_pose, &predicted_delta, &has_prediction);
        setLastKeyframePoses(current_pose, corrected_pose);
        publishCorrectedOdom(current_pose, corrected_pose, msg->header.stamp, child_frame_id);
      }
      return;
    }

    Mat4 corrected_pose = Mat4::Identity();
    Mat4 predicted_delta = Mat4::Identity();
    bool has_prediction = false;
    predictCorrectedPose(current_pose, &corrected_pose, &predicted_delta, &has_prediction);
    setLastKeyframePoses(current_pose, corrected_pose);
    publishCorrectedOdom(current_pose, corrected_pose, msg->header.stamp, child_frame_id);
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;

  ros::Subscriber odom_sub_;
  ros::Subscriber cloud_sub_;
  ros::Subscriber smoke_state_sub_;

  ros::Publisher pub_merged_;
  ros::Publisher pub_merged_correct_;
  ros::Publisher pub_odom_correct_;
  ros::Publisher pub_submap_;
  ros::Publisher pub_nonrigid_final_;
  ros::Publisher pub_scan_downsampled_;
  ros::Publisher pub_path_;
  ros::Publisher pub_raw_path_;
  ros::Publisher pub_raw_pose_incremental_;
  ros::Publisher pub_corrected_pose_incremental_;

  mutable std::mutex mutex_;
  std::deque<OdomItem> odom_buffer_;
  std::deque<CloudFrame> world_cloud_buffer_;
  std::string latest_child_frame_id_;

  int cloud_count_ = 0;
  raliloc2::MapManager map_manager_;
  raliloc2::DegeneracyAnalyzer degeneracy_analyzer_;
  raliloc2::DegeneracyTypeStabilizer degeneracy_stabilizer_;
  raliloc2::AlignmentEvaluator alignment_evaluator_;
  raliloc2::IcpOptimizationPipeline optimization_pipeline_;
  raliloc2::CandidateEvaluator candidate_evaluator_;
  std::atomic<bool> shutdown_called_{false};

  bool last_kf_valid_ = false;
  Mat4 last_kf_odom_pose_;
  Mat4 last_kf_corrected_pose_;

  nav_msgs::Path raw_path_;
  nav_msgs::Path corrected_path_;
  std::size_t trajectory_pose_count_ = 0U;

  std::string odom_topic_;
  std::string cloud_topic_;
  std::string map_topic_;

  std::string pub_topic_;
  std::string pub_correct_topic_;
  std::string pub_odom_correct_topic_;
  std::string pub_submap_topic_;
  std::string pub_nonrigid_final_topic_;
  std::string pub_scan_downsampled_topic_;
  std::string pub_path_topic_;
  std::string pub_raw_path_topic_;
  std::string pub_raw_pose_topic_;
  std::string pub_corrected_pose_topic_;

  std::string world_frame_;
  std::string body_frame_;
  std::string pose_mode_;
  std::string smoke_state_topic_ = "/smoke_state";
  Mat4 world_to_map_matrix_ = Mat4::Identity();  // aligns world frame to map frame

  int window_size_ = 10000;
  int max_odom_buffer_ = 20000;
  int icp_min_points_ = 30;
  int icp_max_points_ = 5000;
  int icp_eval_max_points_ = 1200;
  int icp_feature_sample_max_points_ = 1500;
  int map_fine_voxel_low_count_ = 50000;
  int map_fine_voxel_high_count_ = 150000;
  int radar_submap_count_ = 20;
  int path_full_publish_every_n_ = 10;
  int icp_accept_min_matched_ = 200;

  double max_interp_gap_ = 0.2;
  double voxel_size_ = 0.0;  // legacy fallback for sensor-specific voxel sizes
  double lidar_voxel_size_ = 0.0;
  double mmwave_frame_voxel_size_ = 0.0;
  double mmwave_voxel_size_ = 0.0;
  double radar_local_z_min_ = -3.0;
  double radar_local_z_max_ = 3.0;
  double crop_range_ = 15.0;
  double map_fine_voxel_small_ = 0.2;
  double map_fine_voxel_mid_ = 0.4;
  double map_fine_voxel_large_ = 0.6;
  bool denoise_ror_enable_ = true;
  double denoise_ror_radius_ = 0.6;
  int denoise_ror_min_neighbors_ = 4;
  bool denoise_sor_enable_ = true;
  int denoise_sor_mean_k_ = 20;
  double denoise_sor_stddev_mul_ = 1.0;
  bool denoise_require_smoke_ = true;
  double denoise_smoke_delay_sec_ = 5.0;
  bool publish_nonrigid_final_cloud_ = true;
  bool publish_scan_downsampled_cloud_ = true;
  bool z_axis_correction_enable_ = true;
  bool pointwise_correction_enable_ = true;
  int pointwise_correction_k_ = 5;
  double pointwise_correction_sigma_ = 0.5;
  double pointwise_correction_step_ = 0.3;
  double pointwise_correction_stop_avg_disp_thresh_ = 0.05;
  int icp_iters_per_correction_ = 5;  // ICP iterations between pointwise corrections
  bool radar_covariance_enable_ = true;
  int radar_covariance_neighbors_ = 20;
  double radar_covariance_initial_confidence_ = 0.05;
  double radar_covariance_growth_rate_ = 0.25;
  double radar_covariance_min_quality_ = 0.10;
  double radar_covariance_min_stability_ = 0.25;
  double radar_covariance_stability_shape_scale_ = 0.25;
  double radar_covariance_stability_scale_scale_ = 0.50;
  bool radar_source_planarity_gate_enable_ = true;
  int radar_source_planarity_neighbors_ = 10;
  double radar_source_planarity_min_initial_ = 0.10;
  double radar_source_planarity_min_final_ = 0.30;
  double icp_eval_max_dist_normal_ = 0.1;
  double icp_eval_max_dist_line_ = 0.2;
  double icp_accept_max_rmse_ = 0.3;
  double icp_accept_min_match_ratio_ = 0.5;
  double icp_update_trans_limit_ = 2.0;
  double icp_update_rotdeg_limit_ = 10.0;
  double icp_degenerate_ratio_thresh_ = 2.0;
  double icp_degenerate_ratio_thresh_2d_ = 2.0;
  double icp_min_spread_ = 15.0;
  double icp_axis_ratio_thresh_ = 5.0;
  // Radar-LiDAR fused degeneracy covariance (RaLiLoc2 Eq.14-18).
  bool degeneracy_fuse_lidar_enable_ = true;
  double degeneracy_fuse_radar_weight_ = 0.6;
  double degeneracy_fuse_match_radius_ = 0.8;
  int degeneracy_fuse_match_neighbors_ = 5;
  int degeneracy_fuse_min_lidar_points_ = 30;
  int degeneracy_fuse_max_lidar_points_ = 4000;
  // Degeneracy-type hysteresis (anti-flapping of the correction subspace).
  bool degeneracy_hysteresis_enable_ = true;
  double degeneracy_hysteresis_enter_scale_ = 1.2;
  double degeneracy_hysteresis_exit_scale_ = 0.8;
  double degeneracy_hysteresis_axis_enter_scale_ = 1.2;
  double degeneracy_hysteresis_axis_exit_scale_ = 0.8;
  double kf_dist_thresh_ = 1.0;
  double kf_angle_thresh_ = 10.0;
  double map_reload_interval_ = 10.0;
  double map_reload_timeout_ = 5.0;

  bool icp_enable_ = true;
  bool map_reload_enable_ = true;
  bool map_reload_once_ = false;
  bool accumulate_only_in_smoke_ = false;
  bool force_next_keyframe_ = false;
  std::atomic<bool> smoke_state_is_smoke_{false};
  std::atomic<double> smoke_state_enter_wall_sec_{-1.0};
};

}  // namespace

int runWorldFrameCloudMergerICP(int argc, char** argv) {
  ros::init(argc, argv, "world_frame_cloud_merger_icp");
  WorldFrameCloudMergerICP node;

  ros::spin();
  node.shutdown();
  return 0;
}
