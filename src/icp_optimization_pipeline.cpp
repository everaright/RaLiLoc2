#include "raliloc2/icp_optimization_pipeline.h"
#include <ros/ros.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numeric>
namespace raliloc2 {
namespace {

struct SourcePlanarityGateStats {
  std::size_t valid_points = 0;
  std::size_t admitted_points = 0;
  double mean_planarity = 0.0;
  double mean_threshold = 0.0;
  double mean_covariance_confidence = 0.0;
};

std::vector<std::uint8_t> buildSourcePlanarityMask(
    const std::vector<Vec3>& scan_points,
    const std::vector<double>& covariance_confidence,
    const IcpOptimizationConfig& config,
    SourcePlanarityGateStats* stats) {
  if (stats != nullptr) {
    *stats = SourcePlanarityGateStats();
  }
  if (!config.radar_source_planarity_gate_enabled) {
    return {};
  }

  std::vector<double> source_planarity;
  estimateLocalPlanarity(scan_points, config.radar_source_planarity_neighbors,
                         &source_planarity);
  std::vector<std::uint8_t> mask(scan_points.size(), 0U);

  const double initial_threshold =
      clampValue(config.radar_source_planarity_min_initial, 0.0, 1.0);
  const double final_threshold =
      clampValue(config.radar_source_planarity_min_final,
                 initial_threshold, 1.0);
  const bool confidence_available =
      covariance_confidence.size() == scan_points.size();

  double planarity_sum = 0.0;
  double threshold_sum = 0.0;
  double confidence_sum = 0.0;
  std::size_t valid_count = 0;
  std::size_t admitted_count = 0;

  for (std::size_t i = 0; i < scan_points.size(); ++i) {
    const double planarity = source_planarity[i];
    if (!std::isfinite(planarity) || planarity < 0.0) {
      continue;
    }

    const double confidence = confidence_available
        ? clampValue(covariance_confidence[i], 0.0, 1.0)
        : 0.0;
    const double threshold =
        initial_threshold + (final_threshold - initial_threshold) * confidence;

    ++valid_count;
    planarity_sum += planarity;
    threshold_sum += threshold;
    confidence_sum += confidence;
    if (planarity >= threshold) {
      mask[i] = 1U;
      ++admitted_count;
    }
  }

  if (stats != nullptr) {
    stats->valid_points = valid_count;
    stats->admitted_points = admitted_count;
    if (valid_count > 0) {
      const double denom = static_cast<double>(valid_count);
      stats->mean_planarity = planarity_sum / denom;
      stats->mean_threshold = threshold_sum / denom;
      stats->mean_covariance_confidence = confidence_sum / denom;
    }
  }
  return mask;
}

struct RadarCovarianceUpdateStats {
  double mean_confidence = 0.0;
  double mean_quality = 0.0;
  double mean_stability = 0.0;
  std::size_t updated_points = 0;
};

double covarianceStability(const Mat3& previous,
                           const Mat3& current,
                           double shape_scale,
                           double scale_scale) {
  const double previous_trace = previous.trace();
  const double current_trace = current.trace();
  if (!previous.allFinite() || !current.allFinite() ||
      previous_trace <= 1e-10 || current_trace <= 1e-10) {
    return 0.0;
  }

  // Compare normalized shape (orientation + eigenvalue proportions) and
  // absolute spread independently.
  const Mat3 previous_shape = previous / previous_trace;
  const Mat3 current_shape = current / current_trace;
  const double shape_delta =
      (current_shape - previous_shape).norm() / std::sqrt(2.0);
  const double scale_delta =
      std::abs(std::log((current_trace + 1e-12) /
                        (previous_trace + 1e-12)));

  const double safe_shape_scale = std::max(shape_scale, 1e-3);
  const double safe_scale_scale = std::max(scale_scale, 1e-3);
  const double shape_stability =
      std::exp(-shape_delta / safe_shape_scale);
  const double scale_stability =
      std::exp(-scale_delta / safe_scale_scale);
  return clampValue(shape_stability * scale_stability, 0.0, 1.0);
}

void initializeRadarCovarianceState(
    const std::vector<Vec3>& scan_points,
    const IcpOptimizationConfig& config,
    Mat3Vector* active_covariances,
    Mat3Vector* latest_estimates,
    std::vector<double>* confidence,
    std::vector<double>* quality) {
  if (active_covariances == nullptr || latest_estimates == nullptr ||
      confidence == nullptr || quality == nullptr) {
    return;
  }
  if (!config.radar_covariance_enabled) {
    active_covariances->clear();
    latest_estimates->clear();
    confidence->clear();
    quality->clear();
    return;
  }

  estimateLocalCovariances(scan_points, config.radar_covariance_neighbors,
                           active_covariances, quality);
  *latest_estimates = *active_covariances;
  confidence->assign(scan_points.size(), 0.0);
  for (std::size_t i = 0; i < scan_points.size(); ++i) {
    if (quality->at(i) >= config.radar_covariance_min_quality &&
        active_covariances->at(i).allFinite() &&
        active_covariances->at(i).trace() > 1e-10) {
      confidence->at(i) = clampValue(
          config.radar_covariance_initial_confidence * quality->at(i),
          0.0, 1.0);
    }
  }
}

RadarCovarianceUpdateStats refreshRadarCovarianceState(
    const std::vector<Vec3>& corrected_scan_points,
    const IcpOptimizationConfig& config,
    Mat3Vector* active_covariances,
    Mat3Vector* latest_estimates,
    std::vector<double>* confidence,
    std::vector<double>* latest_quality) {
  RadarCovarianceUpdateStats stats;
  if (!config.radar_covariance_enabled || active_covariances == nullptr ||
      latest_estimates == nullptr || confidence == nullptr ||
      latest_quality == nullptr ||
      active_covariances->size() != corrected_scan_points.size() ||
      latest_estimates->size() != corrected_scan_points.size() ||
      confidence->size() != corrected_scan_points.size() ||
      latest_quality->size() != corrected_scan_points.size()) {
    return stats;
  }

  Mat3Vector new_estimates;
  std::vector<double> new_quality;
  estimateLocalCovariances(corrected_scan_points,
                           config.radar_covariance_neighbors,
                           &new_estimates, &new_quality);

  double confidence_sum = 0.0;
  double quality_sum = 0.0;
  double stability_sum = 0.0;
  std::size_t accepted_count = 0;
  std::size_t stability_count = 0;

  for (std::size_t i = 0; i < corrected_scan_points.size(); ++i) {
    const double old_confidence =
        clampValue(confidence->at(i), 0.0, 1.0);
    const double current_quality = new_quality[i];

    if (current_quality < config.radar_covariance_min_quality ||
        !new_estimates[i].allFinite() ||
        new_estimates[i].trace() <= 1e-10) {
      confidence_sum += old_confidence;
      continue;
    }

    const bool previous_estimate_valid =
        latest_estimates->at(i).allFinite() &&
        latest_estimates->at(i).trace() > 1e-10 &&
        latest_quality->at(i) >= config.radar_covariance_min_quality;

    double updated_confidence = old_confidence;
    if (previous_estimate_valid) {
      const double stability = covarianceStability(
          latest_estimates->at(i), new_estimates[i],
          config.radar_covariance_stability_shape_scale,
          config.radar_covariance_stability_scale_scale);
      const double reliability =
          clampValue(std::min(latest_quality->at(i), current_quality) *
                         stability,
                     0.0, 1.0);

      // Keep the active covariance unchanged when a new estimate changes
      // abruptly. The candidate estimate is still retained for the next
      // generation's stability comparison.
      if (stability >= config.radar_covariance_min_stability) {
        active_covariances->at(i) = new_estimates[i];
        updated_confidence = clampValue(
            old_confidence + config.radar_covariance_growth_rate *
                                 reliability * (1.0 - old_confidence),
            old_confidence, 1.0);
        ++accepted_count;
      }
      stability_sum += stability;
      ++stability_count;
    } else {
      // First valid estimate: use it conservatively until a later correction
      // generation confirms its stability.
      active_covariances->at(i) = new_estimates[i];
      updated_confidence = std::max(
          old_confidence,
          config.radar_covariance_initial_confidence * current_quality);
      ++accepted_count;
    }

    latest_estimates->at(i) = new_estimates[i];
    latest_quality->at(i) = current_quality;
    confidence->at(i) = updated_confidence;
    confidence_sum += updated_confidence;
    quality_sum += current_quality;
  }

  const double total = static_cast<double>(
      std::max<std::size_t>(1, corrected_scan_points.size()));
  stats.mean_confidence = confidence_sum / total;
  stats.mean_quality = quality_sum / total;
  stats.mean_stability = stability_count > 0
      ? stability_sum / static_cast<double>(stability_count)
      : 0.0;
  stats.updated_points = accepted_count;
  return stats;
}

}  // namespace

double IcpOptimizationPipeline::selectMapFineVoxelSize(std::size_t submap_point_count) const {
    if (submap_point_count <
        static_cast<std::size_t>(config_.map_fine_voxel_low_count)) {
      return config_.map_fine_voxel_small;
    }
    if (submap_point_count <
        static_cast<std::size_t>(config_.map_fine_voxel_high_count)) {
      return config_.map_fine_voxel_mid;
    }
    return config_.map_fine_voxel_large;
  }


std::pair<Mat4, AlignmentMetrics> IcpOptimizationPipeline::runJointIcpOptimization(
      const std::vector<Vec3>& scan_points,
      const std::vector<Vec3>& map_points,
      const Mat4& init_T,
      const Mat4& prior_T,
      const Mat4& anchor_pose,
      pcl::KdTreeFLANN<PointT>* eval_tree,
    const DegeneracyInfo& degeneracy_info,
    double eval_max_dist,
    std::vector<Vec3>* nonrigid_final_points_world,
    std::vector<Vec3>* scan_downsampled_points_world,
    const AlignmentEvaluator& evaluator) const {
    if (scan_points.size() < 10 || map_points.size() < 30) {
      return {init_T, AlignmentMetrics()};
    }

    const Mat4 anchor_inv = inverseTransform(anchor_pose);
    const std::vector<Vec3> scan_points_local = transformPoints(scan_points, anchor_inv);

    const Mat4 init_pose = init_T * anchor_pose;
    const Mat4 prior_pose = prior_T * anchor_pose;

    const std::vector<Vec3> map_ds_c = voxelDownsample(map_points, 0.8);
    const std::vector<Vec3> scan_ds_c = voxelDownsample(scan_points_local, 0.8);
    PointCloudPtr map_cloud_c = toPclCloud(map_ds_c);
    pcl::KdTreeFLANN<PointT> map_tree_c;
    map_tree_c.setInputCloud(map_cloud_c);
    std::vector<Vec3> map_normals_c;
    std::vector<double> map_planarity_c;
    Mat3Vector map_covariances_c;
    raliloc2::estimateNormalsAndPlanarity(map_ds_c, 1.5, 10, 50,
                                &map_normals_c, &map_planarity_c,
                                &map_covariances_c, map_cloud_c, &map_tree_c);

    const Vec2* non_degen_dir_ptr =
        degeneracy_info.degen_type == "line_like" ? &degeneracy_info.non_degen_dir : nullptr;

  const Mat4 T_opt_pose_coarse = runAlternatingIcpStage(
    scan_ds_c, map_ds_c, map_normals_c, map_planarity_c, map_covariances_c,
    init_pose, prior_pose, 30, 2.5, 15.0, 3.0, 50.0, 0.9, false,
    degeneracy_info.degen_type, non_degen_dir_ptr,
    false, nullptr, &map_tree_c);

    const double map_fine_voxel_size = selectMapFineVoxelSize(map_points.size());
    const std::vector<Vec3> map_ds_f =
        voxelDownsample(map_points, map_fine_voxel_size);
    const std::vector<Vec3> scan_ds_f = voxelDownsample(scan_points_local, 0.2);
    PointCloudPtr map_cloud_f = toPclCloud(map_ds_f);
    pcl::KdTreeFLANN<PointT> map_tree_f;
    map_tree_f.setInputCloud(map_cloud_f);
    if (scan_downsampled_points_world != nullptr) {
      *scan_downsampled_points_world = transformPoints(scan_ds_f, anchor_pose);
    }
    std::vector<Vec3> map_normals_f;
    std::vector<double> map_planarity_f;
    Mat3Vector map_covariances_f;
    raliloc2::estimateNormalsAndPlanarity(map_ds_f, 1.0, 10, 50,
                                &map_normals_f, &map_planarity_f,
                                &map_covariances_f, map_cloud_f, &map_tree_f);

  const Mat4 T_opt_pose_fine = runAlternatingIcpStage(
    scan_ds_f, map_ds_f, map_normals_f, map_planarity_f, map_covariances_f,
    T_opt_pose_coarse, prior_pose, 50, 1.5, 8.0, 1.0, 20.0, 0.85, false,
    degeneracy_info.degen_type, non_degen_dir_ptr,
    true, nonrigid_final_points_world, &map_tree_f);

    const Mat4 T_delta_opt = T_opt_pose_fine * inverseTransform(anchor_pose);

    AlignmentMetrics metrics;
    if (config_.pointwise.enabled && nonrigid_final_points_world != nullptr &&
        !nonrigid_final_points_world->empty()) {
      metrics = evaluator.evaluate(*nonrigid_final_points_world, map_points,
                                         Mat4::Identity(), eval_tree,
                                         eval_max_dist);
    } else {
      metrics = evaluator.evaluate(scan_points, map_points, T_delta_opt,
                                         eval_tree, eval_max_dist);
    }
    return {T_delta_opt, metrics};
  }


Mat4 IcpOptimizationPipeline::runAlternatingIcpStage(
      const std::vector<Vec3>& scan_points_local,
      const std::vector<Vec3>& map_points,
      const std::vector<Vec3>& map_normals,
      const std::vector<double>& map_planarity,
      const Mat3Vector& map_covariances,
      const Mat4& init_pose,
      const Mat4& prior_pose,
      int max_iter,
      double max_corr_dist,
      double w_xy_init,
      double w_yaw_init,
      double w_rp_init,
      double decay_factor,
      bool optimize_5dof,
      const std::string& degen_type,
  const Vec2* non_degen_dir,
  bool enable_alternating_correction,
  std::vector<Vec3>* nonrigid_final_points_world,
  pcl::KdTreeFLANN<PointT>* shared_map_tree = nullptr) const {
    if (max_iter <= 0) {
      return init_pose;
    }

    PointCloudPtr local_map_cloud;
    pcl::KdTreeFLANN<PointT> local_map_tree;
    pcl::KdTreeFLANN<PointT>* map_tree = shared_map_tree;
    if (map_tree == nullptr) {
      local_map_cloud = toPclCloud(map_points);
      local_map_tree.setInputCloud(local_map_cloud);
      map_tree = &local_map_tree;
    }

    if (!enable_alternating_correction || !config_.pointwise.enabled) {
      const Mat3Vector no_source_covariances;
      const std::vector<double> no_source_confidence;
      const std::vector<std::uint8_t> no_source_match_mask;
      const Mat4 pose_rigid = raliloc2::solveMapICP(scan_points_local, map_points, map_normals,
                                          map_planarity, map_covariances,
                                          no_source_covariances, no_source_confidence,
                                          no_source_match_mask,
                                          init_pose, prior_pose,
                                          max_iter, max_corr_dist, w_xy_init,
                                          w_yaw_init, w_rp_init, decay_factor,
                                          optimize_5dof, degen_type, non_degen_dir,
                                          map_tree, nullptr);
      if (nonrigid_final_points_world != nullptr) {
        *nonrigid_final_points_world = transformPoints(scan_points_local, pose_rigid);
      }
      return pose_rigid;
    }

    Mat4 pose_est = init_pose;
    std::vector<Vec3> scan_dynamic = scan_points_local;
    Mat3Vector radar_covariances;
    Mat3Vector radar_covariance_latest_estimates;
    std::vector<double> radar_covariance_confidence;
    std::vector<double> radar_covariance_quality;
    initializeRadarCovarianceState(
        scan_dynamic, config_, &radar_covariances,
        &radar_covariance_latest_estimates,
        &radar_covariance_confidence, &radar_covariance_quality);
    // Source geometry is unchanged by rigid ICP updates. Compute its gate once
    // and refresh it only after pointwise correction modifies scan_dynamic.
    std::vector<std::uint8_t> source_match_mask =
        buildSourcePlanarityMask(scan_dynamic,
                                 radar_covariance_confidence,
                                 config_, nullptr);
    bool correction_active = true;
    raliloc2::IcpCarryState icp_carry_state;

    for (int it = 0; it < max_iter; ++it) {
      // 1. Perform ICP iteration
      pose_est = raliloc2::solveMapICP(scan_dynamic, map_points, map_normals, map_planarity,
                             map_covariances, radar_covariances,
                             radar_covariance_confidence, source_match_mask,
                             pose_est, prior_pose, 1, max_corr_dist,
                             w_xy_init, w_yaw_init, w_rp_init, decay_factor,
                             optimize_5dof, degen_type, non_degen_dir,
                             map_tree,
                             &icp_carry_state);

      // If solve reaches convergence criterion, stop the whole alternating
      // matching stage and proceed to metrics check in upper pipeline.
      if (icp_carry_state.converged) {
        break;
      }

      // 2. Check if we should do pointwise correction (every N ICP iterations)
      const bool should_correct = correction_active && 
                                  ((it + 1) % config_.icp_iters_per_correction == 0) &&
                                  (it + 1 < max_iter);

      if (!should_correct) {
        continue;
      }

      // 3. Perform pointwise correction
      const std::vector<Vec3> scan_world = transformPoints(scan_dynamic, pose_est);
      const std::vector<Vec3> corrected_world =
          pointwiseCorrectMergedPoints(scan_world, map_points, degen_type,
                         non_degen_dir, map_tree, config_.pointwise);

      const std::size_t compare_size = std::min(scan_world.size(), corrected_world.size());
      double avg_disp = 0.0;
      Vec3 avg_disp_vec = Vec3::Zero();
      double avg_yaw_rad = 0.0;
      if (compare_size > 0) {
        Vec3 weighted_disp_vec_sum = Vec3::Zero();
        double weighted_yaw_sum = 0.0;
        double weight_sum = 0.0;
        const Vec3 odom_center = pose_est.topRightCorner<3, 1>();
        const double dist_scale = std::max(3.0 * max_corr_dist, 1e-3);

        for (std::size_t i = 0; i < compare_size; ++i) {
          const Vec3 disp_vec = corrected_world[i] - scan_world[i];
          avg_disp += disp_vec.norm();

          // Distance-based weighting: points nearer to current odometry
          // center contribute more, farther points contribute less.
          const double dist_to_odom = (scan_world[i] - odom_center).norm();
          const double ratio = dist_to_odom / dist_scale;
          const double weight = 1.0 / (1.0 + ratio * ratio);

          weighted_disp_vec_sum += weight * disp_vec;
          weight_sum += weight;

          // Estimate yaw angle change from point correction
          // Vector from odom center to point before correction
          const Vec3 vec_before = scan_world[i] - odom_center;
          // Vector from odom center to point after correction
          const Vec3 vec_after = corrected_world[i] - odom_center;

          // Only compute yaw if both vectors have sufficient length in XY plane
          const double len_before_xy = std::sqrt(vec_before.x() * vec_before.x() + 
                                                 vec_before.y() * vec_before.y());
          const double len_after_xy = std::sqrt(vec_after.x() * vec_after.x() + 
                                               vec_after.y() * vec_after.y());

          if (len_before_xy > 1e-6 && len_after_xy > 1e-6) {
            const double angle_before = std::atan2(vec_before.y(), vec_before.x());
            const double angle_after = std::atan2(vec_after.y(), vec_after.x());
            double yaw_change = angle_after - angle_before;

            // Normalize yaw_change to [-pi, pi]
            while (yaw_change > M_PI) yaw_change -= 2.0 * M_PI;
            while (yaw_change < -M_PI) yaw_change += 2.0 * M_PI;

            weighted_yaw_sum += weight * yaw_change;
          }
        }

        avg_disp /= static_cast<double>(compare_size);
        if (weight_sum > 1e-9) {
          avg_disp_vec = weighted_disp_vec_sum / weight_sum;
          avg_yaw_rad = weighted_yaw_sum / weight_sum;
        }

        // Lock z-axis: never apply z displacement from pointwise correction
        avg_disp_vec.z() = 0.0;

        // If linear degeneracy: remove displacement along non-degenerate direction
        if (degen_type == "line_like" && non_degen_dir != nullptr) {
          // Remove the component along non-degenerate direction
          const Vec2 disp_xy(avg_disp_vec.x(), avg_disp_vec.y());
          const double proj_on_non_degen = disp_xy.dot(*non_degen_dir);
          const Vec2 rejected_disp = disp_xy - proj_on_non_degen * (*non_degen_dir);
          avg_disp_vec.x() = rejected_disp.x();
          avg_disp_vec.y() = rejected_disp.y();
          // Also disable yaw in linear degeneracy
          avg_yaw_rad = 0.0;
        }

        // Displacement operator: apply weighted average displacement and yaw
        // rotation from pointwise correction to odometry pose.
        const Vec3 odom_disp = avg_disp_vec;
        pose_est.topRightCorner<3, 1>() += odom_disp;

        // Apply yaw rotation via matrix update
        if (std::abs(avg_yaw_rad) > 1e-6) {
          const double cos_y = std::cos(avg_yaw_rad);
          const double sin_y = std::sin(avg_yaw_rad);
          Mat3 R_yaw = Mat3::Identity();
          R_yaw(0, 0) = cos_y;
          R_yaw(0, 1) = -sin_y;
          R_yaw(1, 0) = sin_y;
          R_yaw(1, 1) = cos_y;
          pose_est.topLeftCorner<3, 3>() = pose_est.topLeftCorner<3, 3>() * R_yaw;
        }



        const Mat4 pose_inv = inverseTransform(pose_est);
        scan_dynamic = transformPoints(corrected_world, pose_inv);

        if (config_.radar_covariance_enabled) {
          refreshRadarCovarianceState(
              scan_dynamic, config_, &radar_covariances,
              &radar_covariance_latest_estimates,
              &radar_covariance_confidence, &radar_covariance_quality);
        }

        // Pointwise correction changed source geometry (and may have changed
        // covariance confidence), so only now is a new planarity mask needed.
        source_match_mask = buildSourcePlanarityMask(
            scan_dynamic, radar_covariance_confidence, config_, nullptr);

        if (avg_disp < config_.pointwise_stop_avg_disp_thresh) {
          correction_active = false;
        }
      }
    }


    if (nonrigid_final_points_world != nullptr) {
      *nonrigid_final_points_world = transformPoints(scan_dynamic, pose_est);
    }

    return pose_est;
  }


} // namespace raliloc2
