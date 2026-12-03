#include "raliloc2/robust_point_to_plane_icp.h"

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <Eigen/QR>
#include <cmath>
#include <limits>
#include <ros/ros.h>

namespace raliloc2 {
namespace {

constexpr double kGncMuMin = 1e-6;
constexpr double kGncMuMax = 1e6;
constexpr double kCovarianceScaleUpdateRate = 0.5;
constexpr double kCovarianceShapeDriftTrigger = 0.08;
constexpr double kRobustWeightShiftTrigger = 0.12;
constexpr double kMuAdaptationBlend = 0.25;
constexpr double kMuSearchHalfRange = 2.0;
constexpr int kMuSearchSteps = 25;
constexpr double kMuContinuityRegularizer = 0.05;
constexpr double kResidualEpsilon = 1e-9;

double gncTlsWeight(double residual, double mu) {
  if (!std::isfinite(residual) || residual < 0.0 ||
      !std::isfinite(mu) || mu <= 0.0) {
    return 0.0;
  }
  const double th1 = (mu + 1.0) / mu;
  const double th2 = mu / (mu + 1.0);
  if (residual <= th2) {
    return 1.0;
  }
  if (residual < th1) {
    return clampValue(std::sqrt(mu * (mu + 1.0) / residual) - mu,
                      0.0, 1.0);
  }
  return 0.0;
}

double medianValue(std::vector<double> values) {
  if (values.empty()) {
    return 0.0;
  }
  std::sort(values.begin(), values.end());
  const std::size_t middle = values.size() / 2;
  if (values.size() % 2 == 0) {
    return 0.5 * (values[middle - 1] + values[middle]);
  }
  return values[middle];
}

bool invertRegularizedCovariance(const Mat3& covariance, Mat3* inverse) {
  if (inverse == nullptr || !covariance.allFinite()) {
    return false;
  }
  const Mat3 symmetric = 0.5 * (covariance + covariance.transpose());
  const Eigen::SelfAdjointEigenSolver<Mat3> solver(symmetric);
  if (solver.info() != Eigen::Success) {
    return false;
  }
  const Vec3 eigenvalues = solver.eigenvalues();
  const double max_eigenvalue = eigenvalues.maxCoeff();
  if (!std::isfinite(max_eigenvalue) || max_eigenvalue <= 1e-10) {
    return false;
  }

  const double eigenvalue_floor =
      std::max(1e-8, max_eigenvalue * 1e-4);
  Vec3 inverse_eigenvalues;
  for (int k = 0; k < 3; ++k) {
    inverse_eigenvalues(k) =
        1.0 / std::max(eigenvalues(k), eigenvalue_floor);
  }
  *inverse = solver.eigenvectors() * inverse_eigenvalues.asDiagonal() *
             solver.eigenvectors().transpose();
  return inverse->allFinite();
}

bool sourceCovarianceSnapshotChanged(
    const Mat3Vector& current_covariances,
    const std::vector<double>& current_confidence,
    const IcpCarryState* carry_state) {
  if (carry_state == nullptr ||
      !carry_state->source_covariance_snapshot_valid ||
      carry_state->source_covariance_snapshot.size() !=
          current_covariances.size() ||
      carry_state->source_covariance_confidence_snapshot.size() !=
          current_confidence.size()) {
    return false;
  }

  for (std::size_t i = 0; i < current_covariances.size(); ++i) {
    const Mat3& current = current_covariances[i];
    const Mat3& previous = carry_state->source_covariance_snapshot[i];
    if (!current.allFinite() || !previous.allFinite()) {
      return true;
    }
    const double current_confidence_value = current_confidence[i];
    const double previous_confidence_value =
        carry_state->source_covariance_confidence_snapshot[i];
    if (!std::isfinite(current_confidence_value) ||
        !std::isfinite(previous_confidence_value)) {
      return true;
    }
    const double relative_change =
        (current - previous).norm() /
        std::max(previous.norm(), 1e-8);
    const double confidence_change =
        std::abs(current_confidence_value - previous_confidence_value);
    if (relative_change > 1e-6 || confidence_change > 1e-6) {
      return true;
    }
  }
  return false;
}

struct CovarianceRobustAdaptation {
  bool evaluated = false;
  bool mu_adjusted = false;
  double log_scale_shift = 0.0;
  double shape_drift = 0.0;
  double weight_shift = 0.0;
  double old_mu = 0.0;
  double new_mu = 0.0;
  double residual_scale = 1.0;
};

CovarianceRobustAdaptation adaptGncStateForCovariance(
    const std::vector<double>& old_residuals,
    const std::vector<double>& new_residuals,
    double old_mu,
    double mu_progress,
    double old_residual_scale,
    double* new_mu,
    double* new_residual_scale) {
  CovarianceRobustAdaptation stats;
  stats.old_mu = old_mu;
  stats.new_mu = old_mu;
  stats.residual_scale = old_residual_scale;
  if (new_mu == nullptr || new_residual_scale == nullptr ||
      old_residuals.size() != new_residuals.size() ||
      old_residuals.size() < 30 || old_mu <= 0.0 ||
      !std::isfinite(old_mu)) {
    return stats;
  }

  std::vector<double> valid_old_residuals;
  std::vector<double> valid_new_residuals;
  std::vector<double> log_ratios;
  valid_old_residuals.reserve(old_residuals.size());
  valid_new_residuals.reserve(new_residuals.size());
  log_ratios.reserve(old_residuals.size());
  for (std::size_t i = 0; i < old_residuals.size(); ++i) {
    if (!std::isfinite(old_residuals[i]) ||
        !std::isfinite(new_residuals[i]) ||
        old_residuals[i] < 0.0 || new_residuals[i] < 0.0) {
      continue;
    }
    valid_old_residuals.push_back(old_residuals[i]);
    valid_new_residuals.push_back(new_residuals[i]);
    log_ratios.push_back(
        std::log((new_residuals[i] + kResidualEpsilon) /
                 (old_residuals[i] + kResidualEpsilon)));
  }
  if (log_ratios.size() < 30) {
    return stats;
  }

  const double median_log_ratio = medianValue(log_ratios);
  std::vector<double> absolute_deviations;
  absolute_deviations.reserve(log_ratios.size());
  for (double value : log_ratios) {
    absolute_deviations.push_back(std::abs(value - median_log_ratio));
  }
  const double shape_drift =
      1.4826 * medianValue(absolute_deviations);

  // The median log-ratio captures a common residual-scale shift. Apply only
  // half of it per covariance generation to avoid reacting to one noisy update.
  const double max_log_scale_shift = std::log(4.0);
  const double bounded_log_shift =
      clampValue(median_log_ratio, -max_log_scale_shift,
                 max_log_scale_shift);
  const double safe_old_scale =
      clampValue(old_residual_scale, 1e-3, 1e3);
  const double updated_scale = clampValue(
      safe_old_scale *
          std::exp(kCovarianceScaleUpdateRate * bounded_log_shift),
      1e-3, 1e3);

  std::vector<double> old_weights;
  old_weights.reserve(valid_old_residuals.size());
  double squared_weight_shift = 0.0;
  const std::size_t weight_count = valid_old_residuals.size();
  for (std::size_t i = 0; i < weight_count; ++i) {
    const double old_normalized =
        valid_old_residuals[i] / safe_old_scale;
    const double new_normalized =
        valid_new_residuals[i] / updated_scale;
    const double old_weight = gncTlsWeight(old_normalized, old_mu);
    const double new_weight =
        gncTlsWeight(new_normalized, old_mu);
    old_weights.push_back(old_weight);
    const double difference = new_weight - old_weight;
    squared_weight_shift += difference * difference;
  }
  if (weight_count < 30) {
    return stats;
  }

  const double weight_shift =
      std::sqrt(squared_weight_shift /
                static_cast<double>(weight_count));

  stats.evaluated = true;
  stats.log_scale_shift = median_log_ratio;
  stats.shape_drift = shape_drift;
  stats.weight_shift = weight_shift;
  stats.residual_scale = updated_scale;

  double adapted_mu = old_mu;
  // A large covariance change alone is not a reason to relax the robust
  // kernel. Adapt mu only when the non-uniform residual change also causes a
  // material change in the robust weights after global scale compensation.
  if (shape_drift >= kCovarianceShapeDriftTrigger &&
      weight_shift >= kRobustWeightShiftTrigger) {
    const double log_half_range = std::log(kMuSearchHalfRange);
    const double log_old_mu = std::log(old_mu);
    double best_cost = std::numeric_limits<double>::infinity();
    double best_mu = old_mu;

    for (int step = 0; step < kMuSearchSteps; ++step) {
      const double fraction =
          static_cast<double>(step) /
          static_cast<double>(kMuSearchSteps - 1);
      const double candidate_mu = std::exp(
          log_old_mu + (2.0 * fraction - 1.0) * log_half_range);
      double weight_cost = 0.0;
      for (std::size_t i = 0; i < weight_count; ++i) {
        const double candidate_weight = gncTlsWeight(
            valid_new_residuals[i] / updated_scale, candidate_mu);
        const double difference = candidate_weight - old_weights[i];
        weight_cost += difference * difference;
      }
      weight_cost /= static_cast<double>(weight_count);
      const double continuity_cost =
          kMuContinuityRegularizer *
          std::pow(std::log(candidate_mu / old_mu), 2.0);
      const double total_cost = weight_cost + continuity_cost;
      if (total_cost < best_cost) {
        best_cost = total_cost;
        best_mu = candidate_mu;
      }
    }

    // Blend in log-space: keep most of the previous state and apply only a
    // bounded correction toward the best continuity-preserving candidate.
    adapted_mu = std::exp(
        (1.0 - kMuAdaptationBlend) * std::log(old_mu) +
        kMuAdaptationBlend * std::log(best_mu));
    if (mu_progress > 0.0 && std::isfinite(mu_progress)) {
      adapted_mu = clampValue(
          adapted_mu,
          std::max(kGncMuMin, mu_progress * 0.25),
          std::min(kGncMuMax, mu_progress * 4.0));
    }
    stats.mu_adjusted =
        std::abs(std::log(adapted_mu / old_mu)) > 1e-4;
  }

  *new_mu = clampValue(adapted_mu, kGncMuMin, kGncMuMax);
  *new_residual_scale = updated_scale;
  stats.new_mu = *new_mu;
  return stats;
}

}  // namespace

Mat4 solveMapICP(const std::vector<Vec3>& scan_points,
                 const std::vector<Vec3>& map_points,
                 const std::vector<Vec3>& map_normals,
                 const std::vector<double>& map_planarity,
                 const Mat3Vector& map_covariances,
                 const Mat3Vector& source_covariances,
                 const std::vector<double>& source_covariance_confidence,
                 const std::vector<std::uint8_t>& source_match_mask,
                 const Mat4& init_T,
                 const Mat4& prior_T,
                 int max_iter,
                 double max_corr_dist,
                 double w_xy_init,
                 double w_yaw_init,
                 double w_rp_init,
                 double decay_factor,
                 bool optimize_5dof,
                 const std::string& degen_type,
                 const Vec2* non_degen_dir,
                 pcl::KdTreeFLANN<PointT>* map_tree,
                 IcpCarryState* carry_state) {
  if (scan_points.empty() || map_points.empty() ||
      map_normals.size() != map_points.size() ||
      map_planarity.size() != map_points.size() ||
      map_covariances.size() != map_points.size()) {
    return init_T;
  }

  // The map normals are retained in the interface for compatibility with the
  // existing map-statistics pipeline. The new distribution residual uses the
  // target LiDAR covariance matrices directly.
  (void)map_normals;

  constexpr int kTargetNeighbors = 5;

  Mat4 T = init_T;
  pcl::KdTreeFLANN<PointT> local_tree;
  PointCloudPtr local_map_cloud;
  if (map_tree == nullptr) {
    local_map_cloud = toPclCloud(map_points);
    local_tree.setInputCloud(local_map_cloud);
    map_tree = &local_tree;
  }

  const int iter_offset = (carry_state != nullptr)
                              ? std::max(carry_state->iter_count, 0)
                              : 0;
  double mu = (carry_state != nullptr) ? carry_state->mu : -1.0;
  double mu_progress =
      (carry_state != nullptr) ? carry_state->mu_progress : -1.0;
  double residual_scale =
      (carry_state != nullptr) ? carry_state->residual_scale : 1.0;
  if (!std::isfinite(residual_scale) || residual_scale <= 0.0) {
    residual_scale = 1.0;
  }
  if (mu <= 0.0 && mu_progress > 0.0) {
    mu = mu_progress;
  }
  const bool has_historical_gnc_state =
      std::isfinite(mu) && mu > 0.0 &&
      std::isfinite(mu_progress) && mu_progress > 0.0;
  if (carry_state != nullptr) {
    carry_state->converged = false;
    carry_state->covariance_state_adapted = false;
    carry_state->last_covariance_log_scale_shift = 0.0;
    carry_state->last_covariance_shape_drift = 0.0;
    carry_state->last_robust_weight_shift = 0.0;
    carry_state->last_mu_adjustment = 0.0;
  }
  constexpr double div_factor = 1.4;
  int iter_used = 0;

  const bool source_match_mask_available =
      source_match_mask.size() == scan_points.size();
  const bool source_covariance_available =
      source_covariances.size() == scan_points.size() &&
      source_covariance_confidence.size() == scan_points.size();
  const bool has_previous_covariance_snapshot =
      carry_state != nullptr && source_covariance_available &&
      carry_state->source_covariance_snapshot_valid &&
      carry_state->source_covariance_snapshot.size() == scan_points.size() &&
      carry_state->source_covariance_confidence_snapshot.size() ==
          scan_points.size();
  const bool covariance_generation_changed =
      has_previous_covariance_snapshot &&
      sourceCovarianceSnapshotChanged(source_covariances,
                                      source_covariance_confidence,
                                      carry_state);
  bool covariance_transition_evaluated = false;

  std::vector<int> nn_indices(kTargetNeighbors);
  std::vector<float> nn_sq_dists(kTargetNeighbors);

  for (int it = 0; it < max_iter; ++it) {
    const std::vector<Vec3> src_tf = transformPoints(scan_points, T);
    const Mat3 source_rotation = T.topLeftCorner<3, 3>();

    std::vector<Vec3> x_valid;
    std::vector<Vec3> d_valid;
    Mat3Vector covariance_inv_valid;
    std::vector<double> mahalanobis_valid;
    std::vector<double> pw_valid;
    std::vector<double> previous_covariance_residuals;
    std::vector<double> current_covariance_residuals;
    x_valid.reserve(src_tf.size());
    d_valid.reserve(src_tf.size());
    covariance_inv_valid.reserve(src_tf.size());
    mahalanobis_valid.reserve(src_tf.size());
    pw_valid.reserve(src_tf.size());

    const double max_corr_dist_sq = max_corr_dist * max_corr_dist;

    for (std::size_t source_index = 0; source_index < src_tf.size();
         ++source_index) {
      // The source mask is regenerated by the pipeline every ICP call.
      // A false entry only skips this iteration; the point is retained.
      if (source_match_mask_available &&
          source_match_mask[source_index] == 0U) {
        continue;
      }
      const Vec3& point = src_tf[source_index];
      const PointT query = toPclPoint(point);
      const int found = map_tree->nearestKSearch(
          query, kTargetNeighbors, nn_indices, nn_sq_dists);
      if (found != kTargetNeighbors) {
        continue;
      }

      // Preserve the original ICP correspondence gate: the nearest target
      // point must remain inside max_corr_dist. The other four points are the
      // additional nearest target distributions used for aggregation.
      if (static_cast<double>(nn_sq_dists[0]) >= max_corr_dist_sq) {
        continue;
      }

      // VGICP-style five-neighbor sum aggregation. Keep the target-only
      // covariance separately so the previous source covariance can be
      // evaluated on this exact same residual and correspondence set.
      Vec3 aggregated_residual = Vec3::Zero();
      Mat3 aggregated_target_covariance = Mat3::Zero();
      Mat3 aggregated_covariance = Mat3::Zero();
      double planarity_sum = 0.0;
      bool valid_neighbors = true;

      for (int j = 0; j < kTargetNeighbors; ++j) {
        const std::size_t idx =
            static_cast<std::size_t>(nn_indices[static_cast<std::size_t>(j)]);
        if (idx >= map_points.size() || !map_covariances[idx].allFinite()) {
          valid_neighbors = false;
          break;
        }

        aggregated_residual += map_points[idx] - point;
        aggregated_target_covariance += map_covariances[idx];
        planarity_sum += map_planarity[idx];
      }
      aggregated_covariance = aggregated_target_covariance;

      // Add the radar source distribution once for each of the five target
      // distributions, matching the existing sum-form covariance model.
      // Source covariance/confidence are frozen during one ICP call.
      if (valid_neighbors && source_covariance_available) {
        const double source_confidence = clampValue(
            source_covariance_confidence[source_index], 0.0, 1.0);
        const Mat3& source_covariance = source_covariances[source_index];
        if (source_confidence > 0.0 && source_covariance.allFinite()) {
          const Mat3 source_covariance_world =
              source_rotation * source_covariance * source_rotation.transpose();
          aggregated_covariance.noalias() +=
              static_cast<double>(kTargetNeighbors) * source_confidence *
              source_covariance_world;
        }
      }

      if (!valid_neighbors || !aggregated_residual.allFinite() ||
          !aggregated_covariance.allFinite()) {
        continue;
      }

      aggregated_covariance =
          0.5 * (aggregated_covariance + aggregated_covariance.transpose());

      Mat3 covariance_inverse;
      if (!invertRegularizedCovariance(aggregated_covariance,
                                       &covariance_inverse)) {
        continue;
      }

      const double mahalanobis_sq =
          aggregated_residual.dot(covariance_inverse * aggregated_residual);
      if (!std::isfinite(mahalanobis_sq) || mahalanobis_sq < -1e-9) {
        continue;
      }

      // Re-evaluate the previous source covariance on the same current
      // residual, pose and map neighbors. This isolates the effect of the
      // covariance update from geometric/pose changes.
      if (covariance_generation_changed) {
        const Mat3& previous_source_covariance =
            carry_state->source_covariance_snapshot[source_index];
        const double previous_confidence = clampValue(
            carry_state->source_covariance_confidence_snapshot[source_index],
            0.0, 1.0);
        Mat3 previous_aggregated_covariance =
            aggregated_target_covariance;
        if (previous_confidence > 0.0 &&
            previous_source_covariance.allFinite()) {
          const Mat3 previous_source_world =
              source_rotation * previous_source_covariance *
              source_rotation.transpose();
          previous_aggregated_covariance.noalias() +=
              static_cast<double>(kTargetNeighbors) * previous_confidence *
              previous_source_world;
        }
        Mat3 previous_covariance_inverse;
        if (invertRegularizedCovariance(previous_aggregated_covariance,
                                        &previous_covariance_inverse)) {
          const double previous_mahalanobis_sq =
              aggregated_residual.dot(previous_covariance_inverse *
                                      aggregated_residual);
          if (std::isfinite(previous_mahalanobis_sq) &&
              previous_mahalanobis_sq >= -1e-9) {
            previous_covariance_residuals.push_back(
                std::max(0.0, previous_mahalanobis_sq));
            current_covariance_residuals.push_back(
                std::max(0.0, mahalanobis_sq));
          }
        }
      }

      x_valid.push_back(point);
      d_valid.push_back(aggregated_residual);
      covariance_inv_valid.push_back(covariance_inverse);
      mahalanobis_valid.push_back(std::max(0.0, mahalanobis_sq));
      pw_valid.push_back(planarity_sum /
                         static_cast<double>(kTargetNeighbors));
    }

    if (x_valid.size() < 30) {
      break;
    }

    const int n = static_cast<int>(x_valid.size());
    Eigen::VectorXd residuals(n);
    Eigen::VectorXd pw(n);
    for (int i = 0; i < n; ++i) {
      const std::size_t idx = static_cast<std::size_t>(i);
      residuals(i) = mahalanobis_valid[idx];
      pw(i) = pw_valid[idx];
    }

    // Keep the existing robust reweighting rule. Its input is now the
    // dimensionless squared Mahalanobis residual instead of scalar point-plane
    // residual squared divided by a distance threshold.
    // Initialize the historical GNC schedule only once. Later covariance
    // generations adapt the effective mu without resetting this progress.
    Eigen::VectorXd normalized_residuals = residuals / residual_scale;
    const double max_residual =
        normalized_residuals.size() > 0
            ? normalized_residuals.maxCoeff()
            : 0.0;

    if (mu <= 0.0) {
      const double val = 5.0 * max_residual - 1.0;
      mu = val > 0.0 ? std::max(1.0 / val, kGncMuMin) : kGncMuMin;
    }
    if (mu_progress <= 0.0) {
      mu_progress = mu;
    }

    if (has_historical_gnc_state &&
        covariance_generation_changed &&
        !covariance_transition_evaluated &&
        previous_covariance_residuals.size() >= 30 &&
        previous_covariance_residuals.size() ==
            current_covariance_residuals.size()) {
      const double mu_before_adaptation = mu;
      const double scale_before_adaptation = residual_scale;
      const CovarianceRobustAdaptation adaptation =
          adaptGncStateForCovariance(
              previous_covariance_residuals,
              current_covariance_residuals,
              mu, mu_progress, residual_scale, &mu, &residual_scale);
      if (adaptation.evaluated) {
        covariance_transition_evaluated = true;
        if (carry_state != nullptr) {
          carry_state->covariance_generation += 1;
          carry_state->last_covariance_log_scale_shift =
              adaptation.log_scale_shift;
          carry_state->last_covariance_shape_drift =
              adaptation.shape_drift;
          carry_state->last_robust_weight_shift =
              adaptation.weight_shift;
          carry_state->last_mu_adjustment =
              mu - mu_before_adaptation;
          carry_state->covariance_state_adapted =
              adaptation.mu_adjusted ||
              std::abs(residual_scale - scale_before_adaptation) > 1e-6;
        }
      }
    }

    normalized_residuals = residuals / residual_scale;
    Eigen::VectorXd w_r = Eigen::VectorXd::Zero(n);
    for (int i = 0; i < n; ++i) {
      w_r(i) = gncTlsWeight(normalized_residuals(i), mu);
    }

    // Preserve the previous map-planarity reliability weighting, aggregated
    // over the same five target map points.
    const Eigen::VectorXd w_p = pw.unaryExpr(
        [](double v) { return clampValue(v, 0.05, 1.0); });
    const Eigen::VectorXd w_data = w_r.cwiseProduct(w_p);
    const double n_weight = std::max(w_data.sum(), 1.0);

    const int total_it = iter_offset + it;
    const double weight_decay =
        std::pow(decay_factor, static_cast<double>(total_it));

    // Build the 6-DoF data Hessian and gradient from the 3D aggregated
    // Mahalanobis residuals. For d_i = sum_j(b_ij - x_i), x_i = T a_i,
    // the left-perturbation Jacobian is [5*skew(x_i), -5*I].
    Eigen::Matrix<double, 6, 6> H_data_full =
        Eigen::Matrix<double, 6, 6>::Zero();
    Vec6 g_data_full = Vec6::Zero();

    for (int i = 0; i < n; ++i) {
      const std::size_t idx = static_cast<std::size_t>(i);
      Eigen::Matrix<double, 3, 6> J =
          Eigen::Matrix<double, 3, 6>::Zero();
      J.block<3, 3>(0, 0) =
          static_cast<double>(kTargetNeighbors) * skew(x_valid[idx]);
      J.block<3, 3>(0, 3) =
          -static_cast<double>(kTargetNeighbors) * Mat3::Identity();

      const Mat3& information = covariance_inv_valid[idx];
      const double weight = w_data(i);
      H_data_full.noalias() +=
          weight * J.transpose() * information * J;
      g_data_full.noalias() -=
          weight * J.transpose() * information * d_valid[idx];
    }
    H_data_full =
        0.5 * (H_data_full + H_data_full.transpose());

    Vec6 dx = Vec6::Zero();
    double norm_trans = 0.0;
    double norm_rot = 0.0;

    if (degen_type == "line_like" && non_degen_dir != nullptr) {
      const double vx = non_degen_dir->x();
      const double vy = non_degen_dir->y();

      Eigen::Matrix<double, 6, 2> basis =
          Eigen::Matrix<double, 6, 2>::Zero();
      basis(2, 0) = 1.0;
      basis(3, 1) = vx;
      basis(4, 1) = vy;

      const Eigen::Matrix2d H_data =
          basis.transpose() * H_data_full * basis;
      const Eigen::Vector2d g_data =
          basis.transpose() * g_data_full;

      const Vec6 prior_error_full = se3Log(T * inverseTransform(prior_T));
      Eigen::Vector2d prior_error;
      prior_error << prior_error_full(2),
          prior_error_full(3) * vx + prior_error_full(4) * vy;

      Eigen::Matrix2d lambda = Eigen::Matrix2d::Zero();
      lambda(0, 0) = w_yaw_init * weight_decay * n_weight;
      lambda(1, 1) = w_xy_init * weight_decay * n_weight;

      const Eigen::Matrix2d H =
          H_data + lambda + 1e-6 * Eigen::Matrix2d::Identity();
      const Eigen::Vector2d g = g_data - lambda * prior_error;

      Eigen::VectorXd dx_degen_dyn;
      solveLinearSystem(H, g, &dx_degen_dyn);
      const Eigen::Vector2d dx_degen = dx_degen_dyn;

      dx(2) = dx_degen(0);
      dx(3) = vx * dx_degen(1);
      dx(4) = vy * dx_degen(1);

      norm_trans = std::abs(dx_degen(1));
      norm_rot = std::abs(dx_degen(0));
    } else if (optimize_5dof) {
      const Eigen::Matrix<double, 5, 5> H_data =
          H_data_full.block<5, 5>(0, 0);
      const Eigen::Matrix<double, 5, 1> g_data =
          g_data_full.head<5>();

      const Vec6 prior_error_full = se3Log(T * inverseTransform(prior_T));
      Eigen::VectorXd prior_error(5);
      prior_error << prior_error_full(0), prior_error_full(1),
          prior_error_full(2), prior_error_full(3), prior_error_full(4);

      Eigen::Matrix<double, 5, 5> lambda =
          Eigen::Matrix<double, 5, 5>::Zero();
      lambda(0, 0) = w_rp_init * weight_decay * n_weight;
      lambda(1, 1) = w_rp_init * weight_decay * n_weight;
      lambda(2, 2) = w_yaw_init * weight_decay * n_weight;
      lambda(3, 3) = w_xy_init * weight_decay * n_weight;
      lambda(4, 4) = w_xy_init * weight_decay * n_weight;

      const Eigen::Matrix<double, 5, 5> H =
          H_data + lambda +
          1e-6 * Eigen::Matrix<double, 5, 5>::Identity();
      const Eigen::Matrix<double, 5, 1> g =
          g_data - lambda * prior_error;

      Eigen::VectorXd dx_5d_dyn;
      solveLinearSystem(H, g, &dx_5d_dyn);
      dx.head<5>() = dx_5d_dyn.head<5>();
      dx(5) = 0.0;

      norm_trans = dx.segment<2>(3).norm();
      norm_rot = dx.head<3>().norm();
    } else {
      const Eigen::Matrix3d H_data =
          H_data_full.block<3, 3>(2, 2);
      const Eigen::Vector3d g_data =
          g_data_full.segment<3>(2);

      const Vec6 prior_error_full = se3Log(T * inverseTransform(prior_T));
      Eigen::Vector3d prior_error;
      prior_error << prior_error_full(2), prior_error_full(3),
          prior_error_full(4);

      Eigen::Matrix3d lambda = Eigen::Matrix3d::Zero();
      lambda(0, 0) = w_yaw_init * weight_decay * n_weight;
      lambda(1, 1) = w_xy_init * weight_decay * n_weight;
      lambda(2, 2) = w_xy_init * weight_decay * n_weight;

      const Eigen::Matrix3d H =
          H_data + lambda + 1e-6 * Eigen::Matrix3d::Identity();
      const Eigen::Vector3d g = g_data - lambda * prior_error;

      Eigen::VectorXd dx_2d_dyn;
      solveLinearSystem(H, g, &dx_2d_dyn);
      const Eigen::Vector3d dx_2d = dx_2d_dyn;

      dx(2) = dx_2d(0);
      dx(3) = dx_2d(1);
      dx(4) = dx_2d(2);

      norm_trans = dx_2d.tail<2>().norm();
      norm_rot = std::abs(dx_2d(0));
    }

    T = se3Exp(dx) * T;
    // Keep the historical continuation schedule monotonic. The effective mu
    // follows the same GNC growth factor, while covariance transitions may
    // apply a bounded, continuity-preserving correction between ICP calls.
    mu *= div_factor;
    mu_progress *= div_factor;
    ++iter_used;

    if (norm_trans < 1e-4 && norm_rot < 1e-4 && mu > 10.0) {
      if (carry_state != nullptr) {
        carry_state->converged = true;
      }
      break;
    }
  }

  if (carry_state != nullptr) {
    carry_state->mu = mu;
    carry_state->mu_progress = mu_progress;
    carry_state->residual_scale = residual_scale;
    carry_state->iter_count = iter_offset + iter_used;

    // Save the current source-covariance generation only after a paired
    // transition could be evaluated. If too few correspondences were valid,
    // retain the previous snapshot and retry the comparison next ICP call.
    if (source_covariance_available &&
        (!has_historical_gnc_state ||
         !has_previous_covariance_snapshot ||
         !covariance_generation_changed ||
         covariance_transition_evaluated)) {
      carry_state->source_covariance_snapshot = source_covariances;
      carry_state->source_covariance_confidence_snapshot =
          source_covariance_confidence;
      carry_state->source_covariance_snapshot_valid = true;
    } else if (!source_covariance_available) {
      carry_state->source_covariance_snapshot.clear();
      carry_state->source_covariance_confidence_snapshot.clear();
      carry_state->source_covariance_snapshot_valid = false;
    }
  }

  return T;
}

}  // namespace raliloc2
