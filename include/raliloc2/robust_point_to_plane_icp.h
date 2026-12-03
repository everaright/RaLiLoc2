#pragma once
#include <cstdint>
#include "raliloc2/raliloc2_common.h"

namespace raliloc2 {

struct IcpCarryState {
  // Effective GNC-TLS parameter used by the current robust weighting step.
  double mu = -1.0;

  // Monotonic historical continuation state. This is never reduced when the
  // effective mu is adapted to a newly accepted source-covariance generation.
  double mu_progress = -1.0;

  // Multiplicative scale of squared Mahalanobis residuals. It is updated
  // smoothly from paired old/new covariance evaluations.
  double residual_scale = 1.0;

  int iter_count = 0;
  bool converged = false;

  // Source-covariance snapshot from the previous ICP call. The same scan-point
  // indices are retained through pointwise correction, allowing covariance
  // changes to be isolated while evaluating the same current geometry.
  Mat3Vector source_covariance_snapshot;
  std::vector<double> source_covariance_confidence_snapshot;
  bool source_covariance_snapshot_valid = false;

  // Diagnostics for the most recently evaluated covariance transition.
  double last_covariance_log_scale_shift = 0.0;
  double last_covariance_shape_drift = 0.0;
  double last_robust_weight_shift = 0.0;
  double last_mu_adjustment = 0.0;
  int covariance_generation = 0;
  bool covariance_state_adapted = false;
};

Mat4 solveMapICP(
    const std::vector<Vec3>& scan_points,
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
    IcpCarryState* carry_state);

}  // namespace raliloc2
