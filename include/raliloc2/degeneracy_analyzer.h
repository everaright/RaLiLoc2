#pragma once
#include "raliloc2/raliloc2_common.h"
namespace raliloc2 {

// Degeneracy analysis over a radar-LiDAR fused covariance (RaLiLoc2 Eq.14-18).
//
//   C_f^3D = omega * C_r^3D + (1 - omega) * C_l^3D
//   C_f^2D = omega * C_r^2D + (1 - omega) * C_l^2D
//
// C_r is the accumulated mmWave (radar) cloud covariance, C_l the covariance of
// the LiDAR points that the radar points matched to (nearest LiDAR neighbours
// within fuse_match_radius). Only the anisotropy ratios rho_3D / rho_2D and the
// axis-linearity score rho_axis are taken from the fused covariance; the point
// count and the spatial spread gates keep using the radar cloud itself, because
// they answer "is there enough radar support at all".
struct DegeneracyConfig {
  int feature_sample_max_points = 1500;
  double ratio_thresh_3d = 2.0;
  double ratio_thresh_2d = 2.0;
  double min_spread = 15.0;
  double axis_ratio_thresh = 5.0;

  // ---- radar-LiDAR fused covariance ----
  bool fuse_lidar_enable = true;
  // omega in Eq.14: weight of the radar covariance. omega = 1 -> radar only.
  // Default 0.6 trusts the mmWave cloud a bit more than the LiDAR structure;
  // the paper uses 0.3 (LiDAR dominant) for its cleaner mapping LiDAR.
  double fuse_radar_weight = 0.6;
  // Radius gate for "the LiDAR point this radar point matched to".
  double fuse_match_radius = 0.8;
  // How many LiDAR neighbours are collected per (sampled) radar point.
  int fuse_match_neighbors = 5;
  // Below this many matched LiDAR points the fusion is skipped (radar only).
  int fuse_min_lidar_points = 30;
  // Upper bound on the collected LiDAR points (evenly sampled above it).
  int fuse_max_lidar_points = 4000;
};

class DegeneracyAnalyzer {
 public:
  explicit DegeneracyAnalyzer(const DegeneracyConfig& config = DegeneracyConfig())
      : config_(config) {}
  void setConfig(const DegeneracyConfig& config) { config_ = config; }
  const DegeneracyConfig& config() const { return config_; }

  // points: accumulated radar cloud (world frame).
  // anchor_pose: analysis frame; both clouds are transformed into it.
  // lidar_points: matched LiDAR points (world frame), may be null.
  DegeneracyInfo analyze(const std::vector<Vec3>& points,
                         const Mat4* anchor_pose = nullptr,
                         const std::vector<Vec3>* lidar_points = nullptr) const;

  // Collect the LiDAR points that the radar points matched to: for each
  // (sampled) radar point take its K nearest LiDAR points whose distance is
  // within fuse_match_radius, de-duplicated and capped at fuse_max_lidar_points.
  // Returns an empty vector when fusion is disabled.
  std::vector<Vec3> collectMatchedLidar(const std::vector<Vec3>& radar_points,
                                        const std::vector<Vec3>& lidar_map_points,
                                        pcl::KdTreeFLANN<PointT>* map_tree = nullptr) const;

 private:
  DegeneracyConfig config_;
};

// ---------------------------------------------------------------------------
// Hysteresis on the degeneracy type.
//
// The raw classifier is a threshold comparison on rho_3D / rho_2D / rho_axis.
// Those ratios are noisy across keyframes, so a frame sitting near a threshold
// flips the type, and the type is not a cosmetic label: it decides whether ICP
// runs at all (point_like), how many DoF it has (line_like freezes the lateral
// translation) and which eval distance is used. A flip therefore makes the
// correction intermittent, and the deferred correction is released in one step
// when the type comes back -- the "sudden big jump".
//
// Entering a degenerate state needs the base threshold scaled by enter_scale,
// leaving it needs exit_scale (< enter_scale). Expressing the band as a scale
// of the raw thresholds keeps one source of truth, so a profile with very
// different base values (indoor rho ~ 2, outdoor rho ~ 100) still gets a
// proportional band. Same idea for the line_like <-> point_like axis test.
//
// "Physical" point_like cases (too few points / spread below min_spread) bypass
// the ratio logic entirely.
struct DegeneracyHysteresisConfig {
  bool enabled = true;
  // Base thresholds of the raw classifier; keep them in sync with DegeneracyConfig.
  double ratio_thresh_3d = 2.0;
  double ratio_thresh_2d = 2.0;
  double axis_ratio_thresh = 5.0;
  // Hysteresis band as multiples of the base thresholds (enter > exit).
  double enter_scale = 1.2;
  double exit_scale = 0.8;
  double axis_enter_scale = 1.2;
  double axis_exit_scale = 0.8;
};

class DegeneracyTypeStabilizer {
 public:
  DegeneracyTypeStabilizer() = default;
  explicit DegeneracyTypeStabilizer(const DegeneracyHysteresisConfig& config)
      : config_(config) {}
  void setConfig(const DegeneracyHysteresisConfig& config) { config_ = config; }
  const DegeneracyHysteresisConfig& config() const { return config_; }

  // Forget the committed state (e.g. after a sensor handover).
  void reset();

  // Return `raw` with degen_type / is_degenerate / non_degen_dir replaced by
  // the hysteretic state. Other fields (ratio, spread, ...) are passed through
  // unchanged so logging still shows the raw measurements.
  DegeneracyInfo stabilize(const DegeneracyInfo& raw);

  const std::string& committedType() const { return committed_type_; }

 private:
  std::string decide(const DegeneracyInfo& raw) const;

  DegeneracyHysteresisConfig config_;
  std::string committed_type_;
  // Last valid dominant axis, so line_like can keep its frozen direction even
  // when the current frame's raw output carries no direction.
  Vec2 last_axis_dir_ = Vec2::Zero();
  bool has_axis_dir_ = false;
};
} // namespace raliloc2
