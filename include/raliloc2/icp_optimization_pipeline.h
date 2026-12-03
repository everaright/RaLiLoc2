#pragma once
#include "raliloc2/pointwise_correction.h"
#include "raliloc2/planarity_analyzer.h"
#include "raliloc2/alignment_evaluator.h"
#include "raliloc2/robust_point_to_plane_icp.h"
#include <utility>
namespace raliloc2 {
struct IcpOptimizationConfig {
  PointwiseCorrectionConfig pointwise;
  int icp_iters_per_correction = 5;
  double pointwise_stop_avg_disp_thresh = 0.05;
  bool radar_covariance_enabled = true;
  int radar_covariance_neighbors = 20;
  double radar_covariance_initial_confidence = 0.05;
  double radar_covariance_growth_rate = 0.25;
  double radar_covariance_min_quality = 0.10;
  double radar_covariance_min_stability = 0.25;
  double radar_covariance_stability_shape_scale = 0.25;
  double radar_covariance_stability_scale_scale = 0.50;
  bool radar_source_planarity_gate_enabled = true;
  int radar_source_planarity_neighbors = 10;
  double radar_source_planarity_min_initial = 0.10;
  double radar_source_planarity_min_final = 0.30;
  int map_fine_voxel_low_count = 50000;
  int map_fine_voxel_high_count = 150000;
  double map_fine_voxel_small = 0.2;
  double map_fine_voxel_mid = 0.4;
  double map_fine_voxel_large = 0.6;
};
class IcpOptimizationPipeline {
 public:
  explicit IcpOptimizationPipeline(const IcpOptimizationConfig& config = IcpOptimizationConfig())
      : config_(config) {}
  void setConfig(const IcpOptimizationConfig& config) { config_ = config; }
  std::pair<Mat4, AlignmentMetrics> runJointIcpOptimization(
      const std::vector<Vec3>&, const std::vector<Vec3>&, const Mat4&, const Mat4&,
      const Mat4&, pcl::KdTreeFLANN<PointT>*, const DegeneracyInfo&, double,
      std::vector<Vec3>*, std::vector<Vec3>*, const AlignmentEvaluator&) const;
 private:
  double selectMapFineVoxelSize(std::size_t) const;
  Mat4 runAlternatingIcpStage(
      const std::vector<Vec3>&, const std::vector<Vec3>&, const std::vector<Vec3>&,
      const std::vector<double>&, const Mat3Vector&, const Mat4&, const Mat4&, int,
      double, double, double, double, double, bool, const std::string&, const Vec2*,
      bool, std::vector<Vec3>*, pcl::KdTreeFLANN<PointT>*) const;
  IcpOptimizationConfig config_;
};
} // namespace raliloc2
