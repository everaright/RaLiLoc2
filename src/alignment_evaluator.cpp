#include "raliloc2/alignment_evaluator.h"
#include <cmath>
namespace raliloc2 {
AlignmentMetrics AlignmentEvaluator::evaluate(
    const std::vector<Vec3>& scan_points,
    const std::vector<Vec3>& map_points,
    const Mat4& T,
    pcl::KdTreeFLANN<PointT>* tree,
    double eval_max_dist) const {
  if (scan_points.empty() || map_points.empty()) return AlignmentMetrics();
  const std::vector<Vec3> eval_points = samplePoints(scan_points, max_points_);
  pcl::KdTreeFLANN<PointT> local_tree;
  PointCloudPtr local_cloud;
  if (tree == nullptr) {
    local_cloud = toPclCloud(map_points);
    local_tree.setInputCloud(local_cloud);
    tree = &local_tree;
  }
  std::vector<int> nn_index(1);
  std::vector<float> nn_sq_dist(1);
  double dist_sum = 0.0;
  int num_matched = 0;
  for (const Vec3& eval_point : eval_points) {
    const Vec3 curr = transformPoint(eval_point, T);
    if (tree->nearestKSearch(toPclPoint(curr), 1, nn_index, nn_sq_dist) <= 0) continue;
    const double dist = std::sqrt(std::max(0.0f, nn_sq_dist[0]));
    if (std::isfinite(dist) && dist <= eval_max_dist) {
      dist_sum += dist;
      ++num_matched;
    }
  }
  AlignmentMetrics metrics;
  metrics.num_total = static_cast<int>(eval_points.size());
  metrics.num_matched = num_matched;
  metrics.match_ratio = static_cast<double>(num_matched) / std::max(metrics.num_total, 1);
  metrics.rmse = num_matched > 0 ? dist_sum / num_matched : 999.0;
  return metrics;
}
} // namespace raliloc2
