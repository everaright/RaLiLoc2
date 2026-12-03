#pragma once
#include "raliloc2/raliloc2_common.h"
namespace raliloc2 {
class AlignmentEvaluator {
 public:
  explicit AlignmentEvaluator(int max_points = 1200) : max_points_(max_points) {}
  void setMaxPoints(int n) { max_points_ = std::max(n, 1); }
  AlignmentMetrics evaluate(const std::vector<Vec3>& scan_points,
                            const std::vector<Vec3>& map_points,
                            const Mat4& T,
                            pcl::KdTreeFLANN<PointT>* tree,
                            double max_distance) const;
 private:
  int max_points_ = 1200;
};
} // namespace raliloc2
