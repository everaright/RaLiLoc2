#include "raliloc2/pointwise_correction.h"
#include <Eigen/Eigenvalues>
#include <cmath>
namespace raliloc2 {
std::vector<Vec3> pointwiseCorrectMergedPoints(
      const std::vector<Vec3>& points_world,
      const std::vector<Vec3>& map_points,
      const std::string& degen_type,
      const Vec2* non_degen_dir,
      pcl::KdTreeFLANN<PointT>* map_tree, const PointwiseCorrectionConfig& config) {
    if (!config.enabled || points_world.empty() || map_points.size() < 3) {
      return points_world;
    }

    pcl::KdTreeFLANN<PointT> local_tree;
    PointCloudPtr local_map_cloud;
    if (map_tree == nullptr) {
      local_map_cloud = toPclCloud(map_points);
      local_tree.setInputCloud(local_map_cloud);
      map_tree = &local_tree;
    }

    int k = std::max(3, config.k);
    k = std::min(k, static_cast<int>(map_points.size()));
    if (k < 3) {
      return points_world;
    }

    std::vector<Vec3> corrected = points_world;
    std::vector<int> knn_indices(static_cast<std::size_t>(k));
    std::vector<float> knn_sq_dists(static_cast<std::size_t>(k));

    const double sigma_sq2 =
        2.0 * config.sigma * config.sigma;

    for (std::size_t i = 0; i < points_world.size(); ++i) {
      const PointT query = toPclPoint(points_world[i]);
      const int found = map_tree->nearestKSearch(query, k, knn_indices, knn_sq_dists);
      if (found < 3) {
        continue;
      }

      Vec3 centroid = Vec3::Zero();
      for (int j = 0; j < found; ++j) {
        centroid += map_points[static_cast<std::size_t>(knn_indices[static_cast<std::size_t>(j)])];
      }
      centroid /= static_cast<double>(found);

      Mat3 cov = Mat3::Zero();
      for (int j = 0; j < found; ++j) {
        const Vec3 nb =
            map_points[static_cast<std::size_t>(knn_indices[static_cast<std::size_t>(j)])];
        const Vec3 diff = nb - centroid;
        cov += diff * diff.transpose();
      }
      cov /= static_cast<double>(std::max(1, found - 1));

      Eigen::SelfAdjointEigenSolver<Mat3> eig(cov);
      if (eig.info() != Eigen::Success) {
        continue;
      }

      Vec3 normal = eig.eigenvectors().col(0);
      if (normal.norm() < 1e-12) {
        continue;
      }
      normal.normalize();

      int best_j = 0;
      double best_score = -1.0;
      for (int j = 0; j < found; ++j) {
        const double d2 = static_cast<double>(knn_sq_dists[static_cast<std::size_t>(j)]);
        const double norm_factor =
            1.0 / (2.0 * 3.14159265358979323846 *
                   config.sigma * config.sigma);
        const double score = norm_factor * std::exp(-d2 / sigma_sq2);
        if (score > best_score) {
          best_score = score;
          best_j = j;
        }
      }

      const Vec3 best_neighbor =
          map_points[static_cast<std::size_t>(knn_indices[static_cast<std::size_t>(best_j)])];
      const double signed_dist = normal.dot(points_world[i] - centroid);
      const Vec3 projected = points_world[i] - signed_dist * normal;
      const double d_plane2 = (points_world[i] - projected).squaredNorm();
      const double d_neighbor2 = (points_world[i] - best_neighbor).squaredNorm();
      const double lambda = d_plane2 / (d_plane2 + d_neighbor2 + 1e-9);
      const Vec3 target = (1.0 - lambda) * projected + lambda * best_neighbor;

      Vec3 correction = config.step * (target - points_world[i]);

      // Lock z-axis: never correct z direction
      correction.z() = 0.0;

      // If linear degeneracy: prevent correction along non-degenerate direction
      if (degen_type == "line_like" && non_degen_dir != nullptr) {
        // Project correction onto the non-degenerate direction and zero it
        const Vec2 correction_xy(correction.x(), correction.y());
        const double proj_on_non_degen = correction_xy.dot(*non_degen_dir);
        const Vec2 rejected_correction = correction_xy - proj_on_non_degen * (*non_degen_dir);
        correction.x() = rejected_correction.x();
        correction.y() = rejected_correction.y();
      }

      corrected[i] = points_world[i] + correction;
    }

    return corrected;
  }


}
